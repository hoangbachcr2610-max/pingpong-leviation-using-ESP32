# =============================================================================
#  BÓNG BÀN LƠ LỬNG - điều khiển PID độ cao bóng trong ống
#  Phần cứng : ESP32-S3 N8R8 (MicroPython), LCD 16x2 + PCF8574 (I2C),
#              cảm biến siêu âm HC-SR04, quạt blower 12V qua MOSFET, 4 nút, 1 LED
#  Phần mềm  : chỉ dùng module có sẵn của MicroPython (machine, time, gc).
#              Driver LCD, đo siêu âm, bộ lọc, PID đều tự viết.
#  Nối chân (xem bảng nối chân trong kế hoạch):
#     LCD SDA/SCL = GPIO 8/9      HC-SR04 TRIG/ECHO = GPIO 4/5 (qua chuyển mức)
#     Quạt (cổng MOSFET) = GPIO 6 Nút UP/DOWN/MODE/START = GPIO 10/11/12/13
#     LED = GPIO 14
#  Cách dùng:
#     UP/DOWN : tăng/giảm giá trị đang chọn (giữ để lặp)
#     MODE    : chọn giá trị SP -> Kp -> Ki -> Kd -> FF
#     START   : bắt đầu / dừng.  Khi LOST (mất bóng), nhấn START để thử lại
#  Trình tự làm quen (quan trọng):
#     1. Đo TUBE_LEN_CM, kiểm tra PV trên LCD khớp thước khi bóng ở vài độ cao.
#     2. Đo mức quạt giữ bóng (FF) bằng thực nghiệm, ghi vào FF_DEFAULT.
#     3. Chỉnh Kp trước (Ki = Kd = 0), rồi Kd, cuối cùng Ki.
#  Các hệ số mặc định dưới đây CHỈ LÀ ĐIỂM BẮT ĐẦU, phải chỉnh cho hệ của bạn.
# =============================================================================
from machine import Pin, I2C, PWM, time_pulse_us
from time import ticks_us, ticks_ms, ticks_add, ticks_diff, sleep_us, sleep_ms
import gc
# ------------------------------ CẤU HÌNH CHÂN --------------------------------
# Tránh GPIO 26-37 (flash/PSRAM của bản N8R8), 0/3/45/46 (strapping), 19/20 (USB)
PIN_SDA, PIN_SCL = 8, 9
PIN_TRIG, PIN_ECHO = 4, 5
PIN_FAN = 6
PIN_UP, PIN_DOWN, PIN_MODE, PIN_START = 10, 11, 12, 13
PIN_LED = 14

# ------------------------------ THÔNG SỐ HỆ THỐNG ----------------------------
TUBE_LEN_CM = 45.0     # khoảng cách từ mặt cảm biến đến ĐỈNH bóng khi bóng nằm
                       # trên lưới đáy. Log cũ: bóng nằm yên PV ~4-5 cm với 50 cm,
                       # nên đặt ~45. Chỉnh đến khi bóng nằm yên LCD hiện PV ~0-1 cm
MIN_DIST_CM = 3.0      # HC-SR04 có vùng mù gần cảm biến: bỏ giá trị nhỏ hơn
SP_MIN = 5.0           # độ cao đặt nhỏ nhất (cm, tính từ lưới đáy)
SP_MAX = TUBE_LEN_CM - 10.0   # lớn nhất: đỉnh bóng cách cảm biến >= 10 cm

TS_US = 30000          # chu kỳ điều khiển 30 ms (~33 Hz)
ECHO_TIMEOUT_US = 6000 # đủ cho ~100 cm; quá thì coi là không có echo
MEDIAN_N = 5           # số mẫu của bộ lọc trung vị
EMA_ALPHA = 0.6        # lọc thông thấp bậc 1: nhỏ = mượt hơn nhưng TRỄ hơn
MISS_LIMIT = 10        # số lần đo hỏng liên tiếp (10 x 30 ms = 0,3 s) -> mất cảm biến
MISS_TOP_LIMIT = 100   # bóng đang ở gần đỉnh (vùng mù) thì chờ tới 3 s mới báo No echo

PWM_FREQ = 5000        # Hz. Thử 1k..20k và chọn tần số quạt chạy êm, đáp ứng đều
I2C_FREQ = 100000      # Hz. Thử 400000 nếu LCD và module chuyển mức vẫn ổn
LCD_ADDR = 0x27        # tự dò, nếu không thấy sẽ dùng địa chỉ đầu tiên tìm được
LCD_PERIOD_MS = 100    # mỗi 100 ms cập nhật 1 dòng (mỗi dòng 5 lần/giây)
DEBOUNCE_MS = 30

# ------------------------------ THÔNG SỐ PID (điểm bắt đầu) ------------------
SP_DEFAULT = 20.0      # cm
KP_DEFAULT = 0.15      # %PWM / cm
KI_DEFAULT = 0.15      # %PWM / (cm.s): đủ lớn để tự bù khi FF lệch vài %
KD_DEFAULT = 0.4       # %PWM / (cm/s). Quạt turbo trễ nhiều nên cần D để "phanh"
FF_DEFAULT = 32.0      # %PWM GIỮ bóng lơ lửng (thấp hơn nhiều mức nâng khỏi đáy ~48-51 %).
                       # FF THẤP quá là lỗi nặng nhất: bóng rơi chạm đáy -> phải đá mạnh ->
                       # vọt lên đỉnh -> rơi lại. Không chắc thì đặt hơi CAO.
                       # Chỉnh bằng nút (MODE -> FF) rồi ghi số tốt vào đây
OUT_MIN, OUT_MAX = 0.0, 100.0
OUT_UP = 15.0          # PID chỉ được chỉnh quạt trong khoảng FF - 12 % .. FF + 15 %
OUT_DOWN = 12.0        # (không cắt quạt quá sâu: quạt turbo cần lâu mới quay lại)
I_MAX = 20.0           # giới hạn thành phần tích phân (%PWM)
D_ALPHA = 0.25         # lọc thông thấp cho thành phần vi phân (nhỏ = mượt hơn)

# ------------------------------ KHỞI ĐỘNG & MẤT BÓNG -------------------------
RAMP_PCT_PER_S = 4.0   # SPINUP: tăng quạt từ FF lên dần (%/giây) đến khi bóng rời đáy
LIFT_CM = 2.0          # PV cao hơn lúc bấm START >= 2 cm thì coi như bóng đã rời đáy
SPIN_MAX_PCT = 90.0    # SPINUP tăng quạt tối đa đến mức này
SPIN_TIMEOUT_MS = 30000
LOW_GUARD_CM = 4.0     # PV dưới mức này = bóng đang nằm đáy (bịt miệng ống)
KICK_DELAY_MS = 300    # nằm đáy quá 0,3 s thì "đá": bật quạt lên mức nâng + KICK_EXTRA
KICK_EXTRA = 3.0       # (mức nâng đo được lúc SPINUP, in ra "# muc nang = ...")
LOW_HOLD_MS = 6000     # đá mà bóng vẫn nằm đáy quá 6 s = "Ball fell"
HIGH_MARGIN_CM = 7.0   # bóng cách cảm biến < 7 cm = vùng đỉnh
TOP_CUT = 12.0         # ở vùng đỉnh: quạt = FF - 12 % để bóng rời đỉnh
HIGH_HOLD_MS = 3000    # ở vùng đỉnh quá 3 s = "Ball top"
GRACE_MS = 2000        # bỏ qua kiểm tra "Ball top" trong 2 s đầu sau khi vào PID
STABLE_BAND_CM = 1.0   # |SP - PV| < 1 cm trong 1 s thì LED sáng (đã ổn định)
STABLE_HOLD_MS = 1000
AUTO_RETRY = 3         # LOST thì tự thử lại tối đa 3 lần (0 = tắt), nhấn START reset
RETRY_WAIT_MS = 3000   # chờ bóng rơi và nằm yên rồi mới thử lại
AUTO_START_MS = None   # None: chỉ chạy khi nhấn START. Đặt 3000 để tự START sau 3 s

GC_EVERY = 50          # dọn rác mỗi 50 chu kỳ; xem work_us (thời gian xử lý) trong log để chỉnh,
                       # loop_us chỉ là khoảng cách giữa hai chu kỳ (period)
LOG_ENABLED = True     # in CSV mỗi chu kỳ ra Serial để vẽ đồ thị

# Trạng thái
IDLE, SPIN, CTRL, LOST = 0, 1, 2, 3
TAGS = ("STOP", "SPIN", "RUN", "LOST")

# Danh sách giá trị chỉnh được: SP, Kp, Ki, Kd, FF
NAMES = ("SP", "Kp", "Ki", "Kd", "FF")
STEPS = (1.0, 0.1, 0.05, 0.1, 1.0)
LIMITS = ((SP_MIN, SP_MAX), (0.0, 100.0), (0.0, 100.0), (0.0, 100.0), (0.0, 100.0))


# =============================================================================
#  DRIVER LCD 16x2 QUA PCF8574 (4 bit) - tự viết
#  Bit PCF8574: P0=RS, P1=RW, P2=EN, P3=đèn nền, P4..P7 = D4..D7
#  Mỗi dòng được gửi bằng MỘT giao dịch I2C để giảm thời gian chặn vòng lặp.
# =============================================================================
class LCD:
    RS, EN, BL = 0x01, 0x04, 0x08

    def __init__(self, i2c, addr):
        self.i2c, self.addr = i2c, addr
        self.cache = ["", ""]                 # chỉ ghi lại dòng khi nội dung đổi
        self.buf = bytearray(4 * 17)          # 1 lệnh + 16 ký tự, mỗi byte = 4 byte I2C
        sleep_ms(50)
        for _ in range(3):                    # chuỗi khởi tạo chuẩn HD44780
            self._nib(0x30)
            sleep_ms(5)
        self._nib(0x20)                       # chuyển sang chế độ 4 bit
        for c in (0x28, 0x0C, 0x06, 0x01):    # 2 dòng, bật hiển thị, tăng địa chỉ, xóa
            self._cmd(c)
        sleep_ms(2)                           # lệnh xóa cần ~1,6 ms

    def _nib(self, b):
        """Gửi 1 nibble cao của b (RS=0), kèm xung EN."""
        self.i2c.writeto(self.addr, bytes((b | self.BL | self.EN, b | self.BL)))

    def _put(self, i, val, rs):
        """Ghi 1 byte HD44780 vào buf tại vị trí i (4 byte I2C), trả về vị trí tiếp."""
        hi = (val & 0xF0) | rs | self.BL
        lo = ((val << 4) & 0xF0) | rs | self.BL
        b = self.buf
        b[i], b[i + 1], b[i + 2], b[i + 3] = hi | self.EN, hi, lo | self.EN, lo
        return i + 4

    def _cmd(self, c):
        self._put(0, c, 0)
        self.i2c.writeto(self.addr, memoryview(self.buf)[:4])

    def line(self, row, text):
        text = (text + " " * 16)[:16]
        if text == self.cache[row]:
            return
        self.cache[row] = text
        i = self._put(0, 0x80 | (0x40 if row else 0x00), 0)   # đặt con trỏ đầu dòng
        for ch in text:
            i = self._put(i, ord(ch), self.RS)
        try:
            self.i2c.writeto(self.addr, self.buf)
        except OSError:                       # lỗi I2C: không dừng chương trình,
            self.cache[row] = ""              # xóa cache để lần sau ghi lại dòng này

class NullLCD:
    """Dùng khi không thấy LCD để chương trình vẫn chạy được."""
    def line(self, row, text):
        pass

def make_lcd():
    try:
        i2c = I2C(0, scl=Pin(PIN_SCL), sda=Pin(PIN_SDA), freq=I2C_FREQ)
        found = i2c.scan()
        if not found:
            raise OSError("khong thay LCD")
        return LCD(i2c, LCD_ADDR if LCD_ADDR in found else found[0])
    except OSError as e:
        print("LCD loi:", e)
        return NullLCD()


# =============================================================================
#  NÚT NHẤN - chống dội phím bằng phần mềm, có tự lặp khi giữ
# =============================================================================
class Button:
    def __init__(self, pin, repeat=False):
        self.p = Pin(pin, Pin.IN, Pin.PULL_UP)    # nút nối xuống GND
        self.repeat = repeat
        self.last = 1
        self.t_edge = self.t_press = self.t_rep = 0

    def poll(self):
        """True đúng 1 lần khi vừa nhấn (và lặp lại nếu giữ, với nút có repeat)."""
        v, now = self.p.value(), ticks_ms()
        if v != self.last and ticks_diff(now, self.t_edge) > DEBOUNCE_MS:
            self.t_edge, self.last = now, v
            if v == 0:
                self.t_press = self.t_rep = now
                return True
        elif (self.repeat and v == 0 and self.last == 0
              and ticks_diff(now, self.t_press) > 500
              and ticks_diff(now, self.t_rep) > 120):
            self.t_rep = now
            return True
        return False


# =============================================================================
#  CẢM BIẾN SIÊU ÂM HC-SR04 - đo độ rộng xung ECHO, lọc trung vị + thông thấp
# =============================================================================
class Sensor:
    def __init__(self):
        self.trig = Pin(PIN_TRIG, Pin.OUT, value=0)
        self.echo = Pin(PIN_ECHO, Pin.IN)
        self.buf = []
        self.pv = 0.0         # độ cao đã lọc (cm, từ lưới đáy)
        self.raw = -1.0       # độ cao thô lần đo gần nhất (-1 nếu đo hỏng)
        self.miss = 0         # số lần đo hỏng liên tiếp
        self.last = 0.0       # độ cao thô hợp lệ gần nhất
        self.have = False

    def _distance(self):
        """Khoảng cách (cm) từ cảm biến đến đỉnh bóng, None nếu không có echo."""
        self.trig.value(0)
        sleep_us(2)
        self.trig.value(1)
        sleep_us(10)                                  # xung kích 10 us
        self.trig.value(0)
        t = time_pulse_us(self.echo, 1, ECHO_TIMEOUT_US)   # độ rộng xung echo (us)
        if t < 0:
            return None
        return t * 0.01715                            # 0,0343 cm/us chia 2 (đi và về)

    def update(self):
        d = self._distance()
        if d is not None and d < MIN_DIST_CM:
            d = MIN_DIST_CM                           # bóng sát cảm biến: coi là ở đỉnh
        if d is None or d > TUBE_LEN_CM + 3.0:
            self.miss += 1                            # giá trị vô lý: giữ PV cũ
            self.raw = -1.0
            return
        self.miss = 0
        h = max(0.0, TUBE_LEN_CM - d)                 # độ cao tính từ lưới đáy
        self.raw = self.last = h                      # last: lần đo hợp lệ gần nhất
        self.buf.append(h)
        if len(self.buf) > MEDIAN_N:
            self.buf.pop(0)
        med = sorted(self.buf)[len(self.buf) // 2]    # lọc trung vị: bỏ gai nhọn
        if self.have:
            self.pv += EMA_ALPHA * (med - self.pv)    # lọc thông thấp bậc 1
        else:
            self.pv, self.have = med, True


# =============================================================================
#  BỘ PID RỜI RẠC - tự viết
#    u = FF + Kp*e + I - Kd*dPV/dt ,  e = SP - PV
#  - Thành phần I cộng dồn Ki*e*dt (đổi Ki khi chạy không làm đầu ra nhảy).
#  - Anti-windup: ngừng cộng dồn khi đầu ra đã bão hòa theo hướng đó.
#  - Vi phân tính trên PV (không trên e) nên đổi SP không gây xung đột ngột,
#    và có lọc thông thấp vì đạo hàm rất nhạy với nhiễu.
# =============================================================================
class PID:
    def __init__(self):
        self.i = 0.0
        self.prev_pv = 0.0
        self.d = 0.0

    def start(self, sp, pv, u_now, kp, ff):
        """Chuyển êm (bumpless) từ SPINUP sang PID: đầu ra đầu tiên ~ u_now."""
        self.i = max(-I_MAX, min(I_MAX, u_now - ff - kp * (sp - pv)))
        self.prev_pv = pv
        self.d = 0.0

    def update(self, sp, pv, dt, kp, ki, kd, ff, lo=OUT_MIN, hi=OUT_MAX):
        e = sp - pv
        d_raw = -(pv - self.prev_pv) / dt             # = -dPV/dt (cm/s)
        self.prev_pv = pv
        self.d += D_ALPHA * (d_raw - self.d)          # lọc thành phần vi phân
        i_try = self.i + ki * e * dt
        if i_try > I_MAX:
            i_try = I_MAX
        elif i_try < -I_MAX:
            i_try = -I_MAX
        u = ff + kp * e + i_try + kd * self.d
        if u > hi:
            u = hi
            if e < 0:                                 # đang muốn giảm: cho phép tích phân
                self.i = i_try
        elif u < lo:
            u = lo
            if e > 0:
                self.i = i_try
        else:
            self.i = i_try
        return u


# =============================================================================
#  CHƯƠNG TRÌNH CHÍNH
# =============================================================================
def main():
    fan = PWM(Pin(PIN_FAN), freq=PWM_FREQ, duty_u16=0)     # quạt tắt ngay từ đầu
    led = Pin(PIN_LED, Pin.OUT, value=0)
    lcd = make_lcd()
    sensor = Sensor()
    pid = PID()
    b_up, b_dn = Button(PIN_UP, True), Button(PIN_DOWN, True)
    b_mode, b_start = Button(PIN_MODE), Button(PIN_START)

    cfg = [SP_DEFAULT, KP_DEFAULT, KI_DEFAULT, KD_DEFAULT, FF_DEFAULT]
    sel = 0                       # giá trị đang chọn để chỉnh
    state = IDLE
    reason = ""
    fan_pct = 0.0
    t_state = ticks_ms()
    t_low = t_high = t_stable = None
    stable = False
    lost_msg = None
    pv_base = 0.0
    retries = AUTO_RETRY
    t_lost = 0
    lift_pct = FF_DEFAULT + 20.0   # mức quạt nâng bóng khỏi đáy (đo lại mỗi lần SPINUP)
    kicking = False
    row = 0
    t_lcd = ticks_ms()
    cycle = 0
    t_boot = ticks_ms()
    auto_done = AUTO_START_MS is None
    gc.collect()

    t_prev = ticks_us()
    t_next = ticks_add(t_prev, TS_US)
    if LOG_ENABLED:
        print("ms,state,sp_cm,raw_cm,pv_cm,fan_pct,loop_us,work_us")
    try:
        while True:
            # ---- chờ đến đúng thời điểm của chu kỳ (lập lịch theo mốc tuyệt đối)
            rem = ticks_diff(t_next, ticks_us())
            if rem > 2000:
                sleep_ms(rem // 1000 - 1)
            rem = ticks_diff(t_next, ticks_us())
            if rem > 0:
                sleep_us(rem)
            now_us = ticks_us()
            period = ticks_diff(now_us, t_prev)
            t_prev = now_us
            dt = min(0.2, max(0.005, period / 1000000))    # Δt thực đo, không giả định
            t_next = ticks_add(t_next, TS_US)
            if ticks_diff(now_us, t_next) > 0:             # trễ quá 1 chu kỳ thì lập lại mốc
                t_next = ticks_add(now_us, TS_US)
            t_work = ticks_us()                            # mốc đầu vòng để đo work_us

            # ---- đo và lọc
            sensor.update()
            pv = sensor.pv
            now = ticks_ms()

            # ---- nút nhấn
            if b_mode.poll():
                sel = (sel + 1) % len(NAMES)
            step = 1 if b_up.poll() else (-1 if b_dn.poll() else 0)
            if step:
                lo, hi = LIMITS[sel]
                cfg[sel] = round(min(hi, max(lo, cfg[sel] + step * STEPS[sel])), 3)
            pressed = b_start.poll()
            if pressed:                                    # nhấn tay: huỷ tự START
                auto_done = True
            auto = False                                   # tự START đúng một lần sau khởi động
            if not auto_done and ticks_diff(now, t_boot) > AUTO_START_MS:
                auto = auto_done = True
            if pressed:
                retries = AUTO_RETRY
            retry = (state == LOST and retries > 0
                     and ticks_diff(now, t_lost) > RETRY_WAIT_MS)
            if retry:
                retries -= 1
                print("# tu thu lai, con %d lan" % retries)
            if pressed or auto or retry:
                if state == IDLE or state == LOST:
                    fan_pct, reason = 0.0, ""
                    state, t_state = SPIN, now
                    pv_base = pv                           # độ cao lúc bóng nằm yên
                else:
                    fan_pct, state = 0.0, IDLE

            sp, kp, ki, kd, ff = cfg

            # ---- máy trạng thái
            if state == SPIN:                              # tăng dần quạt để nâng bóng
                if fan_pct < ff:                           # bắt đầu từ FF (chưa đủ nâng bóng)
                    fan_pct = ff
                fan_pct = min(SPIN_MAX_PCT, fan_pct + RAMP_PCT_PER_S * dt)
                if sensor.miss > MISS_LIMIT:
                    lost_msg = "No echo"
                elif pv >= pv_base + LIFT_CM:              # bóng vừa rời đáy
                    lift_pct = fan_pct                     # nhớ mức nâng để "đá" khi rơi đáy
                    print("# muc nang = %.1f, FF = %.1f" % (lift_pct, ff))
                    pid.start(sp, pv, ff, kp, ff)          # về ngay mức GIỮ, không giữ mức nâng
                    state, t_state = CTRL, now
                    t_low = t_high = t_stable = None
                    stable = kicking = False
                elif ticks_diff(now, t_state) > SPIN_TIMEOUT_MS:
                    lost_msg = "No lift"
            elif state == CTRL:                            # điều khiển PID
                near_top = (pv > TUBE_LEN_CM - HIGH_MARGIN_CM      # gần đỉnh, hoặc mất echo
                            or (sensor.miss >= 3 and sensor.last > sp))   # khi bóng đang ở trên SP
                fan_pct = pid.update(sp, pv, dt, kp, ki, kd, ff,
                                     max(OUT_MIN, ff - OUT_DOWN), min(OUT_MAX, ff + OUT_UP))
                if near_top:                               # BẢO VỆ ĐỈNH
                    fan_pct = max(OUT_MIN, ff - TOP_CUT)
                if pv < LOW_GUARD_CM:                      # BẢO VỆ ĐÁY: bóng nằm đáy
                    if t_low is None:
                        t_low = now
                    elif ticks_diff(now, t_low) > KICK_DELAY_MS:
                        fan_pct = min(SPIN_MAX_PCT, lift_pct + KICK_EXTRA)   # đá bóng lên
                        kicking = True
                        if ticks_diff(now, t_low) > LOW_HOLD_MS:
                            lost_msg = "Ball fell"
                else:
                    t_low = None
                    if kicking:                            # vừa đá xong: PID chạy lại từ FF
                        kicking = False
                        pid.start(sp, pv, ff, kp, ff)
                if sensor.miss > (MISS_TOP_LIMIT if near_top else MISS_LIMIT):
                    lost_msg = "No echo"
                elif ticks_diff(now, t_state) > GRACE_MS:
                    if pv > TUBE_LEN_CM - HIGH_MARGIN_CM:  # bóng kẹt ở đỉnh
                        if t_high is None:
                            t_high = now
                        elif ticks_diff(now, t_high) > HIGH_HOLD_MS:
                            lost_msg = "Ball top"
                    else:
                        t_high = None
                if abs(sp - pv) < STABLE_BAND_CM:          # đã ổn định tại SP?
                    if t_stable is None:
                        t_stable = now
                    stable = ticks_diff(now, t_stable) > STABLE_HOLD_MS
                else:
                    t_stable, stable = None, False
            else:
                fan_pct = 0.0

            if lost_msg:                                   # mọi sự cố: tắt quạt ngay
                state, reason, fan_pct, lost_msg = LOST, lost_msg, 0.0, None
                t_lost = now

            # ---- xuất PWM cho quạt (0..100 % -> duty 16 bit)
            fan_pct = min(100.0, max(0.0, fan_pct))
            fan.duty_u16(int(fan_pct * 655.35))

            # ---- LED báo trạng thái
            if state == SPIN:
                led.value((now // 500) & 1)
            elif state == CTRL:
                led.value(1 if stable else 0)
            elif state == LOST:
                led.value((now // 100) & 1)
            else:
                led.value(0)

            # ---- LCD: mỗi lần chỉ ghi 1 dòng, xen kẽ
            if ticks_diff(now, t_lcd) >= LCD_PERIOD_MS:
                t_lcd = now
                row ^= 1
                if row == 0:
                    lcd.line(0, "SP%5.1f PV%5.1f" % (sp, pv))
                elif state == LOST:
                    lcd.line(1, "LOST " + reason)
                else:
                    val = ("%.1f" if sel == 0 or sel == 4 else "%.2f") % cfg[sel]
                    lcd.line(1, "%-11s %-4s" % ("%s=%s" % (NAMES[sel], val), TAGS[state]))

            # ---- log CSV
            if LOG_ENABLED:
                work_us = ticks_diff(ticks_us(), t_work)   # thời gian xử lý thật của vòng
                print("%d,%d,%.1f,%.2f,%.2f,%.1f,%d,%d" % (
                    now, state, sp, sensor.raw, pv, fan_pct, period, work_us))

            cycle += 1
            if cycle % GC_EVERY == 0:
                gc.collect()
    finally:
        fan.duty_u16(0)                                    # luôn tắt quạt khi dừng
        led.value(0)
        lcd.line(0, "Da dung")
        lcd.line(1, "Quat tat")


if __name__ == "__main__":
    main()