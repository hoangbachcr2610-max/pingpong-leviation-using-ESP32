# Bóng bàn lơ lửng với ESP32-S3

Điều khiển PID giữ quả bóng bàn lơ lửng ở độ cao đặt trước trong một ống đứng. Quạt blower thổi bóng lên, cảm biến siêu âm đo độ cao, ESP32-S3 chạy MicroPython tính mức quạt.

Toàn bộ code nằm trong một file `pingpong.py`. Chỉ dùng module có sẵn của MicroPython (`machine`, `time`, `gc`). Driver LCD, đo siêu âm, bộ lọc và PID đều tự viết.

## Phần cứng

| Linh kiện | Ghi chú |
|---|---|
| ESP32-S3 N8R8 | Chạy MicroPython |
| Cảm biến siêu âm HC-SR04 | Đặt trên đỉnh ống, hướng xuống. Chân ECHO cần mạch chuyển mức 5V xuống 3,3V |
| Quạt blower 12V | Điều khiển PWM qua MOSFET |
| LCD 16x2 + PCF8574 (I2C) | Hiển thị SP, PV và giá trị đang chỉnh |
| 4 nút nhấn | UP, DOWN, MODE, START (nối xuống GND) |
| 1 LED | Báo trạng thái |

## Sơ đồ nối chân

| Chức năng | GPIO |
|---|---|
| LCD SDA / SCL | 8 / 9 |
| HC-SR04 TRIG / ECHO | 4 / 5 |
| Quạt (cổng MOSFET) | 6 |
| Nút UP / DOWN / MODE / START | 10 / 11 / 12 / 13 |
| LED | 14 |

Các chân này tránh GPIO 26–37 (flash/PSRAM của bản N8R8), 0/3/45/46 (strapping) và 19/20 (USB).

## Cách hoạt động

```
SP ──► PID ──► Quạt ──► Bóng ──► HC-SR04 + lọc ──┐
        ▲                                         │
        └──────────────── PV (cm) ◄───────────────┘
```

- **Cảm biến:** đo độ rộng xung ECHO, lọc trung vị 5 mẫu rồi lọc thông thấp bậc 1.
- **PID:** `u = FF + Kp·e + I − Kd·dPV/dt`, chu kỳ 30 ms. Có bù trước (FF), chống tích phân bão hòa (anti-windup), vi phân tính trên PV và có lọc.
- **Khởi động êm:** trạng thái SPIN tăng quạt từ từ nâng bóng, khi bóng gần SP thì chuyển sang PID mà đầu ra không nhảy.
- **An toàn:** mất echo, bóng rơi hoặc bị thổi lên đỉnh thì tắt quạt và báo `LOST`.

## Cách dùng

| Nút | Tác dụng |
|---|---|
| UP / DOWN | Tăng / giảm giá trị đang chọn (giữ để lặp) |
| MODE | Chọn lần lượt SP, Kp, Ki, Kd, FF |
| START | Bắt đầu / dừng. Khi `LOST`, nhấn để thử lại |

LED: nhấp nháy chậm khi SPIN, sáng liên tục khi bóng đã ổn định tại SP, nhấp nháy nhanh khi `LOST`.

## Cài đặt

1. Nạp firmware MicroPython cho ESP32-S3.
2. Chép `pingpong.py` vào board (Thonny: *File → Save as → MicroPython device*, đặt tên `main.py` nếu muốn chạy khi cấp điện).
3. Chạy file. Log CSV in ra Serial mỗi chu kỳ.

**Lưu ý:** `AUTO_START_MS = 3000` sẽ tự bật quạt sau 3 giây kể từ khi khởi động. Đặt `None` khi đã nối nút START.

## Làm quen và chỉnh tham số

1. Đo `TUBE_LEN_CM` (khoảng cách từ mặt cảm biến đến đỉnh bóng khi bóng nằm trên lưới đáy). Kiểm tra PV trên LCD khớp thước ở vài độ cao.
2. Đo mức quạt giữ bóng gần lơ lửng, ghi vào `FF_DEFAULT`.
3. Đặt Ki = Kd = 0, chỉnh **Kp** trước, rồi **Kd**, cuối cùng **Ki**.

Các hệ số mặc định chỉ là điểm bắt đầu, cần chỉnh cho hệ của bạn.

| Hiện tượng | Nên thử |
|---|---|
| Phản ứng chậm, lệch nhiều | Tăng Kp |
| Dao động nhanh quanh SP | Giảm Kp hoặc tăng Kd |
| Quạt rung, tiếng thay đổi liên tục | Giảm Kd |
| Đứng yên nhưng lệch SP | Tăng Ki hoặc chỉnh FF |
| Dao động chậm, biên độ lớn | Giảm Ki |

## Vẽ đồ thị

Bật `LOG_ENABLED = True`, ghi lại Serial. Các cột:

```
ms,state,sp_cm,raw_cm,pv_cm,fan_pct,loop_us,work_us
```

`work_us` là thời gian xử lý thật của mỗi vòng, `loop_us` là khoảng cách giữa hai chu kỳ.

## Giấy phép

Chưa chọn. Thêm file `LICENSE` (ví dụ MIT) nếu muốn cho người khác dùng lại.
