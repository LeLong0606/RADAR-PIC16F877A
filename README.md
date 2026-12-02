# RADAR PIC16F877A

Hệ thống radar xác định vật cản sử dụng vi điều khiển **PIC16F877A**, cảm biến siêu âm **HC-SR04**, động cơ **Servo** quét góc `0°–180°` và màn hình **LCD 1602 I2C (PCF8574)**, biên dịch bằng **MPLAB XC8**.

## Sơ đồ nối chân

| Thành phần | Chân trên module | Chân PIC16F877A |
| --- | --- | --- |
| HC-SR04 | TRIG | `RB0` (pin 33) |
| HC-SR04 | ECHO | `RB1` (pin 34) |
| Servo | Signal | `RC1` (pin 16) |
| LCD 1602 I2C (PCF8574) | SCL | `RC3` (pin 18) |
| LCD 1602 I2C (PCF8574) | SDA | `RC4` (pin 23) |

- Thạch anh mặc định trong code: `20 MHz` (`_XTAL_FREQ 20000000UL`, có thể chỉnh thành `4000000` / `8000000` / `20000000` trong `RADA.c`).

## Sơ lược hoạt động của code (`RADA.c`)

- **Timer1 (prescaler 1:2):** Dùng để tạo độ rộng xung điều khiển Servo và đo độ rộng xung `ECHO` từ cảm biến HC-SR04.
- **I2C mềm (bit-bang) & LCD 1602:** Tự động dò địa chỉ PCF8574 / PCF8574A (`0x40–0x4E`, `0x70–0x7E`); hiển thị góc quét (`Goc`), trạng thái vật cản (`KHONG`, `CO`, `GAN!!`) và khoảng cách (`KC: ... cm`).
- **Quét Servo:** Quay từng bước `2°` từ `0°` đến `180°` rồi đảo chiều; dải xung khởi đầu `1000–2000 µs` và tự mở rộng dần sau mỗi lượt quét tới giới hạn `600–2400 µs`.
- **Phát hiện vật cản:** Ngưỡng phát hiện `<= 100 cm`, cảnh báo rất gần `<= 20 cm`. Khi phát hiện có vật cản, hệ thống đo lại lần 2 (`confirm_distance`) để chống nhiễu; nếu xác nhận có vật cản thì giữ Servo đứng yên (~2.5 giây) và nhấp nháy trạng thái trên LCD.

## Cấu trúc file

- `RADA.c` — Mã nguồn chính cho PIC16F877A (MPLAB XC8).
