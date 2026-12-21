# Hệ thống điện robot phân loại – sơ đồ nối dây (bản nháp v2)

> v2 (2026-12-22): khớp bản CAD `tools/cad_robot.py` + `tools/cad_dien.py` → `models/robot/cad/agv.FCStd`. Các thay đổi so với v1 tóm tắt ở mục 10.

Tài liệu này dùng làm đầu vào cho việc **tìm mua linh kiện** và **vẽ sơ đồ nối dây / mạch**.
Đọc hết mục 0 trước khi làm.

## 0. Việc cần làm (giao cho phiên làm tiếp)

1. **Chốt mã linh kiện**: với mỗi dòng ở mục 2, tìm 1–2 mã cụ thể mua được ở Việt Nam (Shopee, Hshop, ThegioiIC, Nshop, Mlab…) hoặc AliExpress / trang hãng. Ghi: tên, link, giá, thông số đã kiểm tra (điện áp, dòng, giao tiếp, kích thước, lỗ bắt vít). Không đoán thông số; không tìm được thì ghi "chưa xác minh".
2. **Lấy sơ đồ chân Waveshare ESP32-P4-NANO** (schematic + header pinout trên wiki Waveshare) và **điền cột "Chân P4"** ở mục 4. Các chân đã bị bo dùng (C6 qua SDIO, Ethernet RMII, thẻ SD, USB, strapping 34–38, UART0 nạp code) thì không được dùng. Nếu không đủ chân, chuyển các tín hiệu đánh dấu "(có thể chuyển sang TCA9535)" sang IC mở rộng.
3. **Tải file 3D (STEP)** của từng linh kiện vào `cad/parts/`, đặt tên theo mã ở mục 2 (ví dụ `M01_esp32_p4_nano.step`). Không có thì ghi kích thước ngoài + lỗ bắt vít để vẽ khối thay thế.
4. **Vẽ sơ đồ nối dây** (KiCad schematic hoặc draw.io) theo mục 3–7, kèm bảng dây (mục 8).
5. Chỗ nào trong tài liệu này sai với datasheet thật thì **theo datasheet** và ghi lại chỗ sửa.

## 1. Kiến trúc

- **ESP32-P4 là bộ xử lý trung tâm**: đọc camera OV9281 (MIPI-CSI) để định vị theo mã dưới sàn, điều khiển 2 bánh qua CAN, đọc toàn bộ cảm biến, điều khiển xi lanh điện lật khay (không dùng khí nén), giữ các vòng an toàn.
- **ESP32-C6 có sẵn trên bo ESP32-P4-NANO** lo Wi-Fi 6 (nối với P4 qua SDIO, dùng ESP-Hosted). Không cần ESP32-S3.
- **Máy chủ điều phối** (ngoài robot) gửi lệnh theo ô lưới qua Wi-Fi; robot gửi lại vị trí, trạng thái ~10 lần/s.
- **An toàn 3 lớp**: (1) nút dừng khẩn cắt điện động cơ bằng phần cứng (contactor); (2) driver bánh tự phanh nếu mất lệnh CAN > 200 ms; (3) watchdog trong P4. Mất Wi-Fi > 1 s thì P4 cho robot dừng tại ô đang giữ.

```
                 Wi-Fi 6 (2–3 điểm phát trên trần kho)
                               │
 ┌─────────────────────────────┴──────────────────────────────┐
 │ Waveshare ESP32-P4-NANO   [ESP32-C6 Wi-Fi] ══SDIO══ [ESP32-P4] │
 └──┬──────┬────────┬────────┬────────┬───────┬───────┬───────┘
    │MIPI  │I²C0    │I²C1    │CAN     │GPIO   │GPIO   │ADC
    │CSI   │(phụ)   │(an toàn)│       │vào    │ra     │
 OV9281  BNO085   2×VL53L5CX SN65HVD230 opto  MOSFET  V_BAT
 +LED    TCA9535  4×VL6180X    │       │      │       ACT_IS
 vòng    2×VL53L0X           ZLAC8015D  │      ├─ BTS7960 → xi lanh điện
         (khay)              ├ bánh T   │      ├─ vòng LED camera
                             └ bánh P   │      └─ WS2812 (đèn trạng thái)
                                        │
        cản va ×2, dừng khẩn, khay hạ, cuối hành trình xi lanh ×2;  hall A/B xi lanh → bộ đếm xung PCNT
```

## 2. Danh sách module

| Mã | Module | SL | Yêu cầu kỹ thuật | Ghi chú |
|---|---|---|---|---|
| **Xử lý** |||||
| M01 | Waveshare ESP32-P4-NANO (bản KIT-A có kèm camera Pi để thử) | 1 | P4 + C6, MIPI-CSI 2 lane, header GPIO | Kiểm tra bước chân đầu FPC camera (0.5 hay 1.0 mm) |
| **Camera** |||||
| M02 | Camera OV9281 MIPI 2 lane (loại cho Raspberry Pi), global shutter, mono | 1 | Đầu FPC khớp chuẩn 15 chân Pi | OV9281 có trong `esp_cam_sensor` (1280×720 RAW8 mono) |
| M03 | Ống kính M12 góc rộng 100–110°, có kính lọc chỉ cho 850 nm qua | 1 | Ngàm M12 vừa module M02 | Để khung hình ≥ 160 mm ở độ cao lắp |
| M04 | Vòng LED hồng ngoại 850 nm, 12 V hoặc 24 V, 2–3 W | 1 | Vừa quanh ống kính | Nếu 12 V thì thêm M33 |
| M05 | Cáp FFC đúng loại đầu cắm M01 ↔ M02 | 1 | Dài 15–30 cm | |
| **Bánh xe** |||||
| M06 | Động cơ liền bánh ZLTECH **ZLLG65ASM250 V1.0 trục đơn** | 2 | 24 V, 4 N·m định mức / 12 N·m đỉnh, 10 A / 30 A, 500 v/ph, encoder 1024 xung, Ø170, 2.95 kg, tải 100 kg / 2 bánh | Theo bản vẽ hãng: trục M14×1.5 vát 9.9 mm, dài 43.9 mm; dây dài 600 ± 50 mm ra ở đầu trục. Màu dây pha: vàng U, xanh lá V, xanh dương W |
| M07 | Driver 2 kênh ZLAC8015D (CANopen) | 1 | 20–48 V, dòng đỉnh 30 A, CAN 25–1000 kbps (mặc định 500 kbps) | 168 × 89 × 29.7 mm, bắt vít M3; trong CAD dựng đứng mặt hẹp ở dải trái, kê 12 mm |
| M08 | Module CAN SN65HVD230 (3.3 V) | 1 | 3.3 V logic | |
| **Cảm biến** |||||
| M09 | VL53L5CX breakout (Pololu / SparkFun / ST) | 2 | 3.3 V, I²C, có chân LPn, INT | Vật cản trước / sau |
| M10 | VL6180X breakout | 4 | 3.3 V, I²C, có chân XSHUT (CE), GPIO1 | Hụt sàn 4 góc |
| M11 | VL53L0X breakout | 2 | 3.3 V, I²C, có chân XSHUT | Có kiện trên khay |
| M12 | IMU BNO085 breakout (Adafruit 4754 / SparkFun) | 1 | 3.3 V, I²C, có chân INT, RST | |
| M13 | (bỏ – không dùng khí nén) | 0 | | |
| M14 | Công tắc cuối hành trình cho xi lanh điện (microswitch) | 0–2 | Báo khay lật hết / rút hết | Chỉ cần nếu xi lanh M22 không có sẵn công tắc hành trình trong thân |
| M15 | Công tắc hành trình (microswitch có cần) | 3 | 2 cản va + 1 khay hạ hết | Dùng tiếp điểm NO |
| M16 | Nút dừng khẩn hình nấm, **2 tiếp điểm NC** | 1 | ≥ 5 A | |
| M17 | Nút nhấn START (NO, có đèn càng tốt) | 1 | | Khởi động lại sau dừng khẩn |
| **Giao tiếp** |||||
| M18 | Module mở rộng I/O TCA9535 / PCA9535 (16 chân, I²C) | 1 | 3.3 V | |
| M19 | Module opto PC817 4 kênh, đầu vào 24 V | 2 | Đầu ra kéo lên được 3.3 V | 8 đầu vào |
| M20 | Module MOSFET kích được bằng 3.3 V (kiểu AOD4184 / D4184) | 1 | **Không dùng module IRF520** | Vòng LED camera |
| M21 | (bỏ) | 0 | | |
| **Xi lanh điện lật khay** |||||
| M22 | Xi lanh điện (linear actuator) 24 V DC, **có hall phản hồi 2 kênh A/B** | **2** (đầu + đuôi, x = ±170) | Hành trình **108 mm**, khoảng cách 2 chốt khi rút 231 mm, lực đẩy **500 N** mỗi cái (cần 329 N khi kiện 20 kg sát gờ trái), ~70 mm/s → lật 40° trong ~1.6 s, tuổi thọ ≥ 100 000 lần | Ghi lại số xung hall / mm và dòng định mức. 2 cái chạy đồng bộ theo hall để khay không xoắn |
| M23 | Driver cầu H BTS7960 (hoặc driver DC 24 V ≥ 10 A, PWM 2 chiều, có đo dòng) | **2** (mỗi xi lanh 1 cái) | Logic 3.3 V hoặc 5 V | Chân R_IS / L_IS đo dòng |
| M24 | Gá bắt 2 đầu xi lanh (chốt bản lề Ø6–8) | 1 bộ | | Theo bản vẽ khay |
| M25–M26 | (bỏ – không dùng khí nén) | 0 | | |

**Lưu ý chọn xi lanh điện (v1, đã chốt lại ở v2: giữ hành trình 108 mm, chấp nhận ~1.6 s mỗi lần lật):** mô phỏng cho khay lật trong khoảng 0.5 s. Xi lanh điện thường chỉ 10–50 mm/s; với hành trình 125 mm như bản khí nén cũ sẽ mất vài giây mỗi lần đổ. Cần chọn loại tốc độ cao (≥ 100 mm/s) và **rút hành trình xuống 50–60 mm** bằng cách bắt xi lanh gần bản lề hơn (lực cần tăng lên, nên lực đẩy ≥ 200 N). Tính lại cụ thể khi có bản vẽ khay.
| **Đèn, còi** |||||
| M27 | Dải LED WS2812B 5 V | 1 | 2 dải hai bên thân | |
| M28 | IC chuyển mức 74AHCT125 (hoặc 74AHCT1G125) | 1 | | 3.3 V → 5 V cho WS2812 |
| M29 | Còi 5 V + transistor NPN | 1 | | |
| **Nguồn** |||||
| M30 | Pin tự ghép **cell 21700 Li-ion 7S4P** (28 cell 5000 mAh) + BMS 7S 40 A | 1 | 25.9 V danh định, 29.4 V đầy, ~21 V cạn; 20 Ah, ~520 Wh | Hộp nhôm 280 × 234 × 33 mm trên 8 chân đệm 12 mm, ra dây 2.5 mm² + XT60; cổng sạc XT30 riêng |
| M31 | Hạ áp 24 V → 5 V, ≥ 5 A | 1 | Đầu vào chịu ≥ 32 V | Không dùng LM2596 |
| M32 | Hạ áp / LDO 5 V → 3.3 V, ≥ 1 A | 1 | | Cấp riêng cho cụm cảm biến |
| M33 | Hạ áp 24 V → 12 V, 1 A (chỉ khi M04 là loại 12 V) | 0–1 | | |
| M34 | Contactor / rơ-le công suất cuộn 24 V, tiếp điểm ≥ 30 A, có thêm 1 tiếp điểm phụ NO | 1 | | Cắt nguồn driver bánh |
| M35 | Cầu chì ATC: 25 A (tổng, đế gắn dây); hộp A sau contactor: 20 A (ZLAC), 10 A + 10 A (2 xi lanh); hộp B trước contactor: 3 A (5 V), 2 A (vòng LED), 1 A (mạch dừng khẩn + opto) | 1 bộ | | |
| M36 | Công tắc tổng ≥ 30 A DC | 1 | | |
| M37 | 2 tiếp điểm sạc + rơ-le sạc 24 V ≥ 10 A | 1 bộ | | |
| M38 | Sạc Li-ion 7S 29.4 V ≥ 5 A (đặt ở dock) | 1 | | Đổi theo pin 7S4P |

## 3. Sơ đồ nguồn

```
Pin 24 V (M30, có BMS)
 └─ Cầu chì 25 A ─ Công tắc tổng (M36) ─┬─ [Mạch dừng khẩn, mục 7] ─ Contactor (M34) ─┬─ Cầu chì 20 A ─ ZLAC8015D (M07)
                                        │                                            ├─ Cầu chì 10 A ─ BTS7960 #1 (M23) ─ xi lanh trước (M22)
                                        │                                            └─ Cầu chì 10 A ─ BTS7960 #2 (M23) ─ xi lanh sau (M22)
                                        ├─ Cầu chì 2 A ─ (M33 24→12 V nếu cần) ─ Vòng LED (M04) ─ MOSFET Q1
                                        ├─ Cầu chì 3 A ─ Hạ áp 24→5 V (M31) ─┬─ ESP32-P4-NANO (chân 5V)
                                        │                                   ├─ Logic BTS7960 + hall xi lanh (nếu hall cấp 5 V)
                                        │                                   ├─ WS2812 (M27) + còi (M29)
                                        │                                   └─ 5→3.3 V (M32) ─ toàn bộ cảm biến I²C, TCA9535, SN65HVD230, đầu ra opto
                                        └─ Cấp +24 V cho đầu vào opto
Dock sạc ─ 2 tiếp điểm ─ rơ-le sạc (M37) ─ cổng sạc BMS
```

- **Mọi khối nối chung GND** (âm pin). Dây GND động cơ đi riêng về âm pin, không đi chung dây GND tín hiệu.
- Cảm biến lấy 3.3 V từ M32, **không** lấy từ chân 3V3 của bo NANO (dòng đỉnh của 2 VL53L5CX + 4 VL6180X + IMU khá lớn).
- Tụ 470–1000 µF 35 V gần đầu vào ZLAC8015D và gần đầu vào M31.

## 4. Bảng tín hiệu nối vào ESP32-P4

Cột "Chân P4" **để trống**, phiên làm tiếp điền sau khi đối chiếu header ESP32-P4-NANO. Cột "Yêu cầu" cho biết chân phải có khả năng gì.

| # | Tín hiệu | Hướng | Nối tới | Yêu cầu chân | Chân P4 |
|---|---|---|---|---|---|
| 1 | CSI CLK±, D0±, D1± | vào | M02 qua FFC | Cổng MIPI-CSI của bo | đầu FPC |
| 2 | I2C0_SDA | 2 chiều | SCCB camera, M12, M18, 2×M11 | Waveshare ghi SCCB dùng chung GPIO7/8 | 7 (kiểm tra) |
| 3 | I2C0_SCL | ra | như trên | | 8 (kiểm tra) |
| 4 | I2C1_SDA | 2 chiều | 2×M09, 4×M10 | GPIO bất kỳ | |
| 5 | I2C1_SCL | ra | như trên | | |
| 6 | CAN_TX | ra | M08 TXD | GPIO bất kỳ (TWAI) | |
| 7 | CAN_RX | vào | M08 RXD | GPIO bất kỳ | |
| 8 | CLIFF_INT | vào | GPIO1 của 4×M10 nối chung (open-drain) | Có ngắt, kéo lên 10k | |
| 9 | TOF_F_INT | vào | INT M09 trước | Có ngắt | |
| 10 | TOF_R_INT | vào | INT M09 sau | Có ngắt | |
| 11 | IMU_INT | vào | H_INTN của M12 | Có ngắt | |
| 12 | EXP_INT | vào | INT của M18 | Có ngắt | |
| 13 | BUMP_F | vào | Opto ← M15 cản va trước | Có ngắt | |
| 14 | BUMP_R | vào | Opto ← M15 cản va sau | Có ngắt | |
| 15 | ESTOP_SENSE | vào | Opto ← tiếp điểm NC2 của M16 | Có ngắt | |
| 16 | TRAY_DOWN | vào | Opto ← M15 khay hạ hết | (có thể chuyển sang TCA9535) | |
| 17 | ACT_END_EXT | vào | Opto ← M14 cuối hành trình đẩy (nếu có) | (có thể chuyển sang TCA9535) | |
| 18 | ACT_END_RET | vào | Opto ← M14 cuối hành trình rút (nếu có) | (có thể chuyển sang TCA9535) | |
| 19 | ACT1_RPWM | ra | RPWM BTS7960 #1 (đẩy ra, lật khay) | Có PWM (MCPWM / LEDC) | |
| 20 | ACT1_LPWM | ra | LPWM BTS7960 #1 (rút về, khay hạ) | Có PWM | |
| 21 | LED_RING | ra | Gate Q1 (M20) → vòng LED M04 | Có PWM (LEDC) | |
| 22 | LED_DATA | ra | M28 → WS2812 M27 | Có RMT | |
| 23 | V_BAT | vào | Cầu chia 100k / 10k từ +24 V, tụ 100 nF | **Chân ADC** | |
| 24 | ACT1_IS | vào | R_IS + L_IS BTS7960 #1 qua cầu chia / kẹp áp ≤ 3.3 V | **Chân ADC** | |
| 25 | CAM_STROBE | vào | FSTROBE của OV9281 (nếu module đưa ra) | Tuỳ chọn | |
| 26 | ACT_EN | ra | R_EN + L_EN của **cả 2** BTS7960 nối chung | GPIO bất kỳ | |
| 27 | ACT1_HALL_A | vào | Hall A xi lanh trước | **PCNT**, có ngắt | |
| 28 | ACT1_HALL_B | vào | Hall B xi lanh trước | **PCNT** (cùng đơn vị với A, đếm 2 chiều) | |
| 29 | ACT2_RPWM | ra | RPWM BTS7960 #2 | Có PWM | |
| 30 | ACT2_LPWM | ra | LPWM BTS7960 #2 | Có PWM | |
| 31 | ACT2_IS | vào | R_IS + L_IS BTS7960 #2 qua cầu chia / kẹp áp | **Chân ADC** | |
| 32 | ACT2_HALL_A | vào | Hall A xi lanh sau | **PCNT** (đơn vị PCNT thứ 2) | |
| 33 | ACT2_HALL_B | vào | Hall B xi lanh sau | **PCNT** | |

Nếu không đủ chân: chuyển 16–18 sang TCA9535 (ngắt chung qua EXP_INT, #12); 25 (CAM_STROBE) bỏ trước. ESP32-P4 có 4 đơn vị PCNT nên đủ cho 2 xi lanh.

### Chân của TCA9535 (M18), địa chỉ 0x20 trên I2C0

| Chân | Tín hiệu | Hướng |
|---|---|---|
| P0.0 | XSHUT VL6180X trước trái | ra |
| P0.1 | XSHUT VL6180X trước phải | ra |
| P0.2 | XSHUT VL6180X sau trái | ra |
| P0.3 | XSHUT VL6180X sau phải | ra |
| P0.4 | LPn VL53L5CX trước | ra |
| P0.5 | LPn VL53L5CX sau | ra |
| P0.6 | XSHUT VL53L0X khay 1 | ra |
| P0.7 | XSHUT VL53L0X khay 2 | ra |
| P1.0 | RST BNO085 | ra |
| P1.1 | Còi (qua transistor) | ra |
| P1.2 | Rơ-le sạc (M37) | ra |
| P1.3 | Báo có điện dock (qua opto) | vào |
| P1.4 | Nút START (đọc trạng thái) | vào |
| P1.5 | Camera power / reset (nếu module có chân) | ra |
| P1.6–P1.7 | Dự phòng (hoặc TRAY_DOWN, ACT_END_EXT, ACT_END_RET nếu thiếu chân P4) | vào |

## 5. Địa chỉ I²C

Các ToF của ST đều mặc định 0x29. Lúc khởi động, P4 giữ tất cả ở XSHUT/LPn = 0, rồi bật từng con và ghi địa chỉ mới.

| Bus | Thiết bị | Địa chỉ (7 bit) |
|---|---|---|
| I2C1 (an toàn, 400 kHz) | VL53L5CX trước / sau | 0x30 / 0x31 |
| | VL6180X trước trái / trước phải / sau trái / sau phải | 0x32 / 0x33 / 0x34 / 0x35 |
| I2C0 (phụ, 400 kHz) | OV9281 (SCCB) | 0x60 (kiểm tra datasheet) |
| | BNO085 | 0x4A (hoặc 0x4B) |
| | TCA9535 | 0x20 |
| | VL53L0X khay 1 / khay 2 | 0x36 / 0x37 |

- Điện trở kéo lên: 2.2k cho I2C1, 4.7k cho I2C0 (bỏ bớt nếu breakout đã có sẵn).
- Dây tới 2 VL53L0X trên khay đi qua bản lề: cáp mềm có vỏ chống nhiễu, ≤ 30 cm; dài hơn thì thêm IC đệm I²C (P82B715 hoặc tương đương).

## 6. Cách nối từng nhóm

### 6.1 Camera
- M02 → M01 bằng cáp FFC M05. Kiểm tra đúng mặt tiếp xúc của cáp.
- Ống kính M03 lắp lên M02; vòng LED M04 quanh ống kính.
- Vòng LED: `+V LED → (+)`, `(−) → Drain Q1`, `Source Q1 → GND`, `Gate Q1 ← LED_RING`.

### 6.2 Driver và bánh
- M08: `VCC → 3.3 V`, `GND`, `TXD ← CAN_TX`, `RXD → CAN_RX`, `CANH / CANL → ZLAC8015D` bằng dây xoắn đôi.
- Điện trở 120 Ω ở hai đầu bus CAN (module M08 thường có sẵn; ZLAC8015D kiểm tra có công tắc điện trở đầu cuối không).
- Tốc độ CAN 500 kbps (theo cấu hình driver).
- Động cơ M06 → ZLAC8015D: 3 dây pha U/V/W, dây hall, dây encoder, **theo đúng tài liệu của driver**. Encoder không nối vào P4; P4 đọc tốc độ / vị trí bánh qua CAN.
- Cài thời gian chờ mất lệnh (heartbeat / timeout) trên driver ≈ 200 ms.

### 6.3 Cảm biến I²C
- Mỗi breakout: `VIN → 3.3 V (M32)`, `GND`, `SDA`, `SCL` vào đúng bus ở mục 5.
- XSHUT / LPn → chân TCA9535 ở mục 4.
- INT / GPIO1 → chân P4 ở mục 4 (#8–#11).

### 6.4 Đầu vào 24 V qua opto (M19)
Mọi tín hiệu 24 V phải qua opto, **không nối thẳng vào P4**. Đầu ra opto: collector → chân P4 + điện trở kéo lên 10k lên 3.3 V, emitter → GND. Tích cực mức thấp.

| Thiết bị | Cách nối đầu vào opto |
|---|---|
| Công tắc hành trình M15 (NO) | `+24 V → công tắc → R (theo module) → opto (+)`, `opto (−) → 0 V` |
| Công tắc cuối hành trình xi lanh M14 (nếu có) | Như công tắc hành trình |
| Tiếp điểm NC2 của dừng khẩn | Như công tắc hành trình; ESTOP_SENSE = mức "không có điện" khi đã bấm |

### 6.5 Xi lanh điện (M22) và driver BTS7960 (M23)

| Chân BTS7960 | Nối |
|---|---|
| B+ / B− | +24 V nhánh cầu chì 10 A (sau contactor) / GND |
| M+ / M− | 2 dây động cơ của xi lanh (đảo nếu chiều đẩy bị ngược) |
| VCC / GND | 5 V (hoặc 3.3 V, theo module) / GND chung |
| RPWM | ← ACT_RPWM (đẩy ra = lật khay) |
| LPWM | ← ACT_LPWM (rút về = khay hạ) |
| R_EN, L_EN | ← ACT_EN (nối chung) |
| R_IS, L_IS | → ACT1_IS / ACT2_IS qua cầu chia / kẹp áp để không quá 3.3 V |

| Dây hall của xi lanh | Nối |
|---|---|
| Nguồn hall | 5 V (hoặc theo datasheet xi lanh) |
| GND | GND chung |
| Hall A / Hall B | → ACT_HALL_A / ACT_HALL_B. Nếu ra kiểu open-collector: kéo lên 3.3 V bằng 4.7k. Nếu ra mức 5 V: cầu chia 10k / 20k |

Cách điều khiển:
- P4 đếm xung A/B bằng PCNT (đếm 2 chiều) để biết vị trí piston.
- Lúc khởi động: rút xi lanh về hết (dừng khi công tắc cuối hành trình tác động hoặc dòng ACT_IS tăng vọt), đặt bộ đếm = 0.
- Lật khay: PWM đẩy ra, giảm tốc gần cuối, dừng khi đủ số xung ứng với 40° (đo khi lắp ráp). Hạ khay: rút về tới 0 rồi kiểm tra TRAY_DOWN.
- Dòng ACT_IS vượt ngưỡng (kẹt kiện) hoặc không có xung hall khi đang cấp PWM: dừng xi lanh, báo lỗi về máy chủ.
- Dừng khẩn cắt luôn nguồn BTS7960 (đi sau contactor).

### 6.5b Vòng LED camera (M20)
- Như 6.1, MOSFET Q1.

### 6.6 Đèn, còi
- WS2812: `5 V`, `GND`, `DIN ← M28 ← LED_DATA`. Điện trở 330 Ω nối tiếp chân DIN, tụ 1000 µF ở đầu dải.
- Còi: transistor NPN do TCA9535 P1.1 điều khiển.

### 6.7 Analog
- V_BAT: `+24 V → 100k → nút ADC → 10k → GND`, tụ 100 nF từ nút ADC xuống GND (29.4 V đầy → 2.67 V; 21 V cạn → 1.91 V).
- ACT_IS: điện áp ra ở R_IS / L_IS của BTS7960 qua cầu chia (chọn theo điện trở IS của module) và diode kẹp lên 3.3 V.

## 7. Mạch dừng khẩn (phần cứng)

```
+24 V ─ cầu chì ─ [M16 NC1] ─┬─ [M17 START, NO] ─┬─ cuộn contactor M34 ─ 0 V
                             └─ [M34 tiếp điểm phụ NO] ─┘   (tự giữ)
Tiếp điểm chính M34: +24 V ─→ cầu chì 20 A ─→ ZLAC8015D
                     +24 V ─→ cầu chì 10 A ─→ BTS7960 (xi lanh điện)
M16 NC2 ─→ opto ─→ ESTOP_SENSE (báo P4)
```

- Bấm dừng khẩn: NC1 mở, contactor nhả, **driver bánh và xi lanh điện mất điện ngay** dù P4 đang làm gì.
- Nhả nút dừng khẩn: contactor **không** tự đóng lại; phải bấm START (mạch tự giữ), tránh robot tự chạy khi vừa nhả nút.
- Cản va (M15): chỉ báo về P4 (phanh mềm qua CAN). Có thể nối tiếp thêm vào NC1 nếu muốn cản va cũng cắt cứng.

## 8. Bảng dây

| Đoạn | Tiết diện gợi ý | Đầu nối gợi ý |
|---|---|---|
| Pin → công tắc tổng → contactor → driver | 2.5 mm² (AWG 14) | XT60 / XT90, cos bắt vít |
| Driver → động cơ (pha) | Theo cáp của động cơ | Theo động cơ |
| Nhánh 24 V xi lanh điện (BTS7960 → xi lanh) | 1.0 mm² (AWG 18–16) | XT30 / cầu đấu |
| Nhánh 24 V vòng LED | 0.5 mm² | JST-VH |
| Hall xi lanh | 0.2–0.3 mm², có vỏ chống nhiễu | JST-XH 4 chân |
| 5 V tới bo NANO, WS2812 | 0.75 mm² | JST-XH 2 chân |
| I²C, ngắt, XSHUT | 0.2–0.3 mm² (AWG 24–26) | JST-GH / JST-SH 4–6 chân |
| CAN | Xoắn đôi 0.3 mm² | JST-GH 3 chân (H, L, GND) |
| Opto đầu vào | 0.3–0.5 mm² | Cầu đấu |

## 9. Ghi chú

- Robot dùng **xi lanh điện**, không dùng khí nén. Báo cáo `docs/bao_cao/main.tex` hiện vẫn ghi phương án khí nén (xi lanh Ø25, van, máy nén, cảm biến áp) và Pi 5 + STM32; đó là bản cũ, tài liệu này mới hơn.
- Đây là bản nháp; chân P4, địa chỉ SCCB của OV9281, công tắc điện trở CAN của ZLAC8015D phải kiểm tra theo datasheet / schematic thật.
- Thông số cơ khí liên quan (đường kính bánh, vị trí cảm biến) nằm trong báo cáo `docs/bao_cao/main.tex` (bảng cảm biến) và `config/robot.yaml`. Nếu đổi đường kính bánh thì sửa `wheels` trong `config/robot.yaml`.
- Chọn động cơ: lực cần ~1.24 N·m mỗi bánh khi tăng tốc 0.8 m/s² với robot 35 kg đầy tải; chọn ≥ 3 N·m định mức. Tốc độ bánh 153 vòng/phút ở 1.2 m/s (bánh Ø150), tối đa ~240 vòng/phút.

## 10. Thay đổi v2 và bố trí trong CAD (2026-12-22)

Bản CAD: chạy `exec(open("tools/cad_robot.py").read())` trong FreeCAD → `models/robot/cad/agv.FCStd` (nhóm *Mạch điện*, *Cảm biến*, *Dây điện, đầu nối, dây rút*, *Nút, công tắc*).

**Đổi so với v1**
- Động cơ: chốt ZLTECH ZLLG65ASM250 V1.0 trục đơn (thông số mục 2). Trục kẹp vào tấm gá thép 8 mm giữa 2 cột khung, bánh thò ra ngoài khung; khoảng cách 2 bánh 511 mm. Mục 9 dòng "chọn động cơ" (bánh Ø150) đã cũ: bánh giờ Ø170.
- Xi lanh: 2 cái ở đầu / đuôi (x = ±170 mm) → 2 BTS7960, 2 cầu chì 10 A, thêm tín hiệu ACT2_* (mục 4, #29–#33), ACT_EN dùng chung.
- Pin: cell 21700 Li-ion 7S4P thay LiFePO4 8S; sạc ở dock đổi sang 29.4 V.
- IMU vẫn ở x = y = 0 nhưng nâng lên tấm mạch trên hộp pin (z ≈ 103 mm thay vì 65 mm). Lưu ý: IMU giờ gần contactor và dây 24 V hơn, nên hiệu chuẩn từ kế sau khi lắp xong hoặc tắt từ kế (dùng chế độ game rotation vector của BNO085).
- Cản va nổi 5 mm trên 2 chốt dẫn + lò xo để đè công tắc hành trình phía sau.

**Bố trí (toạ độ mm, gốc tâm robot trên sàn)** – ảnh: `media/images/cad_dien/` (tam_mach_tren, tam_mach_nghieng, nua_nguon, nua_tin_hieu)
- Tấm mạch mica 3 mm trên 4 trụ đồng M3×10 bắt vào mép hộp pin, mặt trên z = 98.3.
- Máng đi dây nhựa có rãnh 25 × 25 chạy dọc mép bắc (y = 90…115) và mép nam (y = −115…−90). Một máng ngang ở x = −45…−20 chia tấm mạch làm 2 nửa và nối 2 máng mép.
- **Nửa nguồn (x < −45)**, mọi cầu đấu quay về phía máng:
  - bo cầu chì tổng: XT60 đực đứng, dây pin cắm giắc XT60 cái từ trên xuống; cầu chì 25 A; cầu đấu OUT / GND;
  - thanh cái +24 V và thanh cái GND (đế nhựa + thanh đồng + 4 vít M4; thanh GND là điểm sao về âm pin);
  - contactor có 2 cọc M5 và 4 vít A1 / A2 / 13 / 14;
  - bo cầu chì A (20 / 10 / 10 A) và bo cầu chì B (3 / 2 / 1 A), cầu đấu quay vào máng giữa;
  - bo rơ-le sạc (Finder 40.11), cầu đấu quay ra mép tây;
  - hạ áp 5 V.
- **Nửa tín hiệu (x > −20)**:
  - P4 trên trụ 8 mm; IMU ở đúng tâm;
  - mạch phụ đục lỗ 76 × 42 gom toàn bộ giắc ra cảm biến, LED, hall, khay, rơ-le, nguồn 5 V, V_BAT;
  - TCA9535, CAN, LDO;
  - 2 opto và MOSFET, cầu đấu quay về máng nam.
- ZLAC8015D dựng đứng ở dải trái (y = 120–150), kê 12 mm cho cáp động cơ phải luồn bên dưới.
- 2 BTS7960 (IBT-2: 2 chip TO-263-7 dưới tản nhiệt, cầu đấu B+ / B− / M+ / M−, header 8 chân) ở dải phải, cạnh từng xi lanh.
- Công tắc tổng, START, dừng khẩn ở mặt sau. 2 công tắc cản va nằm sau vỏ, cần gạt thò qua khe.

**Đi dây (quy tắc trong CAD)**
- **Đi thẳng góc:** mọi đoạn dây song song trục x / y / z (script tự đếm đoạn chéo, hiện = 0). Chỉ cuộn dây thừa và vòng dây mềm ở bản lề khay là không thẳng góc.
- **Làn cố định:** mỗi dây có 1 làn riêng trong máng / bó (lưới 6 × 6, bước 3.3 mm), nên dây chạy song song, không đè nhau. Hiện dùng 35/36 làn: thêm dây thì cần máng to hơn.
- **Ra vào máng:** cầu đấu vít nằm sát thành máng, dây đi thẳng qua rãnh vào máng. Giắc Dupont / JST thì dây lên đứng rồi rẽ vuông góc về máng. Cáp ngắn giữa P4 và các module bên cạnh đi vuông góc trên tấm mạch, mỗi cáp một tầng cao (cách nhau 3.5 mm).
- **Bó dây ngoài tấm mạch:** dây ra khỏi máng ở x = ±120, đi lên rồi gom thành 2 bó dưới 2 giằng ngang trên khung (z ≈ 178). Bó trước tới ToF trước, 2 hụt sàn trước, cản va, tiếp điểm sạc, dải LED. Bó sau tới ToF sau, 2 hụt sàn sau, cản va sau, dừng khẩn, START, công tắc tổng. Cứ khoảng 60 mm có 1 dây rút ôm bó và 1 đế dán dưới giằng.
- **Cỡ dây:**
  - 2.5 mm² silicone: pin → XT60 → cầu chì 25 A → công tắc tổng → thanh cái +24 V, và nhánh ZLAC;
  - 1.0 mm²: 2 nhánh xi lanh, hạ áp;
  - 1.5 mm²: sạc;
  - 0.5 mm²: LED vòng, dừng khẩn, cấp 24 V cho opto;
  - 0.75 mm²: 5 V về mạch phụ;
  - tín hiệu: cáp Dupont / JST nhiều lõi, cáp hall 5 lõi có lưới chống nhiễu.
- **Cáp động cơ (dài 600 mm):**
  - bánh trái thừa ~200 mm, cuộn 1.9 vòng Ø80 cạnh ZLAC;
  - bánh phải đi qua rãnh dưới pin, dài vừa đủ, không cuộn;
  - độ dài đo trong CAD: pha 591 / 579 mm, encoder 603 / 582 mm.
- **Cáp FFC camera:** đi qua rãnh dưới pin và hành lang trước (x = 150), dài ~320 mm → mua cáp **400 mm**. Cáp 300 mm ở bản trước không đủ.
- **Dây xi lanh:** có vòng dư 1.5 vòng cạnh BTS7960 để chốt đáy xoay được.
- **Bó I²C0 lên khay:** qua lỗ nắp cạnh bản lề, có vòng dây mềm cho khay lật 40°.
- **Đã kiểm tra:** dây không chạm chi tiết nào ở 0° và 40°. Dây qua vỏ / nắp đều qua lỗ có đệm cao su.

**File 3D**
- `cad/parts/`: M01 ESP32-P4-NANO (Waveshare), M09 VL53L5CX, M10 VL6180X, M11 VL53L0X (Pololu), M12 BNO085 (Adafruit).
- `cad/parts/kicad/`: thư viện KiCad: header 2.54, cầu đấu Phoenix MKDS 1.5, JST-XH, XT60, TO-263-7, TO-252, SOIC-8, TSSOP-24, DIP-4, tụ, rơ-le Finder, đế cầu chì lưỡi. Các module (BTS7960, SN65HVD230, TCA9535, PC817, AOD4184, hạ áp, LDO, bo cầu chì) được ghép từ các linh kiện này trên PCB, nhưng **cỡ bo và vị trí linh kiện là ước lượng**. Khi chốt mã mua thì sửa trong `tools/cad_dien.py` (các khối `Mod(...)`).
- Vẽ theo bản vẽ hãng: ZLAC8015D, động cơ ZLLG65ASM250.
- Contactor, thanh cái: vẽ khối có cọc vít.

**Chưa xong**
- Cột "Chân P4" (mục 4) vẫn chưa điền. Gán Dupont trên header P4 trong CAD (W1–W4, E1–E6) mới là theo nhóm, chưa theo từng chân.
- Vị trí cầu đấu / giắc trên ZLAC8015D và đầu FPC camera trên P4 là ước lượng.
- 3 dây cấp từ cầu chì 1 A đang cùng vào 1 vít; khi làm thật nên dùng cầu đấu nhân 1 → 3.
