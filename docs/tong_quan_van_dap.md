# Tổng quan dự án + chuẩn bị vấn đáp

Nhánh `claude/ve-robot-zltech`. Số liệu lấy từ `config/robot.yaml`, `config/warehouse.yaml`, `docs/dien/so_do_noi_day.md`, README và các lần chạy thử mô phỏng.

## 0. Tài liệu nằm ở đâu

| Cần gì | File |
|---|---|
| **Hướng dẫn vẽ robot trên FreeCAD, từng bước** | `docs/huong_dan_ve_robot_zltech.md` (Bước 0–11) |
| Toạ độ 74 sợi dây (phụ lục Bước 9) | `docs/huong_dan_ve_robot_zltech_day.md` |
| Ảnh kết quả vẽ + MuJoCo | `docs/huong_dan_ve_robot_zltech/hinh/` |
| Macro dựng bản mẫu đúng theo hướng dẫn | `tools/freecad/build_zltech_mau.FCMacro` |
| Macro xuất mesh FreeCAD → MuJoCo | `tools/freecad/export_links.FCMacro` |
| CAD đầy đủ chi tiết (sinh bằng script) | `tools/cad_robot.py` + `tools/cad_dien.py` → `models/robot/cad/agv.FCStd` |
| Sơ đồ điện, danh sách linh kiện | `docs/dien/so_do_noi_day.md`, `media/images/so_do_dien/so_do_dau_noi.pdf` (3 tờ A2) |
| Thông số robot / kho | `config/robot.yaml`, `config/warehouse.yaml` |

## 1. Giới thiệu 30 giây

> Nhóm mô phỏng một **trung tâm phân loại bưu kiện** dùng đội **40 robot AGV lật khay**, chạy trên **MuJoCo** và nối với **ROS 2 Humble**. Kiện đi vào từ 15 băng tải. Robot nhận kiện, chạy trên sàn lưới có mã QR tới đúng lỗ của địa chỉ đích, rồi **lật khay sang phải 40°** để kiện rơi xuống bao dưới sàn. Robot không dùng lidar: nó biết vị trí nhờ **camera đọc mã QR dưới sàn**, còn việc tránh va chạm do **máy chủ giữ chỗ từng ô** đảm nhiệm (A* theo thời gian + khoá ô). Robot được thiết kế đầy đủ trên **FreeCAD**: khung, 2 động cơ liền bánh ZLTECH, 2 xi lanh điện, pin 21700 7S4P, mạch ESP32-P4 và cả **dây điện**. Bản vẽ được đưa thẳng vào MuJoCo để chạy mô phỏng.

## 2. Kiến trúc (đi từ ngoài vào trong)

```
config/*.yaml ──► tools/gen_world.py ──► models/world/warehouse.xml + maps/   (kho)
              └─► tools/gen_robot.py ──► models/robot/robot.xml               (vật lý robot)
FreeCAD (agv.FCStd) ──► export_links.FCMacro ──► mesh ──► cad_to_mjcf.py ──► robot_cad.xml (robot nhìn như CAD)
controller/agv.py      điều khiển 1 robot: quay tại chỗ, chạy thẳng bám đường, lật / hạ khay
sim/traffic.py         điều phối đội: luật một chiều + Windowed Cooperative A* + khoá ô + gỡ kẹt
sim/dispatch.py, orders.py   giao việc theo đơn hàng
sim/conveyor.py, station.py  băng tải tích luỹ, máng, cửa treo
ros2_ws/sorting_bridge       cầu nối ROS 2: /map, TF robot, marker, lệnh goal_cell → RViz
```

## 3. Số liệu cần thuộc

| Hạng mục | Giá trị |
|---|---|
| Kho | Sàn nâng 49.6 × 20.8 m, cao 1.5 m, lưới 62 × 26 ô, ô 0.8 m |
| Lỗ thả | 224 lỗ 0.6 × 0.6 m (14 cột × 16 lỗ), bao hứng dưới sàn |
| Nhận hàng | 15 băng tải ở mép Bắc, máng dốc + cửa treo + cảm biến quang |
| Khu sạc | 40 dock ở đầu Đông |
| Robot | 0.50 × 0.44 m (lọt trong ô 0.8 m), mặt khay cao 0.308 m, khay 0.52 × 0.52 m, tải tối đa 20 kg, ~38 kg trong mô phỏng |
| Dẫn động | Vi sai, 2 động cơ liền bánh ZLTECH ZLLG65ASM250, Ø170, khoảng cách 2 bánh 511 mm, 4 N·m định mức / 12 N·m đỉnh, driver ZLAC8015D (CANopen) |
| Chạy | Tối đa 1.2 m/s, gia tốc 0.8 m/s² (giữ kiện không trượt), quay tại chỗ 2 rad/s |
| Khay | Bản lề ở mép phải, lật 0–40° (có chặn cơ khí) |
| Xi lanh | 2 xi lanh điện 24 V có hall, ở x = ±170, 500 N, hành trình 108 mm, 70 mm/s → lật hết trong ~1.6 s. Lực cần thực tế: 329 N/cái (kiện 20 kg sát gờ trái) |
| Pin | Cell 21700 Li-ion 7S4P: 25.9 V, 20 Ah (~520 Wh), BMS 40 A |
| Xử lý | Waveshare ESP32-P4-NANO (P4 xử lý + C6 Wi-Fi 6) |
| Cảm biến | Camera OV9281 global shutter (đọc QR), 2 × VL53L5CX (vật cản trước / sau), 4 × VL6180X (hụt sàn), 2 × VL53L0X (có kiện trên khay), IMU BNO085, encoder bánh, hall xi lanh, 3 công tắc hành trình (2 cản va + khay hạ), nút dừng khẩn |
| Đội | 40 AGV; 760–800 kiện/giờ khi đặt 1 800 đơn/giờ; không va chạm (khoảng cách tâm nhỏ nhất 0.74 m). Bản đầu chỉ đạt 200 kiện/giờ |
| Mô phỏng | MuJoCo, bước 2 ms (đội: 4 ms, ~1.8× thời gian thực) |

## 4. Câu hỏi vấn đáp thường gặp

### 4.1 Tổng quan

**Bài toán là gì? Vì sao dùng robot lật khay?**
Phân loại bưu kiện theo địa chỉ đích ở quy mô lớn. Robot lật khay (kiểu "t-sort") rẻ hơn băng chia chọn cố định, dễ mở rộng (thêm robot là tăng năng suất) và đổi bố trí kho chỉ cần sửa file cấu hình.

**Vì sao chọn MuJoCo?**
Tính tiếp xúc và ma sát nhanh, ổn định, nên mô phỏng được kiện trượt trên khay / máng và rơi vào bao. Có ràng buộc vòng kín (cơ cấu xi lanh – khay), chạy được 40 robot gần thời gian thực, và có Python API để viết điều khiển và điều phối.

**ROS 2 dùng để làm gì?**
Gói `sorting_bridge` chạy mô phỏng, phát `/map`, TF của từng robot và marker kho lên RViz, và nhận lệnh `goal_cell` để gửi robot tới một ô. Đây là lớp giao tiếp để sau này thay mô phỏng bằng robot thật.

### 4.2 Kho

**Vì sao ô lưới 0.8 m?**
Robot 0.50 × 0.44 m, chừa ~15 cm mỗi bên, nên robot quay tại chỗ trong một ô không chạm sang ô bên cạnh.

**Làn cột rộng 4 ô để làm gì?**
2 ô sát lỗ để robot dừng lật khay, 2 ô giữa để chạy vào / ra. Robot đang đổ hàng không chặn đường robot khác.

**Khu nhận hàng hoạt động thế nào?**
1. Kiện chạy trên băng, trượt xuống máng, dừng ở cửa treo.
2. Cảm biến quang báo máng đã có kiện thì băng dãy đó dừng.
3. Robot vào ô nhận hàng: cửa lật lên, kiện trượt vào khay.
4. Robot lùi ra rồi chạy đi, cửa đóng, băng chạy tiếp.

Băng tích luỹ theo vùng: kiện chỉ chạy khi kiện phía trước cách ≥ 0.75 m.

### 4.3 Cơ khí robot

**Vì sao khay chỉ lật một phía?**
Chỉ cần 1 bản lề và 1 cụm dẫn động, nên đơn giản và cứng vững hơn. Robot quay tại chỗ cho lỗ nằm bên phải rồi mới lật, mất thêm khoảng 1–2 s nhưng giảm một nửa cơ cấu.

**Vì sao 2 xi lanh mà không phải 1?**
Đặt 2 xi lanh ở 2 đầu khay (x = ±170) thì khay được đẩy đều, không bị xoắn khi kiện nằm lệch về một đầu. Phần giữa thân còn trống cho camera QR, pin và mạch. Hai xi lanh chạy đồng bộ theo xung hall.

**Vì sao xi lanh điện thay cho khí nén?**
Không cần máy nén, bình khí, van. Ít bảo trì, không rò khí, và đo được hành trình bằng hall (biết khay đang ở góc nào). Đổi lại xi lanh điện chậm hơn: ~1.6 s thay vì ~0.5 s. Nhóm chấp nhận và giữ hành trình 108 mm để lực cần vừa phải.

**Lực xi lanh tính thế nào?**
Lấy mô-men quanh trục bản lề do trọng lượng khay (~4.5 kg) cộng kiện 20 kg (đặt ở vị trí xấu nhất là sát gờ trái), chia cho cánh tay đòn của lực xi lanh và chia cho 2 xi lanh. Ra khoảng 329 N mỗi cái, nên chọn loại 500 N (hệ số an toàn ~1.5). Phần tính nằm cuối `tools/cad_robot.py`.

**Vì sao dùng động cơ liền bánh?**
Động cơ, hộp giảm tốc, encoder và lốp gộp làm một, chỉ cần kẹp trục M14 vào tấm gá. Gọn, chịu tải 100 kg / 2 bánh. Driver ZLAC8015D điều khiển cả 2 bánh qua CANopen.

**Robot có bị lật ngang khi đổ kiện không?**
Có kiểm tra: đa giác tựa gồm 2 bánh và 2 bi đỡ; tính mô-men giữ khi kiện 20 kg trượt qua mép phải khay. Pin, động cơ và mạch đặt thấp để hạ trọng tâm (`tools/cad_robot.py`, phần kiểm tra chống lật).

### 4.4 Điện, an toàn

**Sơ đồ nguồn?**
- Pin 24 V → cầu chì 25 A → công tắc tổng.
- Từ công tắc tổng đi qua **contactor**: cầu chì 20 A cho ZLAC (bánh), 10 A + 10 A cho 2 BTS7960 (xi lanh).
- Nhánh không qua contactor: hạ áp 24→5 V cho ESP32, LED, rồi 5→3.3 V cho cảm biến.
- Mọi khối nối chung GND. Dây âm động cơ đi riêng về âm pin.

**Dừng khẩn hoạt động thế nào?**
3 lớp:
1. **Phần cứng:** nút dừng khẩn (NC1) cắt cuộn contactor, driver bánh và xi lanh mất điện ngay, không phụ thuộc phần mềm. Nhả nút ra cũng không tự chạy lại: phải bấm START (mạch tự giữ).
2. **Driver bánh:** tự phanh nếu mất lệnh CAN quá 200 ms.
3. **Watchdog trong ESP32-P4:** mất Wi-Fi quá 1 s thì robot dừng tại ô đang giữ.

**Vì sao chọn ESP32-P4?**
Có cổng camera MIPI-CSI để đọc QR tại chỗ, đủ mạnh xử lý ảnh. Chip C6 trên cùng bo lo Wi-Fi 6. Có CAN (TWAI), 4 bộ đếm xung PCNT cho hall 2 xi lanh, đủ PWM / ADC.

**Đi dây trong CAD theo quy tắc gì?**
- Mọi đoạn song song trục X/Y/Z.
- Dây đi trong máng 25 × 25 trên tấm mica; mỗi dây một làn cố định (lưới 6 × 6) nên không đè nhau.
- Ra khỏi tấm mạch thì gom thành 2 bó dưới 2 giằng ngang khung, có dây rút.
- Dây lên khay có một vòng dây mềm qua bản lề, dư đủ cho khay lật 40°.
- Cỡ dây theo dòng: 2.5 mm² cho nguồn chính, 1.0 mm² cho xi lanh, 0.5 mm² cho tín hiệu.

### 4.5 Cảm biến, định vị

**Không có lidar thì robot biết mình ở đâu?**
Mỗi ô sàn có một mã QR. Camera OV9281 (global shutter, không nhoè khi chạy) nhìn xuống qua lỗ ở tâm sàn đỡ, đọc mã ra (ô, hướng) và độ lệch so với tâm ô. Giữa 2 ô dùng encoder bánh + IMU để ước lượng tiếp.

**Vì sao không cần lidar để tránh va chạm?**
Máy chủ giữ chỗ từng ô theo thời gian: robot chỉ được vào ô đã khoá được. ToF trước / sau là lớp an toàn phụ, phát hiện vật lạ hoặc người trên đường.

**Cảm biến hụt sàn để làm gì?**
4 VL6180X ở 4 góc gầm phát hiện mép lỗ thả hoặc mép sàn trước khi bánh / bi đỡ tới. Sàn cao 1.5 m nên đây là an toàn bắt buộc.

**Làm sao biết đã đổ kiện xong?**
2 VL53L0X trên gờ trái khay chiếu ngang mặt khay: hết vật cản thì khay đã trống. Hall xi lanh và công tắc "khay hạ hết" xác nhận khay đã về ngang.

### 4.6 Điều khiển 1 robot (`controller/agv.py`)

**Robot đi tới một ô thế nào?**
1. Quay tại chỗ về hướng đích.
2. Chạy thẳng, bám đoạn thẳng (sửa lệch ngang), giới hạn gia tốc 0.8 m/s² để kiện không trượt.
3. Dừng trong sai số 2 cm.
4. Tới ô thả thì quay cho lỗ nằm bên phải, lật khay, chờ, hạ khay.

Kết quả đo: dừng lệch ~1 cm, kiện rơi đúng bao.

**Trong mô phỏng xi lanh điện được mô hình thế nào?**
- Mỗi xi lanh là 2 body: thân xoay quanh chốt đáy (khớp hinge) và cần trượt trong thân (khớp slide).
- Đầu cần nối vào khay bằng ràng buộc `connect`, thành cơ cấu tay quay – con trượt khép kín.
- Bộ chấp hành là actuator vận tốc: lệnh ±70 mm/s, lực giới hạn ±500 N, chạy tới cuối hành trình thì dừng. Giống động cơ DC + vít me của xi lanh thật.

**Vì sao trong mô phỏng ma sát khay là 0.5?**
Nhôm với carton có ma sát khoảng 0.4–0.5, nên kiện bắt đầu trượt khi khay nghiêng khoảng 27°, trước khi tới 40°. Nếu để ma sát 1.0 thì kiện không trượt ra khi khay lật chậm.

### 4.7 Điều phối đội (`sim/traffic.py`, `sim/dispatch.py`)

**40 robot tránh nhau thế nào?** 3 tầng:
1. **Luật một chiều:** 3 hàng trục chính trên chạy sang Đông, 3 hàng dưới sang Tây; mỗi cột có 1 làn vào, 1 làn ra; khu nhận hàng có dãy đi lên / đi xuống xen kẽ.
2. **Windowed Cooperative A\***: tìm đường trên không gian (ô, hướng, thời điểm). Chạy 1 ô mất 0.8 s, quay 90° mất 2 bước, có thể đứng chờ. Robot tránh các ô robot khác đã giữ trong 15 bước tới (~12 s).
3. **Thực thi an toàn:** robot chỉ vào ô đã khoá được (khoá trước tối đa 3 ô). Nếu đồ thị "ai chờ ai" có vòng hoặc một robot chờ quá 8 s thì một robot lập lại kế hoạch (gỡ kẹt).

**Giao việc thế nào?**
Chỉ gọi robot tới dãy đang có kiện. Dãy có đơn chờ lâu nhất được ưu tiên, và chọn robot rảnh gần nhất. Số robot mỗi dãy không vượt quá số kiện và số chỗ đứng.

**Năng suất bao nhiêu, vì sao chưa đạt 1 800 kiện/giờ?**
Hiện được 760–800 kiện/giờ (từ 200 ở bản đầu). Điểm nghẽn là khu nhận hàng (15 máng, mỗi máng 1 kiện chờ) và thời gian quay + lật khay. Hướng cải thiện: thêm máng / băng, đổ kiện ở cả 2 phía (khay lật 2 chiều), tối ưu giao việc.

### 4.8 Quy trình CAD → MuJoCo

**Hình CAD vào MuJoCo thế nào?**
1. Vẽ trong FreeCAD, chia vật vào 8 hộp đúng tên body MuJoCo: `agv`, `wheel_l`, `wheel_r`, `tray`, `cyl_barrel`, `cyl_rod`, `cyl_barrel2`, `cyl_rod2`.
2. Macro `export_links.FCMacro` xuất mesh STL theo từng hộp và màu.
3. `cad_to_mjcf.py` gắn mesh vào đúng body trong `robot.xml` (tự đổi toạ độ về gốc của từng body), ra `robot_cad.xml`.

**Vì sao không dùng thẳng mesh để tính va chạm?**
Mesh có hàng trăm nghìn mặt, tính va chạm sẽ rất chậm và kém ổn định. Mesh chỉ dùng để hiển thị (group 2). Va chạm và khối lượng dùng khối hộp / trụ đơn giản (group 3), nên vẫn chạy được 40 robot. Trong viewer bật / tắt group để chỉ cho hội đồng thấy hai lớp này.

**Sửa thiết kế thì mô phỏng có cập nhật không?**
- Sửa kích thước ở `config/robot.yaml`: chạy `gen_robot.py` (vật lý) và `cad_robot.py` (CAD), vì cả hai cùng đọc file này.
- Chỉ sửa hình dáng / dây: xuất mesh lại rồi chạy `cad_to_mjcf.py`.

### 4.9 Hạn chế, hướng phát triển

- Năng suất mới ~43% mục tiêu 1 800 kiện/giờ.
- Điều phối chưa đưa vào cầu nối ROS 2 (ROS 2 hiện mới gửi lệnh tới từng robot).
- Mô phỏng chưa mô hình hoá nhiễu camera QR, trượt bánh, pin cạn và đi sạc theo mức pin.
- Chưa có phần cứng thật: cần chốt mã linh kiện, điền chân ESP32-P4 (`docs/dien/so_do_noi_day.md` mục 4), viết firmware.
- Khay lật 1 phía tốn thời gian quay; có thể làm khay 2 chiều.

## 5. Demo khi bảo vệ (terminal VS Code)

```bash
python3 tools/view_robot.py --view --cad     # robot CAD, khay tự lật: giải thích cơ cấu, bật group 3 xem khối va chạm
python3 tools/test_agv.py --view --cad       # 1 robot chở kiện, lật khay đổ vào bao H005
python3 tools/demo_pickup.py --view          # khu nhận hàng: băng, máng, cửa treo
python3 tools/run_fleet.py --view            # cả đội 40 robot làm việc theo đơn hàng
```

Trong FreeCAD, mở `models/robot/cad/agv.FCStd` rồi ẩn / hiện từng nhóm (phím Space) theo thứ tự: Khung → Dẫn động → Cơ cấu khay lật → Pin → Mạch điện → Dây điện → Vỏ.
