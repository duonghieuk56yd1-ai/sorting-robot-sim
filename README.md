# sorting-robot-sim

Mô phỏng trung tâm phân loại bưu kiện bằng đội robot lật khay, chạy trên **MuJoCo** và nói chuyện với **ROS 2 Humble**.

Robot đi theo lưới ô có mã QR. Mỗi robot nhận kiện ở đầu 1 trong 15 băng tải mép Bắc, chạy tới đúng lỗ của địa chỉ đích, lật khay cho kiện rơi xuống bao dưới sàn, rồi quay lại nhận kiện tiếp. Hệ thống không dùng lidar: robot biết vị trí bằng cách đọc QR, còn việc tránh va chạm do máy chủ giữ chỗ từng ô.

## Cấu trúc thư mục

```
sorting-robot-sim/
├── config/            tham số đầu vào (kho, sau này: robot, đội, đơn hàng)
│   └── warehouse.yaml
├── models/            mô hình MuJoCo (MJCF)
│   ├── scene.xml      cảnh chính: include world + robot
│   ├── world/         kho (warehouse.xml SINH TỰ ĐỘNG, đừng sửa tay)
│   ├── robot/         robot.xml (SINH TỰ ĐỘNG từ config/robot.yaml): vi sai + khay lật 1 phía, xi lanh khí nén
│   ├── parcels/       mẫu bưu kiện
│   └── assets/        texture, mesh
├── maps/              bản đồ lưới cho bộ điều phối (SINH TỰ ĐỘNG)
├── tools/             script sinh, xem, kiểm tra
├── sim/               lõi mô phỏng dùng chung: lưới + tìm đường, dựng cảnh, băng tải, robot giả, trạm nhận hàng, đọc mã QR (qr.py)
├── controller/        agv.py: điều khiển 1 AGV (quay tại chỗ, chạy thẳng bám hướng, lật khay)
├── ros2_ws/src/
│   └── sorting_bridge/  gói ROS 2: chạy mô phỏng, phát /map, marker kho, TF robot lên RViz; nhận goal_cell
├── media/             ảnh, video để làm slide
├── docs/              ghi chú thiết kế
└── tests/             kiểm thử tự động
```

## Bắt đầu nhanh

```bash
pip install -r requirements.txt
python3 tools/gen_world.py          # config/warehouse.yaml -> models/world/warehouse.xml + maps/
python3 tools/view_world.py         # mở cửa sổ xem kho
MUJOCO_GL=glfw python3 tools/check_world.py   # thả kiện thử + chụp ảnh vào media/images/
python3 tools/draw_map.py           # bản đồ 2D -> media/images/map_2d.png
python3 tools/draw_map_detail.py    # bản đồ tổng thể + ảnh phóng to (cột lỗ, nhận hàng, khu sạc, 1 ô) -> media/images/map/
python3 tools/gen_robot.py          # config/robot.yaml -> models/robot/robot.xml
python3 tools/view_robot.py --view  # xem riêng 1 robot, thân trong suốt, khay tự lật (không --view: xuất ảnh cấu tạo, bố trí cảm biến)
MUJOCO_GL=glfw python3 tools/exploded_robot.py   # hình tách lớp các cụm lắp ráp -> media/images/robot/tach_lop.png
MUJOCO_GL=glfw python3 tools/check_qr_cam.py     # camera QR dưới gầm đọc mã ở nhiều vị trí / hướng -> media/images/robot/qr_cam.png
python3 tools/test_fleet.py --view  # 40 AGV ở dock + R01 chạy 1 vòng: nhận hàng N01 -> đổ lỗ H109 -> về dock
python3 tools/run_fleet.py --view   # cả đội 40 AGV làm việc liên tục theo đơn hàng (thêm --rate 1000, --layout edges để so sánh)
python3 tools/test_agv.py --view    # 1 AGV chạy xuống làn, lật khay đổ kiện vào bao
```

Muốn tự vẽ lại robot từng bước (để hiểu từng chi tiết): [`docs/huong_dan_ve_robot/HUONG_DAN.md`](docs/huong_dan_ve_robot/HUONG_DAN.md).
Vẽ robot trong FreeCAD rồi đưa vào MuJoCo: [`docs/huong_dan_freecad/HUONG_DAN.md`](docs/huong_dan_freecad/HUONG_DAN.md).
Báo cáo (bản phác thảo lần 1, định dạng PTIT, có đánh dấu thuật toán): [`docs/bao_cao_v2/`](docs/bao_cao_v2/README.md).

## Xem trên RViz (ROS 2 Humble)

```bash
cd ros2_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install && source install/setup.bash
ros2 launch sorting_bridge view.launch.py          # thêm viewer:=true để mở cả cửa sổ MuJoCo
ros2 topic pub --once /R01/goal_cell geometry_msgs/msg/Point '{x: 21, y: 25}'   # gửi R01 từ dock tới ô nhận hàng N01
```

Chi tiết topic: `ros2_ws/src/sorting_bridge/README.md`.

## Điều phối đội (sim/traffic.py, sim/dispatch.py)

| Tầng | Cách làm |
|---|---|
| 1. Luật một chiều | trục chính 3 hàng trên chạy sang Đông, 3 hàng dưới sang Tây; mỗi cột 1 làn vào, 1 làn ra, 2 làn sát lỗ chỉ để dừng đổ hàng; khu nhận hàng: dãy đi lên / đi xuống xen kẽ (8 lên, 7 xuống), hành lang ngang ngay dưới ô nhận hàng; khu sạc 1 lối vào, 1 lối ra |
| 2. Windowed Cooperative A* | A* trên (ô, hướng, thời điểm): chạy 1 ô (0.8 s), quay 90° (2 bước), lùi 1 ô (3 bước), đứng chờ; tránh chỗ robot khác đã giữ trong 15 bước tới |
| 3. Thực thi an toàn | robot chỉ vào ô đã khoá được (khoá trước tối đa 3 ô); không khoá ô lối vào một ô cụt (ô cạnh lỗ, ô nhận hàng, ô sạc) khi robot khác còn trong ô cụt đó; đồ thị ai-chờ-ai có vòng hoặc chờ > 8 s thì 1 robot lập lại kế hoạch né ô đang bị giữ |
| Đơn hàng (sim/orders.py) | mỗi kiện có sẵn lỗ đích; kiện về 15 băng không đều, có băng ngừng 40–120 s; robot nhận kiện là biết ô cần tới |
| Giao việc | chỉ gọi robot tới dãy đang có kiện; số robot mỗi dãy <= số kiện và <= số chỗ (2 với dãy đi lên, 1 với dãy đi xuống); dãy có đơn chờ lâu nhất trước, robot rảnh gần nhất; dãy hết đơn thì thả robot đang chờ; ô cạnh lỗ chỉ giữ trong lúc đổ (6.4 s) |
| Băng tải (sim/conveyor.py, sim/station.py) | cảm biến đầu băng: chỉ đưa kiện lên khi 0.8 m đầu băng trống; băng tích luỹ theo vùng: kiện chỉ chạy khi kiện trước cách >= 0.75 m, kiện đầu chỉ xuống máng khi máng trống; băng chờ 1.5 s sau khi cửa máng đóng |

Hiện trạng (8 phút mô phỏng, 1 800 đơn/giờ): không va chạm (khoảng cách tâm nhỏ nhất 0.74 m), 760–800 kiện/giờ, gần như
mọi chuyến đổ đều vào đúng bao (robot dừng lệch 10 cm về phía lỗ rồi mới lật khay; biết có kiện nhờ 2 cảm biến trên gờ khay).
Chưa theo kịp lượng đơn: đơn chờ trung bình ~2 phút mới được nhận. Bản cũ (chỉ 2 dãy mép là lối ra, giao việc theo chỗ trống,
lỗ ngẫu nhiên) đạt 200 kiện/giờ.

## Kho hiện tại

| Hạng mục | Giá trị |
|---|---|
| Sàn nâng | 49.6 × 20.8 m, cao 1.5 m, lưới 62 × 26 ô, ô 0.8 m, không lan can; chỉ có sàn ở chỗ có chức năng |
| Trục chính | 6 hàng ô màu trắng, chạy Tây ↔ Đông |
| Cột | 14 cột (8 phía Nam, 6 phía Bắc); làn đỏ nhạt rộng 4 ô, dài 9 ô |
| Lỗ thả | 224 lỗ 0.6 × 0.6 m, 2 dãy × 8 lỗ mỗi cột, bao hứng dưới sàn |
| Khe hở | giữa 2 dãy lỗ của 2 cột cạnh nhau không có sàn: lối người bên dưới vào lấy bao |
| Nhận hàng | 15 dãy, mỗi dãy 1 băng tải ngoài mép sàn phía Bắc (mặt băng cao 0.9 m so với sàn) nối với máng dốc chìa vào trên ô nhận hàng; cuối máng có cửa treo lật lên, cảm biến quang và cột đèn báo |
| Khu sạc | riêng ở đầu Đông, sát mép Bắc tới mép Nam, 4 hàng `sạc / lối vào / lối vào / sạc`, trục chính xuyên qua: 40 ô sạc, mỗi ô có dock kiểu TurtleBot |
| Đội robot | 40 AGV thật (models/robot/robot.xml), xuất hiện ở 40 dock sạc R01–R40 |

Màu: trục chính trắng, làn / ô sạc đỏ nhạt, viền lỗ thả và cửa máng đỏ đậm, thép và băng tải xám than.

Trong làn rộng 4 ô: 2 ô sát lỗ để robot dừng lật khay, 2 ô giữa để chạy vào / ra.
Dock nằm ở cạnh ngoài ô sạc, quay mặt vào lối giữa; robot từ lối vào đi ngang vào dock. Ô sạc đánh số K01… từ gần trục chính ra xa.

Khu nhận hàng hoạt động: kiện chạy trên băng → trượt xuống máng → dừng ở cửa treo. Cảm biến quang báo máng đã có kiện
thì băng dãy đó dừng (mỗi máng chỉ 1 kiện chờ). Robot vào ô nhận hàng → cửa lật lên, kiện trượt vào khay → robot lùi ra,
né sang dãy bên rồi chạy đi → cửa đóng → băng chạy tiếp đưa kiện sau xuống máng. Xem demo:

```bash
python3 tools/demo_pickup.py --view              # mở cửa sổ xem trực tiếp
MUJOCO_GL=glfw python3 tools/demo_pickup.py     # chạy ngầm ~15 s -> media/videos/pickup_demo.gif, media/images/pickup_*.png
```

Muốn đổi kích thước kho thì sửa `config/warehouse.yaml` rồi chạy lại `tools/gen_world.py`.

## Tiến độ

- [x] World: kho lưới, lỗ thả, bao hứng, khe hở lấy bao, 15 băng tải nhận hàng, khu sạc có dock, bản đồ lưới
- [x] Demo khu nhận hàng: băng chạy (giả lập trong script), máng dốc, cửa treo, cảm biến dừng băng, robot giả nhận kiện
- [x] Băng tải + trạm nhận hàng trong lõi `sim/` (tools/demo_pickup.py vẫn giữ bản riêng có chu trình hẹn giờ)
- [x] Robot: `models/robot/robot.xml` — vi sai, khung nhôm định hình, khay lật sang phải 40° bằng 2 xi lanh khí nén Ø20 6 bar, 30 kg (theo bản vẽ FreeCAD của nhóm)
- [x] Controller 1 robot: quay tại chỗ, chạy thẳng bám hướng, quay cho lỗ bên phải rồi lật khay; đổ đúng bao H005, H006, H142
- [x] 40 AGV thật trong kho (mô phỏng ~1.8x thời gian thực: bước 4 ms, tắt tính cảm biến tự động); cầu nối ROS 2 dùng robot thật
- [x] 1 vòng giao hàng trọn vẹn: dock -> nhận hàng (lùi ra khỏi gầm máng) -> đổ đúng bao -> về dock
- [x] Cầu nối ROS 2 → RViz: /map, mô hình kho, TF 50 robot, kiện + cửa máng, lệnh goal_cell (tìm đường BFS)
- [x] Điều phối đội: luật một chiều + Windowed Cooperative A* + khoá ô, gỡ kẹt + giao việc, cấp kiện liên tục
- [x] Đơn hàng có địa chỉ đích, giao việc theo đơn, luật khu nhận hàng xen kẽ, băng tải tích luỹ: 200 -> 760–800 kiện/giờ
- [x] Bố trí 18 cảm biến trên robot (config/robot.yaml mục sensors), ảnh cấu tạo, hình tách lớp, báo cáo (docs/)
- [ ] Tăng năng suất lên ~1 800 kiện/giờ, đưa điều phối vào cầu nối ROS 2
