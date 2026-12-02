# sorting_bridge (gói ROS 2)

Node `sim_bridge` chạy mô phỏng MuJoCo của kho (dùng lõi chung ở `sorting-robot-sim/sim/`) và đẩy lên ROS 2 để xem trên RViz.

## Build và chạy

```bash
cd sorting-robot-sim/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch sorting_bridge view.launch.py                 # mô phỏng + RViz
ros2 launch sorting_bridge view.launch.py viewer:=true    # thêm cửa sổ MuJoCo
```

Dùng `--symlink-install` để launch tự tìm thư mục gốc dự án; nếu không thì truyền `root:=/đường/dẫn/sorting-robot-sim`.

## Topic

| Topic | Kiểu | Nội dung |
|---|---|---|
| `/map` | nav_msgs/OccupancyGrid | lưới ô 0.8 m: 0 = robot đi được, 100 = không (latched) |
| `/warehouse/markers` | visualization_msgs/MarkerArray | mô hình kho tĩnh: ô sàn, lỗ thả, bao, băng tải, máng, dock, nhãn (latched) |
| `/robots/markers` | visualization_msgs/MarkerArray | thân AGV (thân, bánh, cản va, hướng) trong khung `<robot>/base_link` (latched) |
| `/sim/markers` | visualization_msgs/MarkerArray | kiện hàng, cửa máng, khay từng robot theo đúng góc lật, 10 Hz |
| `/tf` | tf2 | `map -> R01/base_link ... R40/base_link`, 50 Hz, lấy từ thân robot trong MuJoCo |
| `/<robot>/goal_cell` | geometry_msgs/Point (nhận) | x = i, y = j: robot tìm đường ngắn nhất trên lưới rồi chạy tới |

Khung `map` trùng toạ độ world MuJoCo: gốc ở tâm sàn, z = 0 là nền nhà, mặt sàn ở z = 1.5 m.

## Thử nhanh

```bash
ros2 topic pub --once /R01/goal_cell geometry_msgs/msg/Point '{x: 21, y: 25}'   # R01 từ dock tới ô nhận hàng N01
ros2 topic pub --once /R01/goal_cell geometry_msgs/msg/Point '{x: 44, y: 2}'    # rồi tới ô thả cạnh lỗ H109
```

Trạm nhận hàng tự mở cửa máng khi có robot khay trống đứng ở ô nhận hàng, nên R01 sẽ nhận được kiện.
Rời ô nhận hàng robot tự lùi ra khỏi gầm máng; tìm đường không đi xuyên qua các ô nhận hàng khác.
Toạ độ ô xem trên `media/images/map_2d.png` hoặc `maps/grid_map.txt`.

## Chưa có

- Lệnh lật khay qua ROS 2 (hiện chỉ có goal_cell).
- Điều phối đội: giao đơn, giữ chỗ ô chống va chạm (hiện `goal_cell` chỉ tìm đường, không tránh robot khác).
