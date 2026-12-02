# robot — AGV phân loại khay lật 1 phía (xi lanh khí nén)

Thông số này dùng cho mô phỏng; bản vẽ chi tiết làm trên phần mềm CAD sau.

`robot.xml` SINH TỰ ĐỘNG bởi `tools/gen_robot.py` từ `config/robot.yaml`. Đừng sửa tay.

## Cấu tạo

| Bộ phận | Thông số | Trong MJCF |
|---|---|---|
| Thân | 0.50 × 0.44 m, gầm 3.5 cm, cao 0.21 m, 24 kg | body `agv` + freejoint |
| Dẫn động | vi sai, 2 bánh Ø150 ở giữa, khoảng cách bánh 0.36 m, tối đa 25 rad/s (1.9 m/s), 20 N·m | hinge `wheel_l`, `wheel_r` + actuator vận tốc |
| Bi đỡ | 2 bi cầu Ø40 trước / sau, không ma sát | geom `caster_f`, `caster_b` (condim 1) |
| Khay | 0.52 × 0.52 m, mặt khay cao 0.31 m; gờ chắn trước / sau / trái, mép phải để trống | body `tray`, hinge `tilt` trục x ở **mép phải**, 0–40° (chặn cơ khí) |
| Xi lanh khí nén | 1 cây tác động đơn Ø25, 6 bar → 295 N, hành trình 108 mm; cấp khí thì đẩy mép trái khay lên, xả khí thì khay tự hạ (van tiết lưu hãm tốc độ) | body `cyl_barrel` (hinge) → `cyl_rod` (slide) + `equality connect` vào khay; actuator `cylinder` (ctrl = áp, Pa) |
| Cảm biến | encoder 2 bánh, góc khay, vị trí cần, IMU (gyro + gia tốc), ToF phía trước, camera đọc QR dưới gầm | `<sensor>`, site `imu` / `tof`, camera `qr_cam` |
| Tổng | 30 kg | |

Cấp khí 6 bar → khay lật **sang phải 40°** trong ~0.5 s; xả khí → khay tự hạ về ngang trong ~1–1.5 s.
Khay chỉ đổ về bên phải nên khi tới ô thả, robot quay tại chỗ cho lỗ nằm bên phải rồi mới lật.

## Điều khiển

`controller/agv.py` (`AgvController`): `goto(x, y)` quay tại chỗ rồi chạy thẳng, giới hạn gia tốc 0.8 m/s² để kiện
không trượt; `face(yaw)`, `face_right_to(x, y)` (quay cho điểm nằm bên phải), `tilt()` (cấp khí), `level()` (xả khí), `wait(s)`.

## Xem riêng robot

```bash
python3 tools/view_robot.py --view          # cửa sổ: 1 robot trên nền trơn, thân trong suốt, khay tự lật qua lại
python3 tools/view_robot.py --view --solid  # thân đặc
MUJOCO_GL=glfw python3 tools/view_robot.py  # xuất ảnh cấu tạo vào media/images/robot/
```

Ảnh: `cau_tao.png` (chú thích 11 bộ phận), `truoc.png` (khay ngang / khay lật), `gam.png` (gầm xe có chú thích),
`canh.png`, `tren.png`, `toan_canh.png`.

## Thử

```bash
python3 tools/test_agv.py --view            # xem trực tiếp: chạy xuống làn, lật khay đổ kiện vào bao H005
python3 tools/test_agv.py --hole H142       # lỗ khác
```

Kết quả đo: dừng lệch ~1.6 cm so với tâm ô, kiện rơi đúng bao ở cả 2 phía làn (H005 Tây, H006 Đông, H142 Đông cột phía Bắc).
Ảnh: `media/images/agv_0_robot.png`, `agv_co_cau.png` (mặt trước, thân trong suốt, 3 trạng thái khay).
