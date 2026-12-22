# Vẽ robot AGV ZLTECH (2 xi lanh điện) trên FreeCAD rồi đưa vào MuJoCo

Robot theo `config/robot.yaml` hiện tại:
- 2 động cơ liền bánh **ZLTECH ZLLG65ASM250** Ø170, khoảng cách 2 bánh 511 mm.
- **2 xi lanh điện 24 V** ở đầu / đuôi (x = ±170), 500 N, hành trình 108 mm.
- Khung ống hộp 20×20, pin 21700 7S4P.
- Mạch ESP32-P4-NANO + ZLAC8015D, dây điện theo `docs/dien/so_do_noi_day.md`.

Đã chạy thử với **FreeCAD 26.3.0** và **MuJoCo 4.2**.

| Bản tự vẽ theo hướng dẫn (FreeCAD) | Bên trong (ẩn khay, nắp, vỏ) | Trong MuJoCo, khay lật 40° |
|---|---|---|
| ![](huong_dan_ve_robot_zltech/hinh/1_toan_canh.png) | ![](huong_dan_ve_robot_zltech/hinh/3_ben_trong.png) | ![](huong_dan_ve_robot_zltech/hinh/mujoco_lat.png) |

## Có sẵn để đối chiếu

| File | Là gì |
|---|---|
| `tools/freecad/build_zltech_mau.FCMacro` | Macro dựng **đúng các bảng dưới đây**: 120 khối cơ khí, 59 khối điện tử, 74 dây. Vẽ tới đâu chạy macro so tới đó. Muốn biết 1 khối vẽ thế nào thì tìm tên của nó trong file. |
| `tools/cad_robot.py` + `tools/cad_dien.py` | Bản **đầy đủ chi tiết** (ống hộp rỗng, lỗ bắt vít, STEP linh kiện thật, đầu nối) → `models/robot/cad/agv.FCStd`. Bản tự vẽ là bản này đơn giản hoá thành khối, giữ nguyên kích thước, vị trí, màu. |
| `docs/huong_dan_ve_robot_zltech_day.md` | Toạ độ từng điểm góc của cả 74 sợi dây (phụ lục Bước 9). |
| `docs/huong_dan_ve_robot_zltech/hinh/` | Ảnh kết quả từng góc. |

---

## Quy ước

- Đơn vị **mm**. Gốc toạ độ ở **tâm robot, trên mặt sàn**. **X** hướng tới trước, **Y** sang trái, **Z** lên trên.
- Mỗi loại khối có Position khác nhau:

| Loại | Kích thước (tab Data) | Position là |
|---|---|---|
| Box (Cube) | `Length` (X) × `Width` (Y) × `Height` (Z) | **góc nhỏ nhất** (x, y, z nhỏ nhất) |
| Cylinder | `Radius` R, `Height` H | **tâm mặt đáy**; trục mặc định theo +Z |
| Sphere | `Radius` | **tâm** |
| Prism 6 cạnh (đai ốc) | `Polygon` = 6, `Circumradius` = đối cạnh ÷ 1.732, `Height` | tâm mặt đáy |

- Cột **Xoay** trong bảng: vào `Placement → Rotation`, điền Axis và Angle:

| Xoay | Axis | Angle | Trục khối quay về |
|---|---|---|---|
| +X | (0, 1, 0) | 90 | +X |
| −X | (0, 1, 0) | −90 | −X |
| +Y | (1, 0, 0) | −90 | +Y |
| −Y | (1, 0, 0) | 90 | −Y |
| −Z | (1, 0, 0) | 180 | −Z |
| Axis (1,0,0) Angle 9.972 | (1, 0, 0) | 9.972 | nghiêng theo xi lanh |

## Bước 0: Chuẩn bị

1. File → New. Lưu vào `models/robot/cad/agv_tu_ve.FCStd` (đừng ghi đè `agv.FCStd`: đó là bản đầy đủ).
2. View → Workbench → **Part**.
3. Bật View → Panels → **Combo view** và **Report view**.

## Bước 1: Tạo 8 hộp chứa (8 link của MuJoCo)

1. Bấm **Create part** (khối lập phương vàng) 8 lần.
2. Bấm F2, đổi tên **đúng** như dưới đây. Macro xuất mesh dựa vào tên này.

| Hộp | Chứa gì | Chuyển động trong MuJoCo |
|---|---|---|
| `agv` | Khung, tấm đáy, gá, trục bánh, gối bản lề, giá chốt đáy xi lanh, pin, vỏ, mạch, cảm biến, dây | Thân robot |
| `wheel_l`, `wheel_r` | Lốp + thân động cơ liền bánh (phần quay) | Quay quanh trục Y |
| `tray` | Tấm khay, gân, gờ, tai bản lề, giá chốt đầu cần, 2 cảm biến có kiện, dây dưới khay | Lật quanh trục bản lề |
| `cyl_barrel`, `cyl_rod` | Thân / cần xi lanh **trước** (x = +170) | Thân xoay quanh chốt đáy, cần trượt ra |
| `cyl_barrel2`, `cyl_rod2` | Thân / cần xi lanh **sau** (x = −170) | như trên |

3. **Không** sửa Placement của 8 hộp này: luôn để bằng 0.
4. Trước khi vẽ phần nào, **double-click** vào hộp tương ứng để nó in đậm (active). Vật vẽ ra sau đó sẽ tự nằm trong hộp này.
5. Trong mỗi hộp, bấm **Create group** (thư mục) để tạo nhóm theo cột "Nhóm" của bảng, rồi kéo vật vào. Lúc thuyết trình chỉ cần ẩn/hiện từng nhóm.

## Thao tác mẫu (lặp lại cho mọi dòng trong bảng)

1. Part → Primitives → **Cube / Cylinder / Sphere / Prism**.
2. Chọn vật vừa tạo → tab **Data**, điền kích thước.
3. `Placement` → `Position` (x, y, z). Có cột Xoay thì điền thêm `Axis` / `Angle`.
4. F2 đổi tên theo cột "Tên".
5. Chuột phải → **Appearance…** → chọn màu. "Trong suốt 60" nghĩa là ô Transparency = 60.

**Khoét lỗ (Cut):** chọn khối gốc, giữ Ctrl chọn khối cắt → Part → Boolean → **Cut**. Có nhiều khối cắt thì Cut lần lượt, lấy kết quả lần trước làm khối gốc.

---

## Bước 2: `agv`, khung + tấm đáy

Khung thật là ống hộp thép 20×20 dày 1.5 mm. Bản tự vẽ dùng thanh **đặc** cho nhanh. Muốn rỗng thì chọn 2 mặt đầu thanh → Part → **Thickness** 1.5 mm.

- 2 vành (dưới z 40–60, trên z 190–210).
- 2 giằng ngang trên ở x = ±120, né 2 xi lanh.
- 8 cột: 4 góc + 2 bên mỗi trục bánh.

| Nhóm | Tên | Loại | Kích thước | Position (x, y, z) | Xoay | Màu |
|---|---|---|---|---|---|---|
| Khung | dam_doc_1 | Box | 500×20×20 | −250, −220, 40 |  | thép xám |
| Khung | dam_doc_2 | Box | 500×20×20 | −250, 200, 40 |  | thép xám |
| Khung | dam_doc_3 | Box | 500×20×20 | −250, −220, 190 |  | thép xám |
| Khung | dam_doc_4 | Box | 500×20×20 | −250, 200, 190 |  | thép xám |
| Khung | dam_ngang_1 | Box | 20×400×20 | −250, −200, 40 |  | thép xám |
| Khung | dam_ngang_2 | Box | 20×400×20 | 230, −200, 40 |  | thép xám |
| Khung | dam_ngang_3 | Box | 20×400×20 | −250, −200, 190 |  | thép xám |
| Khung | dam_ngang_4 | Box | 20×400×20 | 230, −200, 190 |  | thép xám |
| Khung | giang_tren_1 | Box | 20×400×20 | 110, −200, 190 |  | thép xám |
| Khung | giang_tren_2 | Box | 20×400×20 | −130, −200, 190 |  | thép xám |
| Khung | cot_1 | Box | 20×20×130 | 230, 200, 60 |  | thép xám |
| Khung | cot_2 | Box | 20×20×130 | 230, −220, 60 |  | thép xám |
| Khung | cot_3 | Box | 20×20×130 | −250, 200, 60 |  | thép xám |
| Khung | cot_4 | Box | 20×20×130 | −250, −220, 60 |  | thép xám |
| Khung | cot_5 | Box | 20×20×130 | 75, 200, 60 |  | thép xám |
| Khung | cot_6 | Box | 20×20×130 | 75, −220, 60 |  | thép xám |
| Khung | cot_7 | Box | 20×20×130 | −95, 200, 60 |  | thép xám |
| Khung | cot_8 | Box | 20×20×130 | −95, −220, 60 |  | thép xám |

| Nhóm | Tên | Loại | Kích thước | Position (x, y, z) | Xoay | Màu |
|---|---|---|---|---|---|---|
| Tấm đáy | tam_day | Box | 500×440×5 | −250, −220, 35 |  | nhôm |

Khoét `tam_day` (Part → Boolean → Cut lần lượt từng khối):

| Khối cắt | Loại | Kích thước | Position | Xoay |
|---|---|---|---|---|
| lo_camera | Cylinder | R25 H15 | 0, 0, 30 |  |
| lo_bi_truoc | Cylinder | R23 H15 | 190, 0, 30 |  |
| lo_bi_sau | Cylinder | R23 H15 | −190, 0, 30 |  |
| lo_hut_san_1 | Box | 26×22×15 | 202, 179, 30 |  |
| lo_hut_san_2 | Box | 26×22×15 | 202, −201, 30 |  |
| lo_hut_san_3 | Box | 26×22×15 | −228, 179, 30 |  |
| lo_hut_san_4 | Box | 26×22×15 | −228, −201, 30 |  |

## Bước 3: Dẫn động (bánh nằm ngoài khung)

Trục M14 của động cơ liền bánh xuyên qua tấm gá thép 8 mm, siết đai ốc phía trong. **Lốp + thân động cơ** thuộc `wheel_l` / `wheel_r`; **trục, ống đệm, đai ốc, tấm gá** thuộc `agv`. Dòng "phải" có Position y âm: vẫn vẽ trục +Y, bắt đầu từ y nhỏ.

| Hộp | Nhóm | Tên | Loại | Kích thước | Position (x, y, z) | Xoay | Màu |
|---|---|---|---|---|---|---|---|
| `wheel_l` | Dẫn động | lop_trai | Cylinder | R85 H41 | 0, 235, 85 | +Y | đen |
| `wheel_l` | Dẫn động | dong_co_trai | Cylinder | R63 H59.2 | 0, 225.9, 85 | +Y | xanh dương đậm |
| `wheel_l` | Dẫn động | go_o_bi_trai | Cylinder | R30 H3 | 0, 222.9, 85 | +Y | xanh dương đậm |
| `agv` | Dẫn động | truc_M14_trai | Cylinder | R7 H40.9 | 0, 182, 85 | +Y | nhôm |
| `agv` | Dẫn động | ong_dem_trai | Cylinder | R11 H22.9 | 0, 200, 85 | +Y | thép xám |
| `agv` | Dẫn động | dai_oc_M14_trai | Prism 6 cạnh | đối cạnh 22, H8 | 0, 184, 85 | +Y | thép xám |
| `agv` | Dẫn động | tam_ga_trai | Box | 150×8×150 | −75, 192, 40 |  | thép xám |
| `agv` | Dẫn động | chan_ga_trai | Box | 150×33×6 | −75, 167, 40 |  | thép xám |
| `wheel_r` | Dẫn động | lop_phai | Cylinder | R85 H41 | 0, −276, 85 | +Y | đen |
| `wheel_r` | Dẫn động | dong_co_phai | Cylinder | R63 H59.2 | 0, −285.1, 85 | +Y | xanh dương đậm |
| `wheel_r` | Dẫn động | go_o_bi_phai | Cylinder | R30 H3 | 0, −225.9, 85 | +Y | xanh dương đậm |
| `agv` | Dẫn động | truc_M14_phai | Cylinder | R7 H40.9 | 0, −222.9, 85 | +Y | nhôm |
| `agv` | Dẫn động | ong_dem_phai | Cylinder | R11 H22.9 | 0, −222.9, 85 | +Y | thép xám |
| `agv` | Dẫn động | dai_oc_M14_phai | Prism 6 cạnh | đối cạnh 22, H8 | 0, −192, 85 | +Y | thép xám |
| `agv` | Dẫn động | tam_ga_phai | Box | 150×8×150 | −75, −200, 40 |  | thép xám |
| `agv` | Dẫn động | chan_ga_phai | Box | 150×33×6 | −75, −200, 40 |  | thép xám |
| `agv` | Dẫn động | de_bi_truoc | Cylinder | R32 H4 | 190, 0, 31 |  | thép xám |
| `agv` | Dẫn động | than_bi_truoc | Cylinder | R25 H17 | 190, 0, 14 |  | thép xám |
| `agv` | Dẫn động | bi_truoc | Sphere | R20 | 190, 0, 20 |  | thép xám |
| `agv` | Dẫn động | de_bi_sau | Cylinder | R32 H4 | −190, 0, 31 |  | thép xám |
| `agv` | Dẫn động | than_bi_sau | Cylinder | R25 H17 | −190, 0, 14 |  | thép xám |
| `agv` | Dẫn động | bi_sau | Sphere | R20 | −190, 0, 20 |  | thép xám |

## Bước 4: Cơ cấu khay lật

**4a. Phần cố định** (`agv`, nhóm "Khay lật (phần cố định)"): 2 gối đỡ bản lề trên nắp, trục bản lề Ø24 ở y = −240, z = 270.

| Nhóm | Tên | Loại | Kích thước | Position (x, y, z) | Xoay | Màu |
|---|---|---|---|---|---|---|
| Khay lật (phần cố định) | goi_bl_than_truoc | Box | 12×42×58 | 204, −261, 212 |  | thép xám |
| Khay lật (phần cố định) | goi_bl_dau_truoc | Cylinder | R21 H12 | 204, −240, 270 | +X | thép xám |
| Khay lật (phần cố định) | goi_bl_chan_truoc | Box | 50×61×6 | 185, −261, 212 |  | thép xám |
| Khay lật (phần cố định) | goi_bl_gan_truoc | Box | 6×20×28 | 207, −220, 212 |  | thép xám |
| Khay lật (phần cố định) | goi_bl_than_sau | Box | 12×42×58 | −216, −261, 212 |  | thép xám |
| Khay lật (phần cố định) | goi_bl_dau_sau | Cylinder | R21 H12 | −216, −240, 270 | +X | thép xám |
| Khay lật (phần cố định) | goi_bl_chan_sau | Box | 50×61×6 | −235, −261, 212 |  | thép xám |
| Khay lật (phần cố định) | goi_bl_gan_sau | Box | 6×20×28 | −213, −220, 212 |  | thép xám |
| Khay lật (phần cố định) | truc_ban_le | Cylinder | R12 H460 | −230, −240, 270 | +X | nhôm |

**4b. Khay** (`tray`): tấm nhôm 4 mm, 8 gân 5×11 bên dưới, gờ 4 mm cao 30 ở trước / sau / trái (mép phải để trống cho kiện trượt ra), 2 tai bản lề, 2 giá chốt đầu cần ở x = ±170.

| Nhóm | Tên | Loại | Kích thước | Position (x, y, z) | Xoay | Màu |
|---|---|---|---|---|---|---|
| Khay | tam_khay | Box | 520×520×4 | −260, −260, 303.5 |  | trắng |
| Khay | gan_1 | Box | 520×5×11 | −260, −260, 292.5 |  | nhôm |
| Khay | gan_2 | Box | 520×5×11 | −260, 255, 292.5 |  | nhôm |
| Khay | gan_3 | Box | 5×520×11 | −260, −260, 292.5 |  | nhôm |
| Khay | gan_4 | Box | 5×520×11 | 255, −260, 292.5 |  | nhôm |
| Khay | gan_5 | Box | 520×5×11 | −260, −152.5, 292.5 |  | nhôm |
| Khay | gan_6 | Box | 520×5×11 | −260, 107.5, 292.5 |  | nhôm |
| Khay | gan_7 | Box | 5×520×11 | −102.5, −260, 292.5 |  | nhôm |
| Khay | gan_8 | Box | 5×520×11 | 97.5, −260, 292.5 |  | nhôm |
| Khay | go_truoc | Box | 4×520×30 | 256, −260, 307.5 |  | đỏ |
| Khay | go_sau | Box | 4×520×30 | −260, −260, 307.5 |  | đỏ |
| Khay | go_trai | Box | 520×4×30 | −260, 256, 307.5 |  | đỏ |
| Khay | tai_bl_than_truoc | Box | 40×40×33.5 | 140, −260, 270 |  | thép xám |
| Khay | tai_bl_tron_truoc | Cylinder | R20 H40 | 140, −240, 270 | +X | thép xám |
| Khay | tai_bl_than_sau | Box | 40×40×33.5 | −180, −260, 270 |  | thép xám |
| Khay | tai_bl_tron_sau | Cylinder | R20 H40 | −180, −240, 270 | +X | thép xám |
| Khay | gia_chot_can_truoc | Box | 40×40×18 | 150, −100, 285.5 |  | thép xám |
| Khay | tai_chot_can_truoc_1 | Box | 8×28×8 | 175, −94, 277.5 |  | thép xám |
| Khay | mat_chot_can_truoc_1 | Cylinder | R14 H8 | 175, −80, 277.5 | +X | thép xám |
| Khay | tai_chot_can_truoc_2 | Box | 8×28×8 | 157, −94, 277.5 |  | thép xám |
| Khay | mat_chot_can_truoc_2 | Cylinder | R14 H8 | 157, −80, 277.5 | +X | thép xám |
| Khay | gia_chot_can_sau | Box | 40×40×18 | −190, −100, 285.5 |  | thép xám |
| Khay | tai_chot_can_sau_1 | Box | 8×28×8 | −165, −94, 277.5 |  | thép xám |
| Khay | mat_chot_can_sau_1 | Cylinder | R14 H8 | −165, −80, 277.5 | +X | thép xám |
| Khay | tai_chot_can_sau_2 | Box | 8×28×8 | −183, −94, 277.5 |  | thép xám |
| Khay | mat_chot_can_sau_2 | Cylinder | R14 H8 | −183, −80, 277.5 | +X | thép xám |

## Bước 5: 2 xi lanh điện (nghiêng 9.972° quanh trục X)

Chốt đáy ở (x, −40, 50), chốt đầu cần ở (x, −80, 277.5), x = ±170. Khoảng cách 2 chốt khi rút hết là 231 mm, hành trình 108 mm.
- Thân xi lanh vào `cyl_barrel` (trước) / `cyl_barrel2` (sau).
- Cần vào `cyl_rod` / `cyl_rod2`.
- Giá chốt đáy vào `agv`.

| Hộp | Nhóm | Tên | Loại | Kích thước | Position (x, y, z) | Xoay | Màu |
|---|---|---|---|---|---|---|---|
| `cyl_barrel` | Xi lanh | ong_xl_truoc | Cylinder | R16 H171 | 170, −45.2, 79.5 | Axis (1,0,0) Angle 9.972 | nhôm |
| `cyl_barrel` | Xi lanh | hop_so_xl_truoc | Box | 68×38×50 | 158, −61.1, 60.5 | Axis (1,0,0) Angle 9.972 | nhôm |
| `cyl_barrel` | Xi lanh | dong_co_xl_truoc | Cylinder | R18 H90 | 208, −47.8, 94.3 | Axis (1,0,0) Angle 9.972 | đen |
| `cyl_barrel` | Xi lanh | mat_duoi_xl_truoc | Cylinder | R10 H15 | 162.5, −40, 50 | +X | nhôm |
| `cyl_rod` | Xi lanh | can_xl_truoc | Cylinder | R8 H128 | 170, −57.8, 151.4 | Axis (1,0,0) Angle 9.972 | trắng bạc |
| `cyl_rod` | Xi lanh | mat_can_xl_truoc | Cylinder | R8 H8 | 166, −80, 277.5 | +X | trắng bạc |
| `agv` | Xi lanh (giá đáy) | de_chot_day_truoc | Box | 40×50×5 | 150, −65, 40 |  | thép xám |
| `agv` | Xi lanh (giá đáy) | tai_chot_day_truoc_1 | Box | 8×20×10 | 178, −50, 40 |  | thép xám |
| `agv` | Xi lanh (giá đáy) | mat_chot_day_truoc_1 | Cylinder | R10 H8 | 178, −40, 50 | +X | thép xám |
| `agv` | Xi lanh (giá đáy) | tai_chot_day_truoc_2 | Box | 8×20×10 | 154, −50, 40 |  | thép xám |
| `agv` | Xi lanh (giá đáy) | mat_chot_day_truoc_2 | Cylinder | R10 H8 | 154, −40, 50 | +X | thép xám |
| `cyl_barrel2` | Xi lanh | ong_xl_sau | Cylinder | R16 H171 | −170, −45.2, 79.5 | Axis (1,0,0) Angle 9.972 | nhôm |
| `cyl_barrel2` | Xi lanh | hop_so_xl_sau | Box | 68×38×50 | −226, −61.1, 60.5 | Axis (1,0,0) Angle 9.972 | nhôm |
| `cyl_barrel2` | Xi lanh | dong_co_xl_sau | Cylinder | R18 H90 | −208, −47.8, 94.3 | Axis (1,0,0) Angle 9.972 | đen |
| `cyl_barrel2` | Xi lanh | mat_duoi_xl_sau | Cylinder | R10 H15 | −177.5, −40, 50 | +X | nhôm |
| `cyl_rod2` | Xi lanh | can_xl_sau | Cylinder | R8 H128 | −170, −57.8, 151.4 | Axis (1,0,0) Angle 9.972 | trắng bạc |
| `cyl_rod2` | Xi lanh | mat_can_xl_sau | Cylinder | R8 H8 | −174, −80, 277.5 | +X | trắng bạc |
| `agv` | Xi lanh (giá đáy) | de_chot_day_sau | Box | 40×50×5 | −190, −65, 40 |  | thép xám |
| `agv` | Xi lanh (giá đáy) | tai_chot_day_sau_1 | Box | 8×20×10 | −162, −50, 40 |  | thép xám |
| `agv` | Xi lanh (giá đáy) | mat_chot_day_sau_1 | Cylinder | R10 H8 | −162, −40, 50 | +X | thép xám |
| `agv` | Xi lanh (giá đáy) | tai_chot_day_sau_2 | Box | 8×20×10 | −186, −50, 40 |  | thép xám |
| `agv` | Xi lanh (giá đáy) | mat_chot_day_sau_2 | Cylinder | R10 H8 | −186, −40, 50 | +X | thép xám |

**Kiểm tra:** mắt đầu cần (`mat_can_xl_*`) phải nằm đúng giữa 2 tai `tai_chot_can_*` của khay. Nếu lệch thì xem lại ô Angle 9.972.

## Bước 6: Hộp pin 21700 7S4P

28 cell nằm ngang (trục cell theo Y), xếp thành 12 cột × 2 hàng + 4 cột ở hàng thứ 3. Mạch BMS nằm ở 8 ô còn trống của hàng thứ 3.

| Nhóm | Tên | Loại | Kích thước | Position (x, y, z) | Xoay | Màu |
|---|---|---|---|---|---|---|
| Pin | hop_pin | Box | 280×234×31.3 | −140, −117, 52 |  | xám đậm, trong suốt 70 |
| Pin | nap_hop_pin | Box | 280×234×2 | −140, −117, 83.3 |  | xám đậm, trong suốt 70 |
| Pin | BMS | Box | 168×66×12 | −40, 43, 54 |  | xanh lá đậm |
| Pin | chan_dem_1 | Box | 20×20×12 | −130, −105, 40 |  | nhôm |
| Pin | chan_dem_2 | Box | 20×20×12 | −130, 85, 40 |  | nhôm |
| Pin | chan_dem_3 | Box | 20×20×12 | −50, −105, 40 |  | nhôm |
| Pin | chan_dem_4 | Box | 20×20×12 | −50, 85, 40 |  | nhôm |
| Pin | chan_dem_5 | Box | 20×20×12 | 30, −105, 40 |  | nhôm |
| Pin | chan_dem_6 | Box | 20×20×12 | 30, 85, 40 |  | nhôm |
| Pin | chan_dem_7 | Box | 20×20×12 | 110, −105, 40 |  | nhôm |
| Pin | chan_dem_8 | Box | 20×20×12 | 110, 85, 40 |  | nhôm |

Khoét `hop_pin` (Part → Boolean → Cut lần lượt từng khối):

| Khối cắt | Loại | Kích thước | Position | Xoay |
|---|---|---|---|---|
| long_hop_pin | Box | 276×230×32 | −138, −115, 54 |  |

Vẽ cell bằng mảng:
1. Vẽ 1 cell:

| Tên | Loại | Kích thước | Position | Xoay | Màu |
|---|---|---|---|---|---|
| cell | Cylinder | R10.65 H70 | −121, −109, 66.65 | +Y | xanh lá |

2. Workbench **Draft** → chọn `cell` → Modification → Array tools → **Array**. Điền X: Number **12**, Interval (22, 0, 0). Y: Number **2**, Interval (0, 74, 0). Z: Number 1. Bỏ tick *Link array*.
3. Vẽ thêm 1 cell `cell_3` ở (−121, 39, 66.65), cũng xoay +Y. Tạo Array X: Number **4**, Interval (22, 0, 0). Y: Number 1.

## Bước 7: Vỏ, nắp, cản va

Nắp trên có 2 rãnh cho xi lanh chui qua. Vỏ 2 bên có lỗ Ø26 cho trục bánh. Vỏ để trong suốt để nhìn thấy bên trong.

| Nhóm | Tên | Loại | Kích thước | Position (x, y, z) | Xoay | Màu |
|---|---|---|---|---|---|---|
| Vỏ | nap_tren | Box | 500×440×2 | −250, −220, 210 |  | xám than |
| Vỏ | vo_truoc | Box | 1.5×440×170 | 250, −220, 40 |  | xám nhạt, trong suốt 60 |
| Vỏ | vo_sau | Box | 1.5×440×170 | −251.5, −220, 40 |  | xám nhạt, trong suốt 60 |
| Vỏ | vo_trai | Box | 500×1.5×170 | −250, 220, 40 |  | xám nhạt, trong suốt 60 |
| Vỏ | vo_phai | Box | 500×1.5×170 | −250, −221.5, 40 |  | xám nhạt, trong suốt 60 |
| Vỏ | can_va_truoc | Box | 24×400×70 | 256.5, −200, 50 |  | đỏ |
| Vỏ | can_va_sau | Box | 24×400×70 | −280.5, −200, 50 |  | đỏ |
| Vỏ | tiep_diem_sac_1 | Box | 18×24×10 | 251.5, 68, 38 |  | đồng |
| Vỏ | tiep_diem_sac_2 | Box | 18×24×10 | 251.5, −92, 38 |  | đồng |
| Vỏ | dung_khan_de | Cylinder | R22 H10 | −251.5, −140, 165 | −X | vàng |
| Vỏ | dung_khan_nam | Cylinder | R16 H20 | −261.5, −140, 165 | −X | vàng |

Khoét `nap_tren` (Part → Boolean → Cut lần lượt từng khối):

| Khối cắt | Loại | Kích thước | Position | Xoay |
|---|---|---|---|---|
| ranh_xl_truoc | Box | 56×80×4 | 142, −110, 209 |  |
| ranh_xl_sau | Box | 56×80×4 | −198, −110, 209 |  |

Khoét `vo_trai` (Part → Boolean → Cut lần lượt từng khối):

| Khối cắt | Loại | Kích thước | Position | Xoay |
|---|---|---|---|---|
| lo_truc_trai | Cylinder | R13 H10 | 0, 215, 85 | +Y |

Khoét `vo_phai` (Part → Boolean → Cut lần lượt từng khối):

| Khối cắt | Loại | Kích thước | Position | Xoay |
|---|---|---|---|---|
| lo_truc_phai | Cylinder | R13 H10 | 0, −225, 85 | +Y |

## Bước 8: Mạch điện, cảm biến, nút

Mỗi module vẽ bằng **1 Box đúng hộp bao** của nó: đúng kích thước ngoài và đúng chỗ, đủ để dây cắm đúng vào. Module có file STEP sẵn trong `cad/parts/` thì có thể thay khối hộp bằng hình thật:
1. File → Import → chọn file STEP.
2. Kéo vật vừa import vào đúng hộp/nhóm.
3. Sửa Placement cho khớp hộp bao (xem `Shape → BoundBox` trong tab Data), rồi xoá Box thay thế.

Bố trí như sau:
- **Tấm mica 3 mm** đặt trên nắp hộp pin (z 95.3). Bên trái là **nửa nguồn**: cầu chì, thanh cái, contactor, rơ-le sạc, hạ áp. Bên phải là **nửa tín hiệu**: ESP32-P4, IMU, CAN, TCA9535, opto, MOSFET.
- **Máng dây 25×25** chạy quanh 2 mép tấm mica và 1 máng ngang ở giữa.
- **ZLAC8015D** dựng đứng trên ke góc ở dải trái (y 120–150).
- **2 BTS7960** nằm trên tấm đáy, dải phải.

| Hộp | Nhóm | Tên | Linh kiện | Box L×W×H | Position (x, y, z) | Màu | STEP có sẵn |
|---|---|---|---|---|---|---|---|
| `agv` | Mạch điện | Tam_mach | Tấm mạch mica 3 mm | 276×230×3 | −138, −115, 95.3 | trắng |  |
| `agv` | Máng dây | May_mang_bac | Máng đi dây 25x25 mép bắc | 276×25×25 | −138, 90, 98.3 | xanh dương |  |
| `agv` | Máng dây | May_mang_nam | Máng đi dây 25x25 mép nam | 276×25×25 | −138, −115, 98.3 | xanh dương |  |
| `agv` | Máng dây | May_mang_giua | Máng đi dây 25x25 giữa (nguồn / tín hiệu) | 25×180×25 | −45.5, −90, 98.3 | xanh dương |  |
| `agv` | Mạch điện | M01_ESP32_P4_NANO | M01 ESP32-P4-NANO (STEP Waveshare) | 50×52.9×18.2 | 70, −26.7, 104.1 | xanh lá | `cad/parts/M01_esp32_p4_nano.step` |
| `agv` | Mạch điện | P4_giac_Dupont | Vỏ giắc Dupont 2 hàng cắm trên header P4 | 49.6×33×14 | 70.2, −12.9, 110.5 | đen |  |
| `agv` | Cảm biến | M12_BNO085 | M12 IMU BNO085 tại (0, 0, 103) (STEP Adafruit) | 25.4×22.8×4.5 | −12.7, −11.4, 103.3 | xanh lá | `cad/parts/M12_bno085.step` |
| `agv` | Mạch điện | IMU_giac_QT | Giắc JST-SH (STEMMA QT) của IMU | 5×6×4 | 8.5, −3, 104.9 | đen |  |
| `agv` | Mạch điện | Mach_phu_0 | Mạch phụ (đục lỗ 76x42): chia áp, kéo lên I²C, 74AHCT125, còi, gom đầu nối | 76×42×1.6 | −18, 46, 103.3 | xanh lá |  |
| `agv` | Mạch điện | M18_TCA9535_0 | M18 mở rộng I/O TCA9535 | 32×22×1.6 | 62, 66, 103.3 | xanh dương |  |
| `agv` | Mạch điện | M08_CAN_0 | M08 CAN SN65HVD230 | 26×18×1.6 | 98, 70, 103.3 | xanh dương |  |
| `agv` | Mạch điện | M32_LDO_0 | M32 hạ áp 5→3.3 V 1 A | 22×17×1.6 | 62, 45, 103.3 | xanh dương |  |
| `agv` | Mạch điện | M19_Opto_1_0 | M19 opto PC817 4 kênh #1 | 46×30×1.6 | −18, −88, 103.3 | xanh lá |  |
| `agv` | Mạch điện | M19_Opto_2_0 | M19 opto PC817 4 kênh #2 | 46×30×1.6 | 32, −88, 103.3 | xanh lá |  |
| `agv` | Mạch điện | M20_MOSFET_0 | M20 MOSFET AOD4184 (vòng LED camera) | 36×22×1.6 | 82, −88, 103.3 | xanh dương |  |
| `agv` | Mạch điện | Bo_cau_chi_tong_0 | Bo cầu chì tổng: XT60 + cầu chì 25 A | 44×32×1.6 | −136, 56, 103.3 | xám |  |
| `agv` | Mạch điện | Thanh_cai_24V_de | Đế thanh cái +24 V | 44×10×6 | −90, 78, 98.3 | đỏ |  |
| `agv` | Mạch điện | Thanh_cai_GND_de | Đế thanh cái GND | 44×10×6 | −90, 62, 98.3 | đen |  |
| `agv` | Mạch điện | M34_Contactor | M34 contactor 24 V 40 A + tiếp điểm phụ NO | 53×56×50 | −140, −5, 98.3 | xanh dương |  |
| `agv` | Mạch điện | FBA_0 | Bo cầu chì A sau contactor: 20 A ZLAC, 10 A + 10 A xi lanh | 40×44×1.6 | −87, 7, 103.3 | xám |  |
| `agv` | Mạch điện | FBB_0 | Bo cầu chì B trước contactor: 3 A hạ áp, 2 A LED, 1 A dừng khẩn / opto | 40×44×1.6 | −87, −40, 103.3 | xám |  |
| `agv` | Mạch điện | CRB_0 | M37 rơ-le sạc 24 V (Finder 40.11) | 40×44×1.6 | −136, −50, 103.3 | xám |  |
| `agv` | Mạch điện | BCK_0 | M31 hạ áp 24→5 V 5 A | 62×36×1.6 | −136, −88, 103.3 | xanh dương |  |
| `agv` | Mạch điện | M07_ZLAC8015D | M07 driver ZLAC8015D 168x89x29.7 (bản vẽ hãng) | 168×29.7×89 | −84, 120, 52 | xanh dương |  |
| `agv` | Mạch điện | ZLAC_cau_dau | ZLAC: cầu đấu U/V/W phải / DC/GND / U/V/W trái (vị trí ước lượng) | 154×8×27.5 | −77, 149.7, 80 | xanh lá |  |
| `agv` | Mạch điện | ZLAC_giac | ZLAC: giắc hall/encoder J6, J5, CAN J4, J3, J2 (vị trí ước lượng) | 138×18×10 | −69, 126, 141 | trắng |  |
| `agv` | Mạch điện | Ga_ZLAC | Ke góc nhôm 30x30x3 bắt ZLAC (x2) | 228×34×100 | −114, 118, 40 | xanh dương |  |
| `agv` | Mạch điện | BTS_F_0 | M23 BTS7960 xi lanh trước | 50×50×1.6 | 80, −180, 46 | xám |  |
| `agv` | Mạch điện | BTS_R_0 | M23 BTS7960 xi lanh sau | 50×50×1.6 | −130, −180, 46 | xám |  |
| `agv` | Cảm biến | M09_VL53L5CX_truoc | M09 ToF 8x8 VL53L5CX truoc (267, 0, 140), chúc 5° | 3.2×17.8×12.8 | 263.9, −8.9, 133.8 | xanh lá | `cad/parts/M09_vl53l5cx.step` |
| `agv` | Cảm biến | Gia_ToF_truoc | Giá in 3D ToF truoc | 12.3×22×26 | 251.5, −11, 126 | trắng |  |
| `agv` | Cảm biến | M09_VL53L5CX_sau | M09 ToF 8x8 VL53L5CX sau (-267, 0, 140), chúc 5° | 3.5×17.8×12.8 | −267.4, −8.9, 133.8 | xanh lá | `cad/parts/M09_vl53l5cx.step` |
| `agv` | Cảm biến | Gia_ToF_sau | Giá in 3D ToF sau | 12.3×22×26 | −263.8, −11, 126 | trắng |  |
| `agv` | Cảm biến | M10_VL6180X_truoc_trai | M10 hụt sàn VL6180X truoc trai (215, 190, 26) | 12.6×17.8×2.2 | 208.7, 181.1, 26 | xanh lá | `cad/parts/M10_vl6180x.step` |
| `agv` | Cảm biến | Gia_hut_san_truoc_trai | Giá in 3D cảm biến hụt sàn | 16×21×6.8 | 207, 179.5, 28.2 | trắng |  |
| `agv` | Cảm biến | M10_VL6180X_truoc_phai | M10 hụt sàn VL6180X truoc phai (215, -190, 26) | 12.6×17.8×2.2 | 208.7, −198.9, 26 | xanh lá | `cad/parts/M10_vl6180x.step` |
| `agv` | Cảm biến | Gia_hut_san_truoc_phai | Giá in 3D cảm biến hụt sàn001 | 16×21×6.8 | 207, −200.5, 28.2 | trắng |  |
| `agv` | Cảm biến | M10_VL6180X_sau_trai | M10 hụt sàn VL6180X sau trai (-215, 190, 26) | 12.6×17.8×2.2 | −221.3, 181.1, 26 | xanh lá | `cad/parts/M10_vl6180x.step` |
| `agv` | Cảm biến | Gia_hut_san_sau_trai | Giá in 3D cảm biến hụt sàn002 | 16×21×6.8 | −223, 179.5, 28.2 | trắng |  |
| `agv` | Cảm biến | M10_VL6180X_sau_phai | M10 hụt sàn VL6180X sau phai (-215, -190, 26) | 12.6×17.8×2.2 | −221.3, −198.9, 26 | xanh lá | `cad/parts/M10_vl6180x.step` |
| `agv` | Cảm biến | Gia_hut_san_sau_phai | Giá in 3D cảm biến hụt sàn003 | 16×21×6.8 | −223, −200.5, 28.2 | trắng |  |
| `tray` | Cảm biến | M11_VL53L0X_truoc | M11 có kiện VL53L0X truoc, x = 130, cao 15 mm trên mặt khay | 12.6×2.2×17.8 | 123.7, 252.3, 313.6 | xanh lá | `cad/parts/M11_vl53l0x.step` |
| `tray` | Cảm biến | Gia_co_kien_truoc | Giá in 3D cảm biến có kiện | 16×1.5×23 | 122, 254.5, 310.5 | trắng |  |
| `tray` | Cảm biến | M11_VL53L0X_sau | M11 có kiện VL53L0X sau, x = -130, cao 15 mm trên mặt khay | 12.7×2.2×17.8 | −136.3, 252.3, 313.6 | xanh lá | `cad/parts/M11_vl53l0x.step` |
| `tray` | Cảm biến | Gia_co_kien_sau | Giá in 3D cảm biến có kiện001 | 16×1.5×23 | −138, 254.5, 310.5 | trắng |  |
| `agv` | Cảm biến | M02_Camera_OV9281 | M02 camera OV9281 + M03 ống kính M12 (bo cỡ camera Pi 25x24) | 25×24×17 | −12.5, −12, 18 | đen |  |
| `agv` | Cảm biến | M04_LED_vong | M04 LED vòng 850 nm Ø70 + 3 trụ M3 | 70×70×13 | −35, −35, 22 | đỏ |  |
| `agv` | Nút, công tắc | M15_Cong_tac_khay | M15 công tắc khay hạ hết trên cột (0, 180) | 20×14×80 | −10, 174, 212 | đen |  |
| `tray` | Nút, công tắc | Mieng_chan_khay | Miếng chặn dưới khay đè công tắc khay hạ | 20×20×11 | −10, 170, 292.5 | xanh dương |  |
| `agv` | Nút, công tắc | M15_Cong_tac_can_va_truoc | M15 công tắc cản va truoc | 14×20×10 | 242, 30, 80 | đen |  |
| `agv` | Nút, công tắc | Chot_can_va_truoc | 2 chốt dẫn + lò xo cản va truoc | 15×310×10 | 241.5, −155, 80 | xanh dương |  |
| `agv` | Nút, công tắc | M15_Cong_tac_can_va_sau | M15 công tắc cản va sau | 14×20×10 | −256, 30, 80 | đen |  |
| `agv` | Nút, công tắc | Chot_can_va_sau | 2 chốt dẫn + lò xo cản va sau | 15×310×10 | −256.5, −155, 80 | xanh dương |  |
| `agv` | Nút, công tắc | M16_Dung_khan_than | M16 thân dừng khẩn 2 NC | 40×40×40 | −251.5, −160, 145 | xám |  |
| `agv` | Nút, công tắc | M17_START | M17 nút START có đèn | 46×28×28 | −261.5, 46, 151 | xanh lá |  |
| `agv` | Nút, công tắc | M36_Cong_tac_tong | M36 công tắc tổng 32 A DC | 73×50×50 | −274.5, 115, 135 | đỏ |  |
| `agv` | Cảm biến | M27_WS2812_trai | M27 dải LED WS2812 trai | 380×2×12 | −190, 221.5, 178 | trắng |  |
| `agv` | Cảm biến | M27_WS2812_phai | M27 dải LED WS2812 phai | 380×2×12 | −190, −223.5, 178 | trắng |  |
| `agv` | Máng dây | Cong_sac_pin | XT30 cổng sạc trên vách sau hộp pin | 8×12×14 | −148, 24, 62 | vàng |  |

## Bước 9: Dây điện

Cách vẽ 1 sợi:
1. Workbench **Draft** → **Wire** (polyline). Nhập lần lượt từng điểm góc (X, Y, Z) → Enter. Hết điểm thì bấm **Finish**. Nhớ để chế độ toạ độ **Global**.
2. Chọn wire → Data → `Fillet Radius` = giá trị **Fillet** của sợi đó (bo góc như dây thật).
3. Part → Primitives → **Circle**:
   - `Radius` = Ø ÷ 2
   - `Placement → Position` = **điểm đầu** của sợi
   - Xoay theo mục "xoay hình tròn" (tra bảng Xoay ở trên), để mặt tròn vuông góc với đoạn đầu
4. Part → **Sweep**:
   - Đưa Circle sang danh sách bên phải.
   - Bấm *Sweep Path* → click vào wire → *Done*.
   - Tick **Create solid** và **Frenet** → OK.
5. Tô màu theo bảng, kéo vào nhóm "Dây điện" của đúng hộp.

Quy ước dây:
- Đỏ = +24 V, đen = GND, cam = +24 V sau contactor / cầu chì.
- Tím / hồng / xanh lá / xanh dương / trắng = cáp tín hiệu.
- Vàng = CAN xoắn đôi.
- Dây nguồn 2.5 mm² vẽ Ø4.2; dây tín hiệu 0.5 mm² vẽ Ø2.2.
- Mọi đoạn đều song song trục X/Y/Z, đi trong máng dây hoặc bó dưới 2 giằng ngang (x = ±120). Chỉ cuộn dây thừa và vòng dây mềm qua bản lề khay là không vuông góc.

**3 sợi mẫu** (toàn bộ 74 sợi ở `docs/huong_dan_ve_robot_zltech_day.md`):

**D01 `Day_pin_duong`** – Dây pin + 2.5 mm² (12 AWG) → giắc XT60 cái. Hộp `agv`, Ø4.2, màu đỏ, Fillet 5.25, xoay hình tròn: −X.  
(−140, 72, 72) → (−148, 72, 72) → (−148, 72, 144.1) → (−98, 72, 144.1) → (−98, 72, 134.1)

**D08 `Day_ZLAC_duong`** – Cầu chì 20 A → ZLAC DC+ 2.5 mm². Hộp `agv`, Ø4.2, màu cam, Fillet 5.25, xoay hình tròn: +X.  
(−46.4, 18, 108.9) → (−31.4, 18, 108.9) → (−31.4, 9.8, 108.9) → (−31.4, 9.8, 113.2) → (−31.4, 94.2, 113.2) → (−8.3, 94.2, 113.2) → (−8.3, 94.2, 163) → (−8.3, 167.7, 163) → (−5, 167.7, 163) → (−5, 167.7, 88) → (−5, 157.7, 88)

**D74 `Cap_khay_truoc`** – Nhánh dưới khay → VL53L0X truoc (qua lỗ Ø8 sát gờ trái). Hộp `tray`, Ø2.6, màu hồng, Fillet 4, xoay hình tròn: +Y.  
(−60, −215, 290.5) → (−60, 230, 290.5) → (130, 230, 290.5) → (130, 236, 290.5) → (130, 236, 311.5)


Dây đi lên khay chia làm 3 đoạn:
1. `Cap_khay_co_dinh` trong `agv`, đi tới sát trục bản lề.
2. `Cap_khay_mem`, vòng dây mềm, cũng trong `agv`.
3. `Cap_khay_truoc` / `Cap_khay_sau` trong **`tray`**, để lật theo khay.

## Bước 10: Kiểm tra rồi xuất sang MuJoCo

Ý tưởng: FreeCAD chỉ lo **hình dáng**. Vật lý của robot đã có sẵn trong `models/robot/robot.xml`, gồm khối lượng, khớp, xi lanh, cảm biến (sinh từ `config/robot.yaml` bằng `tools/gen_robot.py`). Bước này cắt bản vẽ thành mesh theo 8 hộp rồi "dán" mesh lên đúng body trong `robot.xml`. Kết quả là `models/robot/robot_cad.xml`: nhìn giống CAD, chạy như robot cũ.

```
agv_tu_ve.FCStd ──(macro export_links)──► cad/meshes/*.stl + manifest.json
robot.yaml ──(gen_robot.py)──► robot.xml ──┐
                                           ├──(cad_to_mjcf.py)──► robot_cad.xml ──► view_robot / test_agv --cad
cad/meshes + manifest.json ────────────────┘
```

### 10.1 Kiểm tra bản vẽ trước khi xuất

1. **Lỗi hình học:**
   - Trong cây, chọn tất cả vật (click vật đầu, giữ Shift, click vật cuối).
   - Part → **Check geometry**. Bảng kết quả không được có dòng đỏ.
   - Có lỗi thì xoá khối đó rồi vẽ lại.
2. **Placement 8 hộp = 0:**
   - Click lần lượt `agv`, `wheel_l`, `wheel_r`, `tray`, `cyl_barrel`, `cyl_rod`, `cyl_barrel2`, `cyl_rod2`.
   - Tab Data → `Placement`: Position (0, 0, 0), Angle 0.
   - Nếu đã nhấc khay lên để chụp ảnh tách lớp (Bước 11) thì **đặt lại 0**. Không thì mesh khay sẽ lơ lửng trong MuJoCo.
3. **Tư thế nhà:** khay nằm ngang, cần xi lanh rút hết. MuJoCo coi tư thế lúc xuất là góc 0.
4. **Ẩn = không xuất:** vật nào đang ẩn (Space) sẽ không được xuất. Hộp/nhóm bị ẩn thì cả nội dung bên trong cũng không xuất.
   - Phải **hiện** mọi thứ cần có trong MuJoCo.
   - Phải **ẩn** khối thay thế đã thay bằng STEP, nắp máng dây, khối phụ.
   - Khối gốc và khối cắt của lệnh Cut tự ẩn, không cần làm gì.
5. **Kiểm tra vật nằm đúng hộp** (rất quan trọng):
   - Mở từng hộp trong cây.
   - Lốp + thân động cơ phải nằm trong `wheel_l` / `wheel_r`.
   - Mọi thứ gắn trên khay phải nằm trong `tray`.
   - Thân / cần xi lanh trước phải nằm trong `cyl_barrel` / `cyl_rod`; xi lanh sau trong `cyl_barrel2` / `cyl_rod2`.
   - Vật nằm sai hộp thì khi khay lật nó sẽ đứng yên, hoặc ngược lại.
6. **Lưu file:** Ctrl+S.

### 10.2 Chạy macro xuất mesh

1. Để **tab bản vẽ đang mở** là tab được chọn. Macro xuất tài liệu đang active.
2. Menu **Macro → Macros…**
3. Ô **User macros location**: bấm `…` → chọn thư mục `sorting-robot-sim/tools/freecad` → Select. Danh sách hiện `export_links.FCMacro`, `build_zltech_mau.FCMacro`…
   - Chỉ cần chọn 1 lần, FreeCAD tự nhớ.
4. Chọn **`export_links.FCMacro`** → **Execute**. FreeCAD đứng khoảng 10 s với bản tự vẽ, khoảng 1 phút với bản đầy đủ `agv.FCStd`. Đó là bình thường, đừng bấm gì.
   - Nếu hiện hộp thoại "Chọn thư mục repo sorting-robot-sim" thì chọn thư mục gốc repo (thư mục chứa `config/`, `tools/`, `models/`).
5. Đọc **Report view** (View → Panels → Report view):
   ```
   agv_00.stl: 12 vật, 4820 mặt
   ...
   wheel_r_25.stl: 2 vật, 576 mặt
   Xong -> .../models/robot/cad. Link chưa có trong CAD: không
   ```
   - Mỗi dòng là 1 file STL, gồm các vật **cùng hộp + cùng màu**. Nhờ vậy màu FreeCAD được giữ nguyên trong MuJoCo.
   - Dòng cuối phải là **`Link chưa có trong CAD: không`**. Nếu ra ví dụ `['cyl_rod2']` thì hộp đó đặt sai tên (sai chính tả, thừa dấu cách) hoặc đang trống.
6. Kết quả trong repo:
   - `models/robot/cad/meshes/*.stl`: mesh, đơn vị mm. Mesh cũ bị xoá trước khi ghi.
   - `models/robot/cad/manifest.json`: danh sách file theo hộp, kèm màu (rgba) và số mặt.

Xuất **bản đầy đủ** thay cho bản tự vẽ: mở `models/robot/cad/agv.FCStd` rồi chạy đúng macro này.
- File đó không có 8 hộp, nên macro tự gán theo tên vật (bảng `RULES` đầu macro): `Banh_trai` → `wheel_l`, `Khay` → `tray`…
- Hai xi lanh gộp chung 1 vật được tách theo x: x > 0 vào `cyl_*`, x < 0 vào `cyl_*2`.
- Vật không khớp quy tắc nào thì vào `agv`.

Mesh nặng (MuJoCo mở chậm): sửa 3 số đầu macro rồi chạy lại.
- `LINEAR_DEFLECTION` (đang 1.0 mm): tăng lên thì thô hơn.
- `ANGULAR_DEFLECTION` (0.6 rad).
- `MAX_FACES` (60 000 mặt mỗi file, vượt thì tự giảm lưới).

### 10.3 Chạy trong terminal VS Code

Mở thư mục repo trong VS Code → menu **Terminal → New Terminal**. Terminal tự đứng ở thư mục gốc repo. Lần đầu cài thư viện:
```bash
pip install -r requirements.txt
```

**a. Sinh robot.xml** (vật lý). Chỉ cần chạy khi sửa `config/robot.yaml`, nhưng chạy lại cũng không sao:
```bash
python3 tools/gen_robot.py
```
Phải in ra: `robot.xml: 2 xi lanh điện dài 0.231 m khi rút, hành trình 108 mm, lực 500 N, 70 mm/s; mặt khay cao 0.308 m`.

**b. Gắn mesh vào robot:**
```bash
python3 tools/cad_to_mjcf.py
```
Phải in ra: `robot_cad.xml: N mesh / 8 link`. Bản đầy đủ là 63 mesh; bản tự vẽ khoảng 57.

Script làm 3 việc:
1. Đọc `manifest.json`. Với mỗi hộp, tìm body cùng tên trong `robot.xml` (`agv`, `wheel_l`, `tray`, `cyl_barrel2`…) và gắn mesh vào body đó.
2. Tự đổi toạ độ. Mesh xuất ở hệ toạ độ robot (mm), còn mỗi body MuJoCo có gốc riêng: bánh ở tâm trục, khay ở trục bản lề, xi lanh ở chốt đáy. Script tính ngược vị trí từng body ở tư thế nhà rồi đặt mesh cho khớp. Vì vậy Placement của 8 hộp phải bằng 0.
3. Mesh vào **group 2**, không va chạm, không khối lượng. Khối va chạm cũ vào **group 3**, hình trang trí cũ vào **group 4**, đều ẩn mặc định. **Vật lý giữ nguyên**: robot vẫn 30 kg, va chạm vẫn bằng khối hộp đơn giản nên chạy nhanh.

**c. Xem riêng robot:**
```bash
python3 tools/view_robot.py --view --cad
```
- Cửa sổ MuJoCo mở ra, robot đứng trên nền trơn. 2 xi lanh tự đẩy khay lật 3 s rồi rút về 3 s, lặp lại.
- Chuột: kéo **trái** để xoay, kéo **phải** để dời, **lăn** để phóng to. **Space** dừng / chạy tiếp.
- Panel trái → **Rendering → Group enable → Geom groups**: tắt 2 để ẩn mesh CAD; bật 3 để xem khối va chạm mà mô phỏng thật sự dùng (dễ giải thích khi thuyết trình).

**d. Cho robot chạy trong kho:**
```bash
python3 tools/test_agv.py --view --cad
```
- Robot chở kiện từ trục chính xuống làn, tới ô thả thì quay cho lỗ nằm bên phải.
- 2 xi lanh đẩy khay lật 40° trong khoảng 1.6 s, kiện rơi xuống bao H005, khay hạ về.
- Thêm `--hole H142` để đổ vào lỗ khác. Đóng cửa sổ để thoát.

| MuJoCo: khay ngang | Khay lật 40° (2 xi lanh đẩy 108 mm) | Nhìn từ sau |
|---|---|---|
| ![](huong_dan_ve_robot_zltech/hinh/mujoco_ngang.png) | ![](huong_dan_ve_robot_zltech/hinh/mujoco_lat.png) | ![](huong_dan_ve_robot_zltech/hinh/mujoco_lat_sau.png) |

### 10.4 Lỗi hay gặp

| Thấy gì trong MuJoCo | Nguyên nhân | Sửa |
|---|---|---|
| Cả robot lệch / lơ lửng so với bánh | Placement của 1 hộp khác 0, hoặc vẽ sai gốc toạ độ | Đặt lại Placement hộp = 0, kiểm tra Position các khối |
| Khay lật nhưng 1 vật đứng yên giữa không trung | Vật đó nằm trong `agv` thay vì `tray` | Kéo vật vào hộp `tray`, xuất lại |
| Cần xi lanh không bám vào khay | Sai góc 9.972° hoặc vật xi lanh nằm sai hộp | Xem lại Bước 5 |
| Mesh khay nằm lệch góc khi đứng yên | Lúc xuất khay đang nghiêng | Đưa khay về nằm ngang, xuất lại |
| Thiếu một nhóm vật | Vật / nhóm đang ẩn khi xuất | Hiện lên (Space), xuất lại |
| `cad_to_mjcf.py` báo `bỏ qua ...: robot.xml không có body này` | Tên hộp không khớp tên body | Sửa tên hộp đúng 8 tên ở Bước 1 |
| Lỗi `No such file ... manifest.json` | Chưa chạy macro, hoặc macro ghi vào repo khác | Chạy lại 10.2, chọn đúng thư mục repo |
| MuJoCo mở chậm, giật | Mesh quá nhiều mặt | Tăng `LINEAR_DEFLECTION`, giảm `MAX_FACES` |

### 10.5 Sửa gì thì chạy lại gì

| Bạn sửa | Chạy lại |
|---|---|
| Bản vẽ FreeCAD (hình dáng, màu, dây) | Macro `export_links.FCMacro` → `cad_to_mjcf.py` |
| `config/robot.yaml` (kích thước, khối lượng, xi lanh) | `gen_robot.py` → `cad_to_mjcf.py`, và nhớ sửa bản vẽ cho khớp |
| Chỉ muốn xem | `view_robot.py --view --cad` hoặc `test_agv.py --view --cad` |

Xong thì commit: trong VS Code mở **Source Control** (Ctrl+Shift+G), chọn `models/robot/cad/` và `models/robot/robot_cad.xml` → nhập lời nhắn → Commit → Sync.

## Bước 11: Thuyết trình

- **Chỉ từng phần:** chọn nhóm trong cây → **Space** để ẩn/hiện. Thứ tự gợi ý: Khung → Dẫn động → Khay lật → Xi lanh → Pin → Mạch điện → Dây điện → Vỏ.
- **Phóng vào một phần:** chọn vật → phím **V, S**.
- **Ảnh tách lớp:**
  1. Tạm đặt Placement z của `tray` = 250, của 4 hộp xi lanh = 120.
  2. Chụp: Tools → Save picture.
  3. **Đặt lại 0** trước khi xuất mesh.
- **Chuyển động:** chiếu MuJoCo. Chạy `test_agv.py --view --cad` để xem robot chạy tới lỗ, quay, 2 xi lanh đẩy khay lật 40° trong ~1.6 s, kiện rơi xuống bao, khay hạ về.

| Tách lớp | Nhìn từ trên (ẩn khay, nắp) | Mặt bên phải |
|---|---|---|
| ![](huong_dan_ve_robot_zltech/hinh/5_tach_lop.png) | ![](huong_dan_ve_robot_zltech/hinh/4_tren_ben_trong.png) | ![](huong_dan_ve_robot_zltech/hinh/6_mat_ben_phai.png) |
