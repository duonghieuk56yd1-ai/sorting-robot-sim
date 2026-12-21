# Hướng dẫn vẽ robot AGV trên FreeCAD rồi đưa sang MuJoCo

Kích thước lấy từ `config/robot.yaml` nên bản CAD trùng khít với mô phỏng. Đã chạy thử trên FreeCAD 26.3.0.

Có sẵn 3 thứ để đối chiếu:

| File | Dùng để |
|---|---|
| `models/robot/cad/agv.FCStd` | Bản vẽ mẫu đã dựng xong: mở bằng FreeCAD, bấm vào từng vật → tab **Data** xem kích thước, `Placement` |
| `tools/freecad/build_agv_mau.FCMacro` | Script dựng lại bản mẫu từ đầu (mỗi khối 1 dòng, cùng số liệu với các bảng dưới) |
| `media/images/cad/` | Ảnh kết quả: toàn cảnh, ẩn khay, tách lớp, hình chiếu, MuJoCo khay ngang / khay lật |

## Quy ước chung

- Đơn vị mm. Gốc toạ độ: tâm robot trên mặt sàn. **X** tiến, **Y** sang trái, **Z** lên.
- Box: Position = **góc nhỏ nhất** (x, y, z nhỏ nhất của khối).
- Cylinder: Position = **tâm mặt đáy**, mặc định trục hướng Z.
- Sphere: Position = **tâm**.
- Xoay Cylinder:
  - trục hướng **+Y**: Axis (1,0,0), Angle −90
  - trục hướng **+X**: Axis (0,1,0), Angle 90
  - trục hướng **−X**: Axis (0,1,0), Angle −90

## Bước 0: Chuẩn bị

1. File → New, lưu vào `models/robot/cad/agv.FCStd`.
2. Bật workbench **Part**: View → Workbench → Part.
3. Edit → Preferences → General → Units: *Standard (mm)*.
4. Bật View → Panels → **Report view** và **Combo view**.

## Bước 1: Tạo 6 "hộp chứa" (link)

1. Bấm **Create part** (khối lập phương vàng) 6 lần.
2. Bấm F2 đổi tên **đúng** thành: `agv`, `wheel_l`, `wheel_r`, `tray`, `cyl_barrel`, `cyl_rod`.
3. **Không** sửa Placement của 6 hộp này (luôn = 0).
4. Trước khi vẽ phần nào, **double-click** vào hộp đó để nó in đậm (active). Vật vẽ ra sẽ tự nằm trong hộp.
5. Trong `agv`, bấm **Create group** để tạo các nhóm:
   - `Khung`, `Dẫn động`, `Nguồn`, `Điều khiển`, `Khí nén`, `Cảm biến`, `Dây điện`
   - Vẽ xong vật nào thì kéo thả vào nhóm của nó.

## Thao tác mẫu (lặp lại cho mọi dòng trong bảng)

1. Part → Primitives → **Cube / Cylinder / Sphere**.
2. Chọn vật → tab **Data**:
   - Box: `Length` (X), `Width` (Y), `Height` (Z)
   - Cylinder: `Radius`, `Height`
3. `Placement`:
   - `Position`: điền x, y, z
   - Có xoay thì điền thêm `Axis`, `Angle`
4. F2 để đặt tên.
5. Chuột phải → **Appearance…** → chọn màu.

## Bước 2: `agv`, khung nhôm 20×20 (nhóm Khung, màu xám)

| Tên | L × W × H | Position (x, y, z) |
|---|---|---|
| dọc dưới phải | 500×20×20 | −250, −220, 35 |
| dọc dưới trái | 500×20×20 | −250, 200, 35 |
| dọc trên phải | 500×20×20 | −250, −220, 190 |
| dọc trên trái | 500×20×20 | −250, 200, 190 |
| ngang dưới sau | 20×400×20 | −250, −200, 35 |
| ngang dưới trước | 20×400×20 | 230, −200, 35 |
| ngang trên sau | 20×400×20 | −250, −200, 190 |
| ngang trên trước | 20×400×20 | 230, −200, 190 |
| đứng ×4 | 20×20×135 | (−250,−220,55) (230,−220,55) (−250,200,55) (230,200,55) |

**Tấm đáy khoét lỗ bánh:**
1. Box `tam_day` 460×400×5 tại (−230, −200, 35).
2. Box `khoet_L` 170×45×20 tại (−85, 155, 30).
3. Box `khoet_R` 170×45×20 tại (−85, −200, 30).
4. Chọn `tam_day`, Ctrl chọn `khoet_L` → Part → Boolean → **Cut**.
5. Chọn kết quả vừa cắt, Ctrl chọn `khoet_R` → **Cut**.

**Cản va (đỏ):**
- Box 24×420×70 tại (250, −210, 50)
- Box 24×420×70 tại (−274, −210, 50)

**Gối bản lề khay (xám):**
- Box 30×50×90 tại (195, −265, 190)
- Box 30×50×90 tại (−225, −265, 190)

## Bước 3: `agv`, dẫn động

| Tên | Loại | Kích thước | Position | Xoay | Màu |
|---|---|---|---|---|---|
| motor_L | Cylinder | R25 H85 | 0, 70, 75 | +Y | đen |
| motor_R | Cylinder | R25 H85 | 0, −155, 75 | +Y | đen |
| truc_L | Cylinder | R4 H10 | 0, 155, 75 | +Y | bạc |
| truc_R | Cylinder | R4 H10 | 0, −165, 75 | +Y | bạc |
| ga_L | Box | 60×5×70 | −30, 150, 40 | | xám |
| ga_R | Box | 60×5×70 | −30, −155, 40 | | xám |
| bi_do_truoc | Sphere | R20 | 190, 0, 20 | | bạc |
| bi_do_sau | Sphere | R20 | −190, 0, 20 | | bạc |
| vo_bi_truoc | Cylinder | R25 H10 | 190, 0, 25 | | xám |
| vo_bi_sau | Cylinder | R25 H10 | −190, 0, 25 | | xám |

## Bước 4: `agv`, pin 18650 7S4P

1. Double-click hộp `agv` cho active **trước**, để không bị cảnh báo "links out of scope".
2. Cylinder `cell`: R9.3, H65, Position (60, −28.5, 40), màu xanh lá.
3. Workbench **Draft** → chọn `cell` → Modification → Array tools → **Array**:
   - X: Number 7, Interval (19, 0, 0)
   - Y: Number 4, Interval (0, 19, 0)
   - Z: Number 1
   - Bỏ tick *Link array*.
4. Box `BMS` 120×80×4 tại (55, −40, 105), màu xanh lá đậm.

## Bước 5: `agv`, điều khiển, khí nén, cảm biến

| Nhóm | Tên | Loại | Kích thước | Position | Xoay | Màu |
|---|---|---|---|---|---|---|
| Điều khiển | hop_mach | Box | 90×110×25 | −200, −55, 40 | | xanh đậm |
| Điều khiển | IMU | Box | 40×30×12 | −20, −15, 40 | | xanh dương |
| Khí nén | may_nen | Box | 100×80×80 | −200, −170, 40 | | xám đậm |
| Khí nén | binh_khi | Cylinder | R32 H160 | −210, 120, 100 | +X | bạc |
| Khí nén | van_dien_tu | Box | 40×25×30 | −80, −80, 40 | | xanh dương |
| Khí nén | de_xi_lanh | Box | 40×30×10 | −20, −55, 40 | | xám |
| Cảm biến | ToF_truoc | Box | 16×60×24 | 250, −30, 128 | | xanh dương |
| Cảm biến | ToF_sau | Box | 16×60×24 | −266, −30, 128 | | xanh dương |
| Cảm biến | camera_QR | Cylinder | R22 H5 | 0, 0, 28 | | xanh dương |
| Cảm biến | den_LED_vong | Cylinder | R45 H2 | 0, 0, 33 | | vàng nhạt |
| Cảm biến | hut_san ×4 | Box | 24×20×8 | (203,180,27) (203,−200,27) (−227,180,27) (−227,−200,27) | | xanh dương |
| Khung | tiep_diem_sac ×2 | Box | 8×40×12 | (274,60,36) (274,−100,36) | | đồng |
| Khung | nut_dung_khan_de | Cylinder | R22 H10 | −250, −140, 165 | −X | vàng |
| Khung | nut_dung_khan | Cylinder | R16 H20 | −260, −140, 165 | −X | đỏ |

## Bước 6: `wheel_l`, `wheel_r`

| Hộp | Tên | Loại | Kích thước | Position | Xoay | Màu |
|---|---|---|---|---|---|---|
| wheel_l | lop | Cylinder | R75 H35 | 0, 162.5, 75 | +Y | đen |
| wheel_l | mam | Cylinder | R41 H39 | 0, 160.5, 75 | +Y | đỏ |
| wheel_r | lop | Cylinder | R75 H35 | 0, −197.5, 75 | +Y | đen |
| wheel_r | mam | Cylinder | R41 H39 | 0, −199.5, 75 | +Y | đỏ |

## Bước 7: `tray`, khay

| Tên | Loại | Kích thước | Position | Xoay | Màu |
|---|---|---|---|---|---|
| mat_khay | Box | 520×520×15 | −260, −260, 292.5 | | trắng |
| go_truoc | Box | 16×520×30 | 244, −260, 307.5 | | đỏ |
| go_sau | Box | 16×520×30 | −260, −260, 307.5 | | đỏ |
| go_trai | Box | 520×16×30 | −260, 244, 307.5 | | đỏ |
| truc_ban_le | Cylinder | R12 H460 | −230, −240, 270 | +X | bạc |
| tai_ban_le ×2 | Box | 40×24×14 | (100,−252,280) (−140,−252,280) | | xám |
| tai_xi_lanh | Box | 40×40×30 | −20, −100, 262.5 | | xám |
| cb_co_kien ×2 | Box | 24×8×16 | (118,236,314.5) (−142,236,314.5) | | xanh dương |

## Bước 8: Xi lanh (góc nghiêng 9.972°, điền chính xác)

| Hộp | Tên | Loại | Kích thước | Position | Xoay | Màu |
|---|---|---|---|---|---|---|
| cyl_barrel | than_xl | Cylinder | R18.5 H201 | 0, −40, 50 | Axis (1,0,0) Angle 9.972 | bạc |
| cyl_barrel | nap_xl | Cylinder | R20.5 H20 | 0, −71.3, 228.3 | Axis (1,0,0) Angle 9.972 | đỏ |
| cyl_barrel | chot_day | Cylinder | R5 H50 | −25, −40, 50 | +X | xám |
| cyl_rod | can | Cylinder | R6 H127.7 | 0, −57.9, 151.6 | Axis (1,0,0) Angle 9.972 | trắng bạc |
| cyl_rod | mat_can | Cylinder | R8 H30 | −15, −80, 277.5 | +X | xám |

Kiểm tra: đầu cần phải chạm `tai_xi_lanh` của khay, tại điểm (0, −80, 277.5).

## Bước 9: Dây điện, ống khí (nhóm Dây điện)

Cách vẽ 1 sợi dây:

1. Workbench **Draft** → **Wire**: nhập từng điểm X, Y, Z → Enter, hết điểm thì bấm **Finish**.
   - **Đoạn đầu tiên phải đi thẳng lên (+Z).**
2. Chọn wire → Data → `Fillet Radius` = 10.
3. Part → Primitives → **Circle**: Radius = ½ đường kính dây, Position = **điểm đầu** của wire.
4. Part → **Sweep**:
   - Đưa Circle sang danh sách bên phải.
   - Bấm *Sweep Path* → click vào wire → *Done*.
   - Tick **Create solid** và **Frenet** → OK.
5. Tô màu, kéo vào nhóm Dây điện.

| Sợi | Ø | Màu | Các điểm (x, y, z) |
|---|---|---|---|
| Pin + → mạch | 3 | đỏ | (100,−10,109) → (100,−10,140) → (−150,−10,140) → (−150,−10,65) |
| Pin − → mạch | 3 | đen | như trên, y = +10 |
| Mạch → motor trái | 3 | đỏ | (−120,50,65) → (−120,50,120) → (0,110,120) → (0,110,100) |
| Mạch → motor phải | 3 | đỏ | (−120,−50,65) → (−120,−50,120) → (0,−110,120) → (0,−110,100) |
| Ống khí van → xi lanh | 6 | xanh dương | (−60,−67,70) → (−60,−67,100) → (−20,−50,85) |

Quy ước:
- Dây nguồn Ø3: đỏ = +24 V, đen = GND.
- Dây tín hiệu Ø1.5: vàng / xanh lá.
- Ống khí Ø6: xanh dương.
- Dây đi lên khay: đoạn trong thân vẽ trong `agv`, kết thúc sát trục bản lề; đoạn còn lại vẽ trong `tray`.

## Bước 10: Xuất sang MuJoCo

1. Chọn tất cả → Part → **Check geometry**: không có lỗi đỏ.
2. Kiểm tra 6 hộp có Placement = 0 và khay đang nằm ngang. Ctrl+S.
3. Macro → Macros… → *User macros location* chọn `tools/freecad` → `export_links.FCMacro` → **Execute**.
   - Report view phải báo `Link chưa có trong CAD: không`.
4. Terminal VS Code:
   ```bash
   python3 tools/cad_to_mjcf.py
   python3 tools/view_robot.py --view --cad
   python3 tools/test_agv.py --view --cad
   ```

## Bước 11: Thuyết trình

- **Ẩn/hiện:** chọn nhóm trong cây → **Space**.
- **Phóng vào một phần:** chọn vật → phím **V, S** (Fit selection).
- **Ảnh tách lớp:**
  1. Tạm đặt Placement z của `tray` = 260, `cyl_barrel` / `cyl_rod` = 120.
  2. Chụp: Tools → Save picture.
  3. **Đặt lại 0** trước khi xuất mesh.
- **Chuyển động** (lật khay, chạy trong kho): chiếu MuJoCo (`test_agv.py --view --cad`).
- **MuJoCo, panel trái → Group enable:**
  - group 2 = mesh CAD
  - group 3 = khối va chạm vật lý
  - group 4 = hình khối cũ
