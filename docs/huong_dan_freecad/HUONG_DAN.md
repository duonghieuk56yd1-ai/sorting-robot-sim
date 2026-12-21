# Vẽ robot AGV trong FreeCAD rồi đưa vào MuJoCo, từng bước

> **Lưu ý (21/12/2026):** hướng dẫn này dựng **bản robot trước** (thân hộp kín, 1 xi lanh Ø25). Robot hiện tại trong repo theo bản vẽ FreeCAD của nhóm: khung nhôm hở, 2 xi lanh Ø20 ở đầu trước / sau, pin ghép cell, động cơ có hộp số (xem `config/robot.yaml`, `tools/gen_robot.py` và báo cáo `docs/bao_cao_v2/`). Cách dựng từng bước vẫn giống hệt: khớp, xi lanh khép kín bằng `connect`, cảm biến, mesh hiển thị + khối va chạm đơn giản.

Hướng dẫn này đi qua 3 phần:

1. **Phần 1 – Chuẩn bị:** cài FreeCAD và học các thao tác cơ bản.
2. **Phần 2 – FreeCAD:** vẽ 4 file chi tiết (thân, bánh, khay, xi lanh) rồi xuất 8 file STL.
3. **Phần 3 – MuJoCo:** bắt đầu từ thư mục trống, đưa STL vào, ráp thành robot chạy được.

Kết quả cuối:

| Robot trong MuJoCo dùng hình FreeCAD | Lật khay đổ kiện | Gầm xe (hốc camera QR) |
|---|---|---|
| ![](hinh/m_robot.png) | ![](hinh/m_lat_khay.png) | ![](hinh/m_gam.png) |

Kích thước theo `config/robot.yaml` (bản fork). Mọi bước đã chạy thử với **FreeCAD 1.1.4** và **MuJoCo 4.2**. FreeCAD 1.0 cũng làm được, chỗ nào khác tên nút có ghi chú.

Không muốn tự vẽ, hoặc vẽ xong muốn đối chiếu? `ve_robot_freecad.py` là macro làm đúng các bước dưới đây và xuất sẵn STL (xem mục 2.6).

---

## Ý tưởng chính (đọc trước khi vẽ)

MuJoCo dùng **2 loại hình** cho mỗi bộ phận:

| | Dùng để | Lấy từ |
|---|---|---|
| **Hình hiển thị** | Nhìn cho đẹp, giống thật | **STL vẽ trong FreeCAD** |
| **Hình va chạm** | Tính va chạm, khối lượng | **Khối hộp, trụ đơn giản** (đã có sẵn trong robot của repo) |

Không dùng STL để tính va chạm vì:
- MuJoCo tính va chạm của mesh bằng **bao lồi** (convex hull). Bao lồi của thân sẽ lấp mất hốc camera, bao lồi của khay sẽ lấp phần lòng khay giữa các gờ, khiến kiện không nằm trong khay được.
- Đội 40 robot va chạm bằng mesh sẽ chạy chậm hẳn.

Vì vậy chỉ cần vẽ trong FreeCAD **những bộ phận nhìn thấy được và có hình dạng đáng vẽ**. Bi đỡ, cảm biến, đèn, tiếp điểm sạc vẫn để khối nhỏ trong XML.

**Mỗi bộ phận chuyển động riêng phải vẽ trong hệ trục của chính nó:** gốc toạ độ đặt tại khớp mà nó quay hoặc trượt quanh. Nhờ vậy khi đưa vào MuJoCo chỉ cần gắn STL vào đúng body, **không phải chỉnh vị trí**.

| File FreeCAD | Body trong file | Gốc toạ độ của file | Xuất ra STL | Gắn vào body MuJoCo | Màu |
|---|---|---|---|---|---|
| `than.FCStd` | Than | Tâm robot, trên mặt sàn | `than.stl` | `agv` | đen |
| | CanVaTruoc + CanVaSau | như trên | `can_va.stl` | `agv` | đỏ |
| `banh.FCStd` | Banh | Tâm bánh, trục quay = trục Y | `banh.stl` | `wheel_l`, `wheel_r` | đen |
| `khay.FCStd` | Khay | Trục bản lề | `khay.stl` | `tray` | trắng |
| | GoKhay | như trên | `go_khay.stl` | `tray` | đỏ |
| | TrucBanLe | như trên | `truc_ban_le.stl` | `tray` | thép |
| `xi_lanh.FCStd` | ThanXiLanh | Chốt đáy, trục xi lanh = trục Z | `xi_lanh_than.stl` | `cyl_barrel` | thép |
| | CanXiLanh | Đầu trong của cần, trục Z | `xi_lanh_can.stl` | `cyl_rod` | trắng bạc |

STL không mang màu: một file là một màu. Muốn hai màu (khay trắng, gờ đỏ) thì vẽ hai Body và xuất hai file.

**Trục toạ độ robot:** X hướng tiến, Y sang trái, Z lên (giống `config/robot.yaml`). Trong FreeCAD vẽ bằng **mm**.

---

# PHẦN 1 – CHUẨN BỊ

## 1.1 Cài FreeCAD

**Ubuntu:** tải bản AppImage ở trang chủ freecad.org (mục Download → Linux), rồi:

```bash
chmod +x FreeCAD_*.AppImage
```

```bash
./FreeCAD_*.AppImage
```

**Windows:** tải bộ cài `.exe` ở freecad.org (mục Download → Windows), cài như phần mềm bình thường.

**Lần đầu mở**, FreeCAD hỏi mấy lựa chọn:
- Language: **English** (tài liệu, video trên mạng đều dùng tiếng Anh).
- Unit system: **Standard (mm, kg, s, degree)**.
- Navigation style: chọn kiểu chuột quen tay (SolidWorks, Blender, Gesture...). Không quen cái nào thì chọn Gesture.

## 1.2 Các thao tác dùng trong bài

Vào workbench **Part Design**: thanh công cụ trên cùng → ô chọn workbench → Part Design.

Bật 3 khung cần dùng (menu View → Panels):
- **Model / Tasks** (combo view): cây đối tượng và hộp thoại.
- **Property view**: bảng thuộc tính của đối tượng đang chọn.
- **Python console** và **Report view**: kiểm tra kích thước, đọc thông báo.

| Thuật ngữ | Nghĩa | Cách làm |
|---|---|---|
| **Body** | Một khối đặc (1 chi tiết) | Nút **Create body** (hình khối xanh) |
| **Sketch** | Bản phác 2D trên 1 mặt phẳng | Nút **Create sketch** → chọn mặt phẳng XY / XZ / YZ |
| **Attachment Offset** | Đẩy sketch ra khỏi mặt phẳng gốc một đoạn | Chọn sketch → Property view → Data → **Attachment** → **Attachment Offset** → **Position** → ô **z** |
| **Pad** | Đùn sketch thành khối | Nút **Pad**: nhập **Length**, tick **Reversed** nếu muốn đùn ngược chiều |
| **Pocket** | Khoét bằng sketch | Nút **Pocket**: Type = **Dimension**, Length, **Reversed** |
| **Pad đối xứng** | Đùn đều 2 phía mặt sketch | Hộp thoại Pad → **Side: Symmetric** (FreeCAD 1.0: tick **Symmetric to plane**) |
| **Fillet** | Bo tròn cạnh | Chọn cạnh (Ctrl + click nhiều cạnh) → nút **Fillet** → nhập Radius |

**Vẽ hình chữ nhật có tâm cho trước** (dùng rất nhiều trong bài):
1. Trong sketch chọn công cụ **Centered rectangle** (trong nút rectangle, bấm mũi tên nhỏ để thấy).
2. Click điểm tâm, kéo ra, click lần nữa.
3. Đặt kích thước: công cụ **Dimension** (phím **D**) hoặc **Constrain horizontal distance** (phím **L**) / **Constrain vertical distance** (phím **I**). Chọn 2 cạnh đối diện để đặt chiều rộng, chiều cao.
4. Đặt vị trí tâm: chọn **điểm tâm** và **gốc toạ độ** của sketch → ràng buộc khoảng cách ngang = cx, khoảng cách dọc = cy. Tâm ở gốc thì click tâm ngay vào gốc, nó tự dính vào gốc.
5. Sketch hiện màu xanh lá ("Fully constrained") là đủ ràng buộc. Bấm **Close** để thoát.

**Hệ trục trong sketch** (quan trọng khi nhập toạ độ tâm):

| Mặt phẳng | Trục ngang của sketch | Trục dọc của sketch | Attachment Offset z đẩy theo |
|---|---|---|---|
| XY_Plane | X robot | Y robot | Z robot (lên) |
| YZ_Plane | Y robot | Z robot | X robot (tới trước) |
| XZ_Plane | X robot | Z robot | trục Y (dùng Pad đối xứng nên chiều không quan trọng) |

**Kiểm tra kích thước** sau mỗi chi tiết: gõ trong Python console (thay `Than` bằng tên Body):

```python
b = App.ActiveDocument.getObject("Than"); print(b.Shape.BoundBox, round(b.Shape.Volume / 1000, 1), "cm3")
```

So với số trong mục "Kiểm tra" của từng bước.

---

# PHẦN 2 – VẼ TRONG FREECAD

## 2.1 File `than.FCStd`: thân + cản va

**Gốc toạ độ = tâm robot trên mặt sàn.**

![](hinh/f1_than.png)

Tạo file mới (File → New), lưu ngay thành `than.FCStd`.

### Body Than

1. **Create body**, đổi tên thành `Than` (chọn trong cây, phím F2).
2. **Khối thân:**
   - Create sketch → **XY_Plane**.
   - Vẽ Centered rectangle tâm ở gốc, **500 × 440**.
   - Close. Chọn sketch → Property view → Attachment Offset → Position **z = 35** (gầm cao 35 mm).
   - Chọn sketch → **Pad**, Length **175**: thân đi từ z 35 lên z 210.
3. **Bo góc** (cho đẹp, không bắt buộc): Ctrl + click 4 cạnh **đứng** ở 4 góc → **Fillet**, Radius **20**.
4. **Hốc camera QR:**
   - Create sketch → **XY_Plane**, Attachment Offset **z = 35** (ngay mặt đáy).
   - Centered rectangle tâm ở gốc, **130 × 130**.
   - **Pocket**: Type Dimension, Length **100**, tick **Reversed** để khoét **lên trên** (từ z 35 đến z 135).

   Không tick Reversed thì Pocket khoét xuống phía dưới mặt đáy, vào chỗ không có vật liệu, và báo lỗi hoặc không khoét được gì.

### Body CanVaTruoc, CanVaSau

5. **Create body** mới, tên `CanVaTruoc`:
   - Create sketch → **YZ_Plane**, Attachment Offset **z = 250** (mặt trước thân, x = 250).
   - Centered rectangle **420 × 70**, tâm tại (0, 85). Trên YZ_Plane, trục ngang là Y, trục dọc là Z, nên cản va nằm từ z 50 tới 120.
   - **Pad** Length **20**: x từ 250 tới 270.
6. **Create body** mới, tên `CanVaSau`:
   - Sketch **YZ_Plane**, Attachment Offset **z = -250**, rectangle giống hệt.
   - **Pad** Length **20**, tick **Reversed**: x từ −250 tới −270.

**Kiểm tra:**

| Body | BoundBox (mm) | Thể tích |
|---|---|---|
| Than | x −250..250, y −220..220, z 35..210 | ≈ 36 750 cm³ |
| CanVaTruoc + CanVaSau | x ±250..±270, y −210..210, z 50..120 | 588 cm³ mỗi cái |

Thể tích Than = 500 × 440 × 175 − 4 góc bo (60 cm³) − hốc (130 × 130 × 100 = 1 690 cm³). Ra khoảng 38 440 cm³ là quên khoét hốc, hoặc hốc khoét sai chiều.

Nhìn gầm xe phải thấy lỗ vuông ở giữa:

![](hinh/f1_than_gam.png)

## 2.2 File `banh.FCStd`: bánh xe

**Gốc toạ độ = tâm bánh. Trục quay = trục Y.**

![](hinh/f2_banh.png)

1. File mới, lưu `banh.FCStd`. **Create body** tên `Banh`.
2. Create sketch → **XZ_Plane**. Vẽ **Circle** tâm ở gốc, đường kính **150** (Constrain diameter).
3. **Pad** Length **35**, **Side: Symmetric** (bản 1.0: tick Symmetric to plane): bánh dày 35, nằm từ y −17.5 tới 17.5.
4. **Bo mép lốp:** chọn 2 cạnh tròn ngoài cùng → Fillet **5**.
5. **Lõm moay-ơ 2 mặt** (cho có hình bánh xe):
   - Sketch **XZ_Plane**, Attachment Offset **z = 17.5**, circle Ø**90** tâm gốc → **Pocket** Length **4** (khoét vào trong).
   - Sketch **XZ_Plane**, Attachment Offset **z = -17.5**, circle Ø**90** → **Pocket** Length **4**, tick **Reversed**.

   Nếu Pocket báo không cắt được gì thì đảo ô Reversed.

**Kiểm tra:** BoundBox x, z −75..75, y −17.5..17.5; thể tích ≈ 563 cm³.

Chỉ cần vẽ **1 bánh**. MuJoCo dùng cùng file `banh.stl` cho cả bánh trái và bánh phải.

## 2.3 File `khay.FCStd`: khay, gờ, trục bản lề

**Gốc toạ độ = trục bản lề.** Khay nằm về phía +Y (bên trái) của trục; mép phải khay cách trục 20 mm.

![](hinh/f3_khay.png)

Các số tính từ bản lề:
- Tâm tấm khay cách trục 240 mm về +Y.
- Đáy tấm khay cao hơn trục 22.5 mm, tấm dày 15 mm, nên mặt khay ở +37.5.

### Body Khay

1. File mới, lưu `khay.FCStd`. **Create body** tên `Khay`.
2. **Tấm khay:** Sketch **XY_Plane**, Attachment Offset **z = 22.5**. Centered rectangle **520 × 520**, tâm tại **(0, 240)** → **Pad** **15**.
3. **Tai nối đầu cần xi lanh** (dưới khay): Sketch **XY_Plane**, offset **z = 22.5**. Centered rectangle **40 × 40**, tâm **(120, 160)** → **Pad** **30**, tick **Reversed** (thò xuống dưới khay).

### Body GoKhay (gờ chắn, để tô màu đỏ riêng)

4. **Create body** tên `GoKhay`. Vẽ 3 gờ, mỗi gờ là 1 sketch **XY_Plane**, offset **z = 37.5** (mặt khay), rồi **Pad 30**:

| Gờ | Centered rectangle | Tâm |
|---|---|---|
| Trước | 16 × 520 | (252, 240) |
| Sau | 16 × 520 | (−252, 240) |
| Trái | 520 × 16 | (0, 492) |

   Mép phải (phía bản lề) **để trống** cho kiện trượt ra. Gờ trước/sau chồng lên gờ trái ở 2 góc: Body tự gộp lại, không sao.

### Body TrucBanLe

5. **Create body** tên `TrucBanLe`. Sketch **YZ_Plane**, circle Ø**24** tâm gốc → **Pad** **460**, **Side: Symmetric** (trục dài từ x −230 tới 230).

**Kiểm tra:**

| Body | BoundBox (mm) | Thể tích |
|---|---|---|
| Khay | x −260..260, y −20..500, z −7.5..37.5 | 4 104 cm³ |
| GoKhay | x −260..260, y −20..500, z 37.5..67.5 | 733 cm³ |
| TrucBanLe | x −230..230, y, z −12..12 | 208 cm³ |

## 2.4 File `xi_lanh.FCStd`: xi lanh khí nén

**ThanXiLanh: gốc = chốt đáy. CanXiLanh: gốc = đầu trong của cần.** Cả hai dọc theo trục Z. Hai Body nằm chồng lên nhau trong file là bình thường: MuJoCo sẽ đặt chúng vào đúng chỗ.

![](hinh/f4_xi_lanh.png)

Kích thước lấy từ `docs/huong_dan_ve_robot/tinh_xi_lanh.py` (xi lanh dài 221 mm khi rút, hành trình 108 mm).

1. File mới, lưu `xi_lanh.FCStd`.
2. **Body ThanXiLanh:**
   - Sketch **XY_Plane**, circle Ø**37** → **Pad 191.1** (ống xi lanh).
   - Sketch **XY_Plane** offset **z = 171.1**, circle Ø**41** → **Pad 20** (nắp đầu).
   - Sketch **XY_Plane** offset **z = -15**, Centered rectangle **40 × 60** → **Pad 30** (gối chốt đáy).
3. **Body CanXiLanh:** Sketch **XY_Plane**, circle Ø**12** → **Pad 127.9**.

**Kiểm tra:** ThanXiLanh z −15..191.1, ≈ 266 cm³; CanXiLanh z 0..127.9, ≈ 14.5 cm³.

## 2.5 Xuất STL

Làm cho từng dòng trong bảng ở đầu bài:

1. Trong cây, **chọn Body** cần xuất. Với `can_va.stl`, Ctrl + click chọn cả `CanVaTruoc` và `CanVaSau`.
2. **File → Export...** → ô loại file chọn **STL Mesh (\*.stl \*.ast)**.
3. Lưu vào thư mục `mujoco/stl/` (cạnh file hướng dẫn này), đúng tên trong bảng: `than.stl`, `can_va.stl`, `banh.stl`, `khay.stl`, `go_khay.stl`, `truc_ban_le.stl`, `xi_lanh_than.stl`, `xi_lanh_can.stl`.

**Muốn chỉnh độ mịn** (bánh xe hơi gợn, hoặc file quá nặng): dùng workbench **Mesh Design** → **Meshes → Create mesh from shape...** → chọn Body → **Standard**, Surface deviation **0.2 mm**, Angular deviation **15°** → OK. Sau đó chọn mesh vừa tạo → **Meshes → Export mesh...** → `.stl`. Mỗi chi tiết nên dưới vài chục nghìn tam giác.

## 2.6 (Tuỳ chọn) Chạy macro thay vì tự vẽ

`ve_robot_freecad.py` làm đúng các bước 2.1–2.5:
- Trong FreeCAD: **File → Open** → chọn `ve_robot_freecad.py` → bấm nút **Execute macro** (tam giác xanh) trên thanh công cụ. Report view in ra thư mục chứa kết quả.
- Không cần mở giao diện:

```bash
freecadcmd docs/huong_dan_freecad/ve_robot_freecad.py
```

`freecadcmd` nằm ở:
- Windows: thư mục cài FreeCAD, trong `bin\freecadcmd.exe`.
- Ubuntu dùng AppImage: giải nén 1 lần bằng `./FreeCAD_*.AppImage --appimage-extract`, rồi chạy `squashfs-root/usr/bin/freecadcmd`.

Macro tạo 4 file `.FCStd` trong `freecad/` và 8 file STL trong `mujoco/stl/`, rồi in bảng BoundBox và thể tích để so với bài của bạn. Repo đã có sẵn kết quả của macro, nên Phần 3 làm được ngay cả khi chưa vẽ xong.

---

# PHẦN 3 – ĐƯA VÀO MUJOCO, TỪ ĐẦU

## 3.1 Cài MuJoCo

Trong thư mục repo:

```bash
python3 -m venv .venv
```

```bash
source .venv/bin/activate
```

(Windows: `.venv\Scripts\activate`)

```bash
pip install -r requirements.txt
```

Kiểm tra:

```bash
python -m mujoco.viewer
```

Cửa sổ trống hiện ra là được.

## 3.2 Sắp xếp thư mục

```
docs/huong_dan_freecad/mujoco/
├── stl/              8 file STL từ FreeCAD
├── m1_xem_than.xml   bước 3.3: thử 1 mesh
├── agv_cad.xml       bước 3.4: robot dùng mesh
└── cad_thu.xml       bước 3.6: sàn có mã QR + kiện hàng + robot
```

Đường dẫn file trong XML tính từ **thư mục của file XML được mở** (file chính). Nên để các file `.xml` cùng chỗ và khai `meshdir="stl"`.

## 3.3 Thử nạp 1 mesh: `m1_xem_than.xml`

Bước này kiểm tra **đơn vị** và **vị trí** trước khi ráp cả robot.

```xml
<mujoco model="m1_xem_than">
  <compiler meshdir="stl"/>                                     <!-- STL nằm trong thư mục stl/ -->
  <asset>
    <mesh name="than" file="than.stl" scale="0.001 0.001 0.001"/>   <!-- mm -> m -->
  </asset>
  <worldbody>
    <light pos="1 -1 3" dir="-0.3 0.3 -1"/>
    <geom name="floor" type="plane" size="2 2 0.1" rgba="0.6 0.6 0.62 1"/>
    <body name="than" pos="0 0 0">                               <!-- không có joint: đứng yên -->
      <geom type="mesh" mesh="than" rgba="0.17 0.17 0.19 1" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
</mujoco>
```

Mở:

```bash
cd docs/huong_dan_freecad/mujoco
```

```bash
python -m mujoco.viewer --mjcf=m1_xem_than.xml
```

**Đúng:** thân rộng nửa mét, đáy cách sàn một khe nhỏ (35 mm).
- Thân to như toà nhà: quên `scale`.
- Thân lơ lửng hoặc chìm dưới sàn: lúc vẽ đặt sai Attachment Offset.

## 3.4 Ráp mesh vào robot: `agv_cad.xml`

Không viết lại robot từ đầu: lấy robot đã có (khớp, động cơ, xi lanh, cảm biến đều chạy đúng) và chỉ **thay phần hiển thị**.

1. **Chép robot gốc.** Repo đã có sẵn `agv_cad.xml` hoàn chỉnh; tự làm thì chép ra tên khác cho khỏi ghi đè:

```bash
cp ../../huong_dan_ve_robot/agv_tu_ve.xml agv_cad_tu_lam.xml
```

   Làm xong các bước dưới, sửa dòng `<include file="agv_cad.xml"/>` trong `cad_thu.xml` thành `agv_cad_tu_lam.xml` để chạy bản của bạn.

   (Robot này vẽ bằng khối hộp, giống hệt `models/robot/robot.xml` của repo. Cách dựng: `docs/huong_dan_ve_robot/HUONG_DAN.md`.)

2. **Báo cho MuJoCo thư mục STL:** sửa dòng compiler:

```xml
<compiler angle="degree" meshdir="stl"/>
```

3. **Thêm class ẩn khối va chạm và khai báo mesh:** dán ngay sau `</default>` của class `visual`, trước `</default>` ngoài cùng:

```xml
    <default class="an">
      <geom group="3"/>          <!-- vẫn va chạm, vẫn có khối lượng; chỉ ẩn khỏi màn hình -->
    </default>
  </default>
  <asset>
    <mesh name="than"         file="than.stl"         scale="0.001 0.001 0.001"/>
    <mesh name="can_va"       file="can_va.stl"       scale="0.001 0.001 0.001"/>
    <mesh name="banh"         file="banh.stl"         scale="0.001 0.001 0.001"/>
    <mesh name="khay"         file="khay.stl"         scale="0.001 0.001 0.001"/>
    <mesh name="go_khay"      file="go_khay.stl"      scale="0.001 0.001 0.001"/>
    <mesh name="truc_ban_le"  file="truc_ban_le.stl"  scale="0.001 0.001 0.001"/>
    <mesh name="xi_lanh_than" file="xi_lanh_than.stl" scale="0.001 0.001 0.001"/>
    <mesh name="xi_lanh_can"  file="xi_lanh_can.stl"  scale="0.001 0.001 0.001"/>
  </asset>
```

4. **Trong body `agv` (thân):** thêm `class="an"` cho 5 khối `chassis*` và 2 khối `bumper_*`. Rồi thêm 2 mesh, không cần `pos` vì STL đã vẽ đúng hệ trục robot:

```xml
<geom name="chassis" class="an" type="box" ... />          <!-- làm tương tự với chassis_f/_b/_l/_r, bumper_f/_b -->
<geom class="visual" type="mesh" mesh="than"   rgba="0.17 0.17 0.19 1"/>
<geom class="visual" type="mesh" mesh="can_va" rgba="0.62 0.07 0.09 1"/>
```

5. **Trong body `wheel_l` và `wheel_r`:** thêm `class="an"` cho geom cylinder của bánh, thêm mesh:

```xml
<geom class="an" type="cylinder" size="0.075 0.0175" zaxis="0 1 0" ... mass="1.2" .../>
<geom class="visual" type="mesh" mesh="banh" rgba="0.08 0.08 0.09 1"/>
```

6. **Trong body `tray`:** thêm `class="an"` cho `tray`, `lip_f`, `lip_b`, `lip_l`. Xoá 2 geom visual cũ (trục bản lề hình trụ, tai nối hình hộp) vì mesh đã có. Thêm:

```xml
<geom class="visual" type="mesh" mesh="khay"        rgba="0.93 0.93 0.94 1"/>
<geom class="visual" type="mesh" mesh="go_khay"     rgba="0.62 0.07 0.09 1"/>
<geom class="visual" type="mesh" mesh="truc_ban_le" rgba="0.62 0.64 0.67 1"/>
```

7. **Trong body `cyl_barrel` và `cyl_rod`:** geom trụ cũ đang giữ khối lượng (0.5 kg và 0.15 kg), nên **giữ lại nhưng ẩn** bằng `group="3"`. Xoá nắp và gối cũ, thêm mesh:

```xml
<!-- trong cyl_barrel -->
<geom class="visual" type="cylinder" fromto="0 0 0 0 0 0.1911" size="0.0185" mass="0.5" density="1000" group="3"/>
<geom class="visual" type="mesh" mesh="xi_lanh_than" rgba="0.70 0.72 0.75 1"/>
<!-- trong cyl_rod -->
<geom class="visual" type="cylinder" fromto="0 0 0 0 0 0.1279" size="0.006" mass="0.15" density="1000" group="3"/>
<geom class="visual" type="mesh" mesh="xi_lanh_can" rgba="0.88 0.89 0.9 1"/>
```

File hoàn chỉnh để so: `mujoco/agv_cad.xml`.

**Tại sao không cần chỉnh vị trí mesh?** Mỗi STL vẽ với gốc tại khớp của nó, mà body MuJoCo cũng đặt gốc tại khớp đó. Gốc trùng gốc nên `pos` mặc định = 0 là đúng.

## 3.5 Kiểm tra robot

Mở robot trên sàn có kiện (file ở bước 3.6):

```bash
python -m mujoco.viewer --mjcf=cad_thu.xml
```

- **So hình FreeCAD với khối va chạm:** panel trái → **Group enable** → bật **Geom 3**, tắt **Geom 1**. Các khối hộp phải nằm trùng khít với hình FreeCAD.

  ![](hinh/m_va_cham.png)

- **Khay lật:** panel phải → Control → kéo `cyl` lên 600000. Mesh khay, gờ, xi lanh, cần phải quay và trượt cùng nhau. Đầu cần chạm đúng tai nối dưới khay.
- **Bánh quay:** kéo `wheel_l`, `wheel_r` lên +10.
- **Khối lượng vẫn đúng** (≈ 30.05 kg), vì mesh class `visual` có `density=0` nên không cộng thêm:

```bash
python -c "import mujoco as m; M=m.MjModel.from_xml_path('cad_thu.xml'); print(M.body_subtreemass[M.body('agv').id])"
```

## 3.6 Chạy thử: sàn có mã QR + kiện hàng

`cad_thu.xml` giống `docs/huong_dan_ve_robot/buoc_8_thu.xml`, chỉ khác dòng include:

```xml
<include file="agv_cad.xml"/>
```

Chạy kịch bản: đọc QR → chạy 1 ô → đọc QR → lật khay → hạ khay:

```bash
python ../../huong_dan_ve_robot/thu_robot.py --scene cad_thu.xml
```

Kết quả (máy không màn hình thêm `--headless`):

```
[đứng ở ô (0, 0), có kiện] t = 0.5 s
   hụt sàn  [25, 25, 25, 25] mm | ToF trước 1.59 m | có kiện 0.14 / 0.14 m | khay -0.1° | áp 0.0 bar
   QR ô (0.0, 0.0): robot lệch tâm ô (+0.0, -0.0) mm -> vị trí (0.000, 0.000), hướng -0.0°  | thật (-0.000, 0.000), 0.0°
[tới ô (0.8, 0)] t = 2.5 s
   QR ô (0.8, 0.0): robot lệch tâm ô (+20.0, +1.5) mm -> vị trí (0.780, -0.002), hướng 0.1°  | thật (0.781, -0.002), 0.1°
[lật khay] t = 3.4 s
   ... có kiện 0.66 / 0.66 m | khay 40.1° | áp 6.0 bar
[hạ khay] t = 5.0 s
   ... có kiện -1.00 / -1.00 m | khay 0.9° | áp 0.0 bar
Kiện nằm ở (0.78, -0.40): đã đổ sang phải robot
```

Kết quả giống hệt robot khối hộp: hình FreeCAD chỉ đổi phần nhìn, không đổi vật lý. Camera QR vẫn nhìn xuống sàn qua hốc trong mesh thân.

---

## Lỗi hay gặp

| Hiện tượng | Nguyên nhân, cách sửa |
|---|---|
| Robot to gấp 1000 lần | Quên `scale="0.001 0.001 0.001"` trên `<mesh>` |
| Một chi tiết lệch chỗ, quay sai hướng | Lúc vẽ đặt sai gốc toạ độ hoặc sai mặt phẳng sketch. So BoundBox với bảng "Kiểm tra" |
| `resource not found` / không tìm thấy STL | Sai `meshdir` hoặc tên file. Đường dẫn tính từ thư mục của file XML chính đang mở |
| Pocket không khoét được, báo lỗi | Đảo ô **Reversed** |
| Pad đối xứng không có ô Symmetric | FreeCAD 1.0: tick **Symmetric to plane**; 1.1: **Side → Symmetric** |
| Cả khay một màu | STL không mang màu: tách Body (Khay / GoKhay), xuất 2 file, tô 2 `rgba` |
| Kiện rơi xuyên khay, robot đi xuyên tường | Đã xoá khối va chạm. Phải **giữ** khối hộp (`class="an"`), mesh chỉ để nhìn |
| Báo lỗi khối lượng / quán tính của mesh | Mesh dùng `class="visual"` (density 0) |
| Viewer giật | STL quá nhiều tam giác: xuất lại với Surface deviation lớn hơn (mục 2.5) |
| Camera QR thấy toàn màu đen | Hốc camera trong FreeCAD bị thiếu hoặc khoét sai chiều (kiểm tra thể tích thân ≈ 36 750 cm³) |
