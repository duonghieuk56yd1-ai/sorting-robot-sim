# Vẽ robot AGV lật khay trong MuJoCo, từ A đến Z

> **Lưu ý (21/12/2026):** hướng dẫn này dựng **bản robot trước** (thân hộp kín, 1 xi lanh Ø25). Robot hiện tại trong repo theo bản vẽ FreeCAD của nhóm: khung nhôm hở, 2 xi lanh Ø20 ở đầu trước / sau, pin ghép cell, động cơ có hộp số (xem `config/robot.yaml`, `tools/gen_robot.py` và báo cáo `docs/bao_cao_v2/`). Cách dựng từng bước vẫn giống hệt: khớp, xi lanh khép kín bằng `connect`, cảm biến, mesh hiển thị + khối va chạm đơn giản.

Hướng dẫn này dựng lại **đúng con robot của repo** (`models/robot/robot.xml`) bằng tay, qua 8 bước. Mỗi bước có sẵn một file XML mở được ngay, nên có thể vừa đọc vừa xem. Robot vẽ xong (`agv_tu_ve.xml`) giống hệt bản repo sinh ra: cùng 30.05 kg, 17 cảm biến, khay lật và hạ cùng thời gian.

| Bước | File | Làm gì |
|---|---|---|
| A | – | Cài đặt |
| B | – | Quy ước, thông số |
| 1 | `buoc_1_khung.xml` | Khung file, sàn, thân tạm 1 khối hộp |
| 2 | `buoc_2_than.xml` | Thân có hốc camera ở tâm |
| 3 | `buoc_3_banh.xml` | Bánh chủ động, bi đỡ, động cơ |
| 4 | `buoc_4_khay.xml` | Khay lật, bản lề |
| 5 | `buoc_5_xi_lanh.xml` | Xi lanh khí nén (cơ cấu kín) |
| 6 | `buoc_6_chi_tiet.xml` | Cản va, đèn, tiếp điểm sạc, bình khí |
| 7 | `buoc_7_cam_bien.xml` | 18 cảm biến |
| 8 | `buoc_8_thu.xml`, `thu_robot.py` | Chạy thử trên sàn có mã QR |
| C | – | Repo sinh robot tự động thế nào, sửa thông số ở đâu |
| D | – | Lỗi hay gặp |

Mỗi file bước = file bước trước + phần mới. Phần mới có comment `===== BƯỚC N =====` để dễ tìm.

---

## A. Cài đặt

Cần Python 3.10 trở lên. Ubuntu 22.04 (máy chạy ROS 2 Humble) hay Windows đều được.

Lấy repo (bản fork):

```bash
git clone https://github.com/duonghieuk56yd1-ai/sorting-robot-sim.git
```

```bash
cd sorting-robot-sim
```

Tạo môi trường Python riêng và cài thư viện:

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
python -c "import mujoco; print(mujoco.__version__)"
```

```bash
python -m mujoco.viewer --mjcf=docs/huong_dan_ve_robot/buoc_1_khung.xml
```

Cửa sổ hiện ra một khối hộp đen trên sàn là xong.

Cách dùng viewer:
- Chuột trái kéo: xoay. Chuột phải kéo: dời. Cuộn: zoom.
- Nháy đúp vào một vật để chọn, rồi giữ **Ctrl + chuột phải** kéo để đẩy nó.
- Panel phải, mục **Control**: thanh trượt cho từng động cơ, xi lanh.
- Panel trái: **Rendering** bật khung toạ độ, điểm tiếp xúc; **Group enable** bật/tắt nhóm geom, site.
- Sửa file XML xong bấm **Reload** (panel trái, mục File), không cần tắt cửa sổ.

Máy không có màn hình (server, WSL không GUI) thì thêm `MUJOCO_GL=egl` trước lệnh chạy script.

---

## B. Quy ước và thông số

**Trục toạ độ robot:** x hướng tiến, y sang trái, z lên. Gốc nằm trên mặt sàn, ngay dưới tâm trục bánh. Đơn vị m, kg; góc trong file viết bằng độ (`<compiler angle="degree"/>`).

**Mấy khái niệm MJCF dùng trong bài:**

| Thẻ | Nghĩa |
|---|---|
| `body` | Một vật cứng; body con gắn vào body cha |
| `joint` | Khớp nối body con với cha: `freejoint` (bay tự do), `hinge` (quay), `slide` (trượt) |
| `geom` | Hình của body: `box`, `cylinder`, `sphere`... Có va chạm và khối lượng, trừ khi đặt class `visual` |
| `site` | Điểm/vùng đánh dấu, không va chạm. Dùng để gắn cảm biến |
| `camera` | Camera gắn trên body |
| `equality` | Ràng buộc thêm, ở đây dùng để khép vòng xi lanh – khay |
| `actuator` | Động cơ, xi lanh: thứ nhận lệnh điều khiển |
| `sensor` | Cảm biến: đọc số đo trong mô phỏng |

**Lưu ý `size`:** box ghi **nửa** kích thước (thân 0.50 × 0.44 × 0.175 → `size="0.25 0.22 0.0875"`). Cylinder ghi `bán_kính nửa_chiều_dài`.

**Class `visual`:** chi tiết chỉ để nhìn (đèn, tiếp điểm, bình khí...) dùng class này, vì `contype=0` nên không va chạm và `density=0` nên không có khối lượng. Nhờ vậy vẽ thêm bao nhiêu chi tiết cũng không làm sai khối lượng xe.

**Thông số** (lấy từ `config/robot.yaml` và báo cáo):

| Bộ phận | Số liệu |
|---|---|
| Thân | 0.50 × 0.44 m, gầm 35 mm, nóc 210 mm, 24 kg |
| Hốc camera | 130 × 130 mm ở tâm, camera cao 115 mm |
| Bánh | 2 × Ø150, dày 35 mm, cách nhau 0.36 m, 1.2 kg; động cơ 3 N·m, tối đa 25 rad/s |
| Bi đỡ | 2 × Ø40 ở x = ±0.19 |
| Khay | 0.52 × 0.52 × 0.015 m, 2.5 kg, mặt khay cao 0.3075 m, gờ 30 mm ở trước/sau/trái |
| Bản lề | dọc thân, cách mép phải khay 20 mm (y = −0.24), cao 0.27 m, chặn 40° |
| Xi lanh | Ø25, 6 bar, chốt đáy (0.12, −0.04, 0.06), chốt đầu cần cách bản lề 0.16 m |

---

## Bước 1. Khung file, sàn, thân tạm

Mở `buoc_1_khung.xml`. File có 4 phần:

```xml
<mujoco model="buoc_1_khung">
  <compiler angle="degree"/>
  <default>
    <default class="visual">
      <geom contype="0" conaffinity="0" group="1" density="0"/>
    </default>
  </default>
  <option timestep="0.004" integrator="implicitfast"/>   <!-- bước 4 ms như báo cáo -->
  <!-- visual, asset: ánh sáng, nền trời, sàn ô vuông -->
  <worldbody>
    <light .../>
    <geom name="floor" type="plane" size="3 3 0.1" material="floor"/>
    <body name="agv" pos="0 0 0">
      <freejoint name="root"/>
      <geom name="chassis" type="box" pos="0 0 0.1225" size="0.25 0.22 0.0875" mass="24"/>
    </body>
  </worldbody>
</mujoco>
```

- Thân từ z = 0.035 (gầm) tới z = 0.21 (nóc), nên tâm z = (0.035 + 0.21)/2 = 0.1225 và nửa chiều cao = 0.0875.
- `freejoint` cho thân chuyển động tự do 6 bậc trên sàn.

**Kiểm tra:** mở viewer, hộp rơi xuống nằm trên sàn (chưa có bánh nên đáy chạm đất).

![](hinh/buoc_1.png)

---

## Bước 2. Thân có hốc camera ở tâm

Camera đọc QR phải nằm ở tâm quay và nhìn xuống sàn. Gầm chỉ cao 35 mm: đặt camera sát gầm thì với góc nhìn 70° nó chỉ thấy 2 × 0.03 × tan35° = **42 mm**, không chứa nổi mã QR 80 mm. Nên ta khoét một hốc vuông 130 mm ở tâm thân, đặt camera lên cao **115 mm** trong hốc, nhìn qua lỗ ở tấm đáy. Khi đó camera thấy 2 × 0.115 × tan35° = **161 mm**, đủ chứa trọn mã kể cả khi robot lệch tâm ô 4 cm.

MuJoCo không khoét lỗ được trên một box, nên thay khối hộp bằng 5 khối ghép lại:

```
nhìn từ trên (phần dưới, z 0.035 → 0.135)        nhìn ngang
 ┌──────────┬────┬──────────┐                      ┌───────────────────────┐ 0.21
 │          │ _l │          │                      │       chassis         │
 │chassis_b ├────┤chassis_f │                      ├───────┬───────┬───────┤ 0.135
 │          │hốc │          │                      │   _b  │  hốc  │   _f  │
 │          ├────┤          │                      │       │       │       │
 │          │ _r │          │                      └───────┴───────┴───────┘ 0.035
 └──────────┴────┴──────────┘
```

```xml
<geom name="chassis"   type="box" pos="0 0 0.1725"      size="0.25 0.22 0.0375"  mass="10.76"/>
<geom name="chassis_f" type="box" pos="0.1575 0 0.085"  size="0.0925 0.22 0.05"  mass="5.307"/>
<geom name="chassis_b" type="box" pos="-0.1575 0 0.085" size="0.0925 0.22 0.05"  mass="5.307"/>
<geom name="chassis_l" type="box" pos="0 0.1425 0.085"  size="0.065 0.0775 0.05" mass="1.314"/>
<geom name="chassis_r" type="box" pos="0 -0.1425 0.085" size="0.065 0.0775 0.05" mass="1.314"/>
```

Cách ra các số:
- Nóc hốc ở z = 0.115 + 0.02 = 0.135 (chừa 2 cm cho thân camera và đèn).
- `chassis`: z 0.135 → 0.21, nên tâm 0.1725, nửa cao 0.0375.
- Trước/sau: x từ 0.065 (nửa hốc) tới 0.25, nên tâm 0.1575, nửa dài 0.0925.
- Trái/phải: y từ 0.065 tới 0.22, nên tâm 0.1425, nửa rộng 0.0775.
- Khối lượng 24 kg chia theo thể tích từng khối.

**Kiểm tra:** xoay camera nhìn từ dưới lên sẽ thấy lỗ vuông ở tâm gầm.

![](hinh/buoc_2.png)

---

## Bước 3. Bánh chủ động, bi đỡ, động cơ

Thêm vào trong body `agv`:

```xml
<geom name="caster_f" type="sphere" pos="0.19 0 0.02"  size="0.02" condim="1" priority="1" mass="0.1"/>
<geom name="caster_b" type="sphere" pos="-0.19 0 0.02" size="0.02" condim="1" priority="1" mass="0.1"/>
<body name="wheel_l" pos="0 0.18 0.075">
  <joint name="wheel_l" type="hinge" axis="0 1 0" damping="0.05"/>
  <geom type="cylinder" size="0.075 0.0175" zaxis="0 1 0" mass="1.2" friction="1.2 0.01 0.001"/>
</body>
<body name="wheel_r" pos="0 -0.18 0.075"> ... giống bánh trái ... </body>
```

Thêm sau `</worldbody>`:

```xml
<actuator>
  <velocity name="wheel_l" joint="wheel_l" kv="10" ctrlrange="-25 25" forcerange="-3 3"/>
  <velocity name="wheel_r" joint="wheel_r" kv="10" ctrlrange="-25 25" forcerange="-3 3"/>
</actuator>
```

- Bánh Ø150, nên tâm bánh cao z = r = 0.075. Bánh cách nhau 0.36 m, nên y = ±0.18.
- Cylinder mặc định nằm dọc trục z; `zaxis="0 1 0"` xoay nó nằm ngang theo trục y để thành bánh xe.
- Bi đỡ là **quả cầu không ma sát**. Phải có `priority="1"`: khi hai geom chạm nhau, MuJoCo lấy `condim` lớn hơn của hai cái, mà sàn có `condim=3`. Thiếu `priority`, bi đỡ vẫn bị ma sát và hãm xe như phanh.
- Động cơ `velocity`: lệnh là vận tốc góc bánh (rad/s). 25 rad/s × 0.075 m = 1.9 m/s. Mô-men giới hạn 3 N·m như mục 3.2 báo cáo (cần 1.24 N·m).

**Kiểm tra:** Control → kéo cả `wheel_l`, `wheel_r` lên +10: xe chạy thẳng. Kéo một bánh +10, bánh kia −10: xe quay tại chỗ.

![](hinh/buoc_3.png)

---

## Bước 4. Khay lật và bản lề

```xml
<geom class="visual" type="box" pos="0.21 -0.24 0.24"  size="0.015 0.025 0.04"/>   <!-- 2 gối bản lề -->
<geom class="visual" type="box" pos="-0.21 -0.24 0.24" size="0.015 0.025 0.04"/>
<body name="tray" pos="0 -0.24 0.27">
  <joint name="tilt" type="hinge" axis="1 0 0" range="0 40" damping="2"/>
  <geom class="visual" type="cylinder" fromto="-0.23 0 0 0.23 0 0" size="0.012"/>   <!-- trục bản lề -->
  <geom name="tray"  type="box" pos="0 0.24 0.03"       size="0.26 0.26 0.0075" mass="2.5" friction="0.5 0.005 0.0001"/>
  <geom name="lip_f" type="box" pos="0.252 0.24 0.0525"  size="0.008 0.26 0.015" mass="0.1"/>
  <geom name="lip_b" type="box" pos="-0.252 0.24 0.0525" size="0.008 0.26 0.015" mass="0.1"/>
  <geom name="lip_l" type="box" pos="0 0.492 0.0525"     size="0.26 0.008 0.015" mass="0.1"/>
</body>
```

- Khung toạ độ của body `tray` đặt **ngay tại bản lề**: y = −0.26 + 0.02 = −0.24, z = 0.27. Mọi geom trong khay tính từ bản lề, nên tâm tấm khay ở y = +0.24 (về bên trái).
- Quay quanh +x với góc dương thì mép trái nâng lên, tức khay đổ sang **phải**. `range="0 40"` là chặn cơ khí 40°.
- Mặt khay cao 0.27 + 0.03 + 0.0075 = 0.3075 m. Gờ cao 30 mm ở trước, sau, trái; mép phải để trống cho kiện trượt ra.
- Ma sát khay 0.5: góc trượt arctan(0.5) = 26.6° nhỏ hơn 40°, nên kiện tự trượt ra khi lật.
- Khay là body con của `agv`. MuJoCo tự bỏ va chạm giữa body cha và body con, nên khay không kẹt vào thân.

**Kiểm tra:** chọn khay, Ctrl + chuột phải kéo mép trái lên: khay lật quanh mép phải và dừng ở 40°.

![](hinh/buoc_4.png)

---

## Bước 5. Xi lanh khí nén (cơ cấu kín)

Cơ cấu gồm: thân xi lanh quay quanh chốt đáy trên khung, cần trượt trong thân, đầu cần nối vào khay. Đó là một vòng kín (khung → xi lanh → cần → khay → bản lề → khung). MuJoCo chỉ dựng được cây, nên ta dựng nhánh xi lanh → cần, rồi "hàn" đầu cần vào khay bằng `<connect>`.

### 5.1 Tính số

Chạy:

```bash
python docs/huong_dan_ve_robot/tinh_xi_lanh.py
```

```
bản lề           y = -0.240, z = 0.27
chốt đầu cần     khay ngang A0 = (-0.0800, 0.2775); khay lật 40° A1 = (-0.1223, 0.3786)
xi lanh          dài 0.2211 m, nghiêng euler = 10.42°, hành trình 107.9 mm
trong MJCF       cyl_barrel euler="10.42 0 0"; thân fromto 0 -> 0.1911; cyl_rod pos z = 0.09326; cần dài 0.1279; range 0 0.1129
lực đẩy          295 N ở 6 bar (area = 0.00049087 m²)
```

Ý tưởng, trong mặt phẳng (y, z):
- Chốt đáy P = (−0.04, 0.06) trên khung. Chốt đầu cần A nằm dưới khay, cách bản lề 0.16 m.
- Khi khay ngang, A = A0; khi lật 40°, A = A1.
- Xi lanh dài |A0 − P| = 0.221 m. Hành trình = |A1 − P| − |A0 − P| = 108 mm.
- Xi lanh nghiêng một góc sao cho trục của nó chĩa từ P tới A0: 10.42°.

Xi lanh đặt ở **x = 0.12** (lệch lên trước) chứ không ở x = 0, vì ở x = 0 nó chắn tầm nhìn của camera trong hốc. Bản lề chạy dọc thân nên xi lanh đặt ở đâu dọc trục x cũng lật được khay.

### 5.2 XML

Trong body `agv`:

```xml
<body name="cyl_barrel" pos="0.12 -0.04 0.06" euler="10.42 0 0">
  <joint name="cyl_base" type="hinge" axis="1 0 0" range="-60 60"/>
  <geom class="visual" type="cylinder" fromto="0 0 0 0 0 0.1911" size="0.0185" mass="0.5" density="1000"/>
  <body name="cyl_rod" pos="0 0 0.09326">
    <joint name="cyl" type="slide" axis="0 0 1" range="0 0.1129" armature="0.05" damping="400"/>
    <geom class="visual" type="cylinder" fromto="0 0 0 0 0 0.1279" size="0.006" mass="0.15" density="1000"/>
    <site name="rod_tip" pos="0 0 0.1279" size="0.008"/>
  </body>
</body>
```

Trong body `tray`, thêm tai nối:

```xml
<geom class="visual" type="box" pos="0.12 0.16 0.0075" size="0.02 0.02 0.015"/>
```

Sau `</worldbody>`:

```xml
<equality>
  <connect name="cyl_to_tray" body1="cyl_rod" body2="tray" anchor="0 0 0.1279"/>
</equality>
```

Trong `<actuator>`:

```xml
<cylinder name="cyl" joint="cyl" area="0.00049087" timeconst="0.08" ctrlrange="0 600000"/>
```

Giải thích:
- Body xi lanh và body cần có khớp nên phải có khối lượng. Geom class `visual` có `density=0`, nên ở đây ghi `mass` riêng.
- Đầu cần ở `cyl_rod` + 0.1279 = 0.09326 + 0.1279 = 0.2211 = đúng chiều dài xi lanh. Nghĩa là lúc đầu đầu cần trùng chốt dưới khay, ràng buộc thoả mãn ngay.
- `cylinder` là actuator khí nén có sẵn của MuJoCo: lệnh là áp suất (Pa), lực = diện tích × áp. 6 bar × π·0.025²/4 = 295 N. `timeconst` 0.08 s là trễ nạp khí.
- Xi lanh tác động đơn: lệnh về 0 là xả khí, khay tự hạ nhờ trọng lượng. `damping="400"` trên cần đóng vai van tiết lưu, giới hạn tốc độ.

**Kiểm tra:** Control → kéo `cyl` lên 600000: khay lật tới 40° sau khoảng 0.33 s. Kéo về 0: khay hạ về ngang sau khoảng 1.6 s.

![](hinh/buoc_5.png)

---

## Bước 6. Cản va, tiếp điểm sạc, đèn, bình khí

```xml
<geom name="bumper_f" type="box" pos="0.258 0 0.085"  size="0.012 0.21 0.035" density="0"/>
<geom name="bumper_b" type="box" pos="-0.258 0 0.085" size="0.012 0.21 0.035" density="0"/>
<geom class="visual" type="box" pos="0.266 0.08 0.042"  size="0.004 0.02 0.006"/>        <!-- tiếp điểm sạc -->
<geom class="visual" type="box" pos="0.266 -0.08 0.042" size="0.004 0.02 0.006"/>
<geom class="visual" type="box" pos="0 0.222 0.18"  size="0.19 0.003 0.008"/>            <!-- dải đèn -->
<geom class="visual" type="box" pos="0 -0.222 0.18" size="0.19 0.003 0.008"/>
<geom class="visual" type="cylinder" fromto="-0.26 -0.14 0.165 -0.28 -0.14 0.165" size="0.016"/>   <!-- dừng khẩn -->
<geom class="visual" type="cylinder" fromto="-0.21 0.12 0.1 -0.05 0.12 0.1" size="0.032"/>         <!-- bình khí 0.5 l -->
<geom class="visual" type="box" pos="-0.15 -0.13 0.09" size="0.05 0.04 0.04"/>                    <!-- máy nén -->
```

- Cản va **có va chạm** (không dùng class `visual`) để công tắc cản va ở bước 7 cảm nhận được. `density="0"` để không cộng thêm khối lượng.
- Còn lại chỉ để nhìn, đúng vị trí đề xuất trong báo cáo.

![](hinh/buoc_6.png)

---

## Bước 7. Cảm biến

Mỗi cảm biến thật trong bảng 4.1 của báo cáo được mô phỏng bằng một loại cảm biến có sẵn của MuJoCo:

| Báo cáo | SL | Vị trí (mm) | Trong MuJoCo |
|---|---|---|---|
| Camera QR OV9281 + đèn LED vòng | 1 | (0, 0, 115) trong hốc | `<camera>` nhìn xuống, `fovy="70"` |
| IMU BNO085 | 1 | (0, 0, 147) ngay trên hốc | `gyro` + `accelerometer` trên site `imu` |
| Encoder bánh | 2 | trong động cơ | `jointpos` của `wheel_l`, `wheel_r` |
| ToF 8×8 VL53L5CX | 2 | (±267, 0, 140), chúc 5° | `rangefinder` |
| ToF VL6180X hụt sàn | 4 | (±215, ±190, 26) | `rangefinder` nhìn xuống |
| ToF VL53L0X có kiện | 2 | gờ trái khay, x = ±130 | `rangefinder` gắn trên khay, chiếu sang phải |
| Công tắc từ trên xi lanh | 2 | thân xi lanh | `jointpos` của cần `cyl` |
| Công tắc khay hạ hết | 1 | cột trên nắp | `jointpos` của `tilt` (góc < 1° là đóng) |
| Cảm biến áp | 1 | trên bình khí | `actuatorfrc` của xi lanh (áp = lực / diện tích) |
| Công tắc cản va | 2 | sau cản va | `touch` trên site ôm cản va |

18 cảm biến thật thành 1 camera + 17 mục `<sensor>`: IMU cần 2 mục (gyro, accelerometer), còn 2 công tắc từ chung 1 mục (vị trí cần).

Một số điểm cần biết:
- **Rangefinder** bắn tia theo trục **+z của site**, nên dùng `zaxis` để chỉ hướng tia. Ví dụ ToF trước chúc 5°: `zaxis="0.99619 0 -0.087156"` (cos 5°, 0, −sin 5°). Tia tự bỏ qua geom của chính body chứa site. Không chạm gì thì trả về −1.
- **Camera** MuJoCo nhìn theo **−z** của nó, nên `xyaxes="1 0 0 0 1 0"` là nhìn thẳng xuống. Trong ảnh, mép trên là bên trái robot, chiều tiến hướng sang phải.
- **Touch** cộng lực của mọi tiếp xúc nằm trong vùng site, nên site cản va là một box ôm sát cản va.

Trong body `agv`, ví dụ:

```xml
<camera name="qr_cam" pos="0 0 0.115" xyaxes="1 0 0 0 1 0" fovy="70"/>
<site name="imu"   pos="0 0 0.147" size="0.01"/>
<site name="tof_f" pos="0.267 0 0.14" zaxis="0.99619 0 -0.087156" size="0.008"/>
<site name="cliff_fl" pos="0.215 0.19 0.026" zaxis="0 0 -1" size="0.006"/>
<site name="bumper_f" type="box" pos="0.262 0 0.085" size="0.012 0.212 0.037" rgba="1 0 0 0.15"/>
```

Trong body `tray`:

```xml
<site name="parcel_f" pos="0.13 0.479 0.0525" zaxis="0 -1 0" size="0.006"/>
```

Sau `</actuator>`:

```xml
<sensor>
  <jointpos name="enc_l" joint="wheel_l"/>
  <gyro name="gyro" site="imu"/>
  <rangefinder name="tof_f" site="tof_f"/>
  <rangefinder name="cliff_fl" site="cliff_fl"/>
  <rangefinder name="parcel_f" site="parcel_f"/>
  <touch name="bumper_f" site="bumper_f"/>
  <actuatorfrc name="cyl_force" actuator="cyl"/>
  ...
</sensor>
```

Đầy đủ 17 cảm biến xem trong `buoc_7_cam_bien.xml`.

**Kiểm tra:** in toàn bộ số đo:

```bash
python -c "import mujoco as m; M=m.MjModel.from_xml_path('docs/huong_dan_ve_robot/buoc_7_cam_bien.xml'); D=m.MjData(M); m.mj_step(M,D,250); [print(M.sensor(i).name, D.sensor(i).data.round(3)) for i in range(M.nsensor)]"
```

Đúng thì: hụt sàn khoảng 0.025 m, ToF trước/sau khoảng 1.6 m (tia chạm sàn: 0.14 / sin 5°), có kiện −1 (khay trống).

![](hinh/buoc_7.png)

---

## Bước 8. Chạy thử: đọc mã QR, chở kiện, lật khay

`agv_tu_ve.xml` là robot ở bước 7 bỏ sàn đi. `buoc_8_thu.xml` include file đó, thêm sàn lưới 0.8 m có mã QR 80 mm ở tâm mỗi ô và một kiện 5 kg trên khay.

```bash
python docs/huong_dan_ve_robot/thu_robot.py
```

Script dùng luôn bộ điều khiển của repo (`controller/agv.py`) và bộ đọc mã (`sim/qr.py`): đọc mã ở ô (0, 0) → chạy tới ô (0.8, 0) → đọc mã → lật khay → hạ khay. Kết quả (`--headless`):

```
[đứng ở ô (0, 0), có kiện] t = 0.5 s
   hụt sàn  [25, 25, 25, 25] mm | ToF trước 1.59 m | có kiện 0.14 / 0.14 m | khay -0.1° | áp 0.0 bar
   QR ô (0.0, 0.0): robot lệch tâm ô (+0.0, -0.0) mm -> vị trí (0.000, 0.000), hướng -0.0°  | thật (-0.000, 0.000), 0.0°
[tới ô (0.8, 0)] t = 2.5 s
   ...
   QR ô (0.8, 0.0): robot lệch tâm ô (+20.0, +1.5) mm -> vị trí (0.780, -0.002), hướng 0.1°  | thật (0.781, -0.002), 0.1°
[lật khay] t = 3.4 s
   ... có kiện 0.66 / 0.66 m | khay 40.1° | áp 6.0 bar
[hạ khay] t = 5.0 s
   ... có kiện -1.00 / -1.00 m | khay 0.9° | áp 0.0 bar
Kiện nằm ở (0.78, -0.40): đã đổ sang phải robot
```

Camera đọc mã ra đúng vị trí robot (sai dưới 1 mm). Robot dừng cách tâm ô 2 cm vì bộ điều khiển cho phép sai 2 cm.

Cách bộ đọc mã làm việc (`sim/qr.py`):
1. Render ảnh 128 × 128 từ `qr_cam`, tìm vùng tối (mã QR).
2. Nếu vùng tối chạm mép ảnh thì chưa thấy trọn mã, bỏ qua lần đọc.
3. Tâm vùng tối lệch khỏi tâm ảnh bao nhiêu pixel × 1.26 mm/pixel = robot lệch khỏi tâm ô bấy nhiêu.
4. Hướng các cạnh của mã cho góc quay của robot (theo modulo 90°; phần còn lại lấy từ IMU).

![](hinh/buoc_8.png)

---

## C. Repo sinh robot tự động thế nào

Trong repo không ai viết `models/robot/robot.xml` bằng tay. File đó **sinh ra** từ thông số:

```
config/robot.yaml  ──(python tools/gen_robot.py)──>  models/robot/robot.xml
```

`tools/gen_robot.py` làm đúng 7 bước ở trên, chỉ khác là tính số từ `robot.yaml` thay vì ghi tay:

| Bước | Trong `gen_robot.py` | Thông số trong `robot.yaml` |
|---|---|---|
| 2 | `blocks = [...]`: 5 khối thân quanh hốc | `chassis`, `sensors.qr_cam_z`, `sensors.qr_well` |
| 3 | vòng `for side in ("l", "r")` | `wheels`, `casters` |
| 4 | body `tray` | `tray` |
| 5 | `anchor_world()`, `length`, `stroke`, `alpha` | `cylinder` |
| 6–7 | các dòng `geom class="visual"`, `site`, `<sensor>` | `sensors` |

**Muốn sửa robot (ví dụ đổi chiều cao camera):**

1. Sửa `config/robot.yaml`, ví dụ `qr_cam_z: 0.12`.
2. Sinh lại robot:

```bash
python tools/gen_robot.py
```

3. Kiểm tra camera còn đọc được mã:

```bash
python tools/check_qr_cam.py
```

4. Xem robot:

```bash
python tools/view_robot.py --view
```

5. Xuất lại ảnh cho báo cáo:

```bash
python tools/view_robot.py
```

```bash
python tools/exploded_robot.py
```

6. Chạy thử cả chu trình:

```bash
python tools/test_agv.py --view
```

```bash
python tools/test_fleet.py --view
```

Đừng sửa `models/robot/robot.xml` bằng tay: lần sau chạy `gen_robot.py` là mất.

---

## D. Lỗi hay gặp

| Hiện tượng | Nguyên nhân, cách sửa |
|---|---|
| Xe gần như không chạy dù động cơ đã hết lực | Bi đỡ bị ma sát. Thêm `priority="1"` cho bi đỡ (bước 3) |
| `mass and inertia of moving bodies must be larger than mjMINVAL` | Body có khớp nhưng mọi geom đều `density=0`. Cho một geom `mass` riêng (bước 5) |
| Khay vượt quá 40°, đầu cần tách khỏi khay | Ràng buộc `connect` quá mềm. Thêm `solref="0.008 1"` vào `<connect>` |
| Kiện bị hất bay khi lật | Lật quá nhanh. Tăng `damping` của khớp `cyl` |
| Camera QR chỉ thấy toàn màu đen hoặc xám | Camera quá sát sàn (vùng nhìn nhỏ hơn mã), hoặc mặt cắt gần `znear` lớn hơn khoảng cách tới sàn. Thêm `<visual><map znear="0.001"/></visual>` |
| Rangefinder luôn ra −1 | `zaxis` chỉ sai hướng, hoặc tia không chạm gì trong tầm |
| Không thấy site / tia cảm biến | Panel trái → Group enable → bật site group; Rendering → bật Range finder |
| Chạy script báo lỗi OpenGL trên máy không màn hình | Thêm `MUJOCO_GL=egl` trước lệnh |
