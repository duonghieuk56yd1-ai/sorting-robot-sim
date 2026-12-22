#!/usr/bin/env python3
"""Sinh models/robot/robot.xml (AGV phân loại) từ config/robot.yaml.

Cấu tạo:
  thân (gốc, freejoint)
   ├─ bánh trái / phải       hinge trục y, actuator vận tốc   -> dẫn động vi sai, quay tại chỗ
   ├─ 2 bi đỡ trước / sau     cầu không ma sát
   ├─ khay                    hinge trục x ở MÉP PHẢI           -> chỉ lật sang phải
   └─ 2 thân xi lanh điện     hinge trục x ở chốt đáy, x = cylinder.xs (đầu / đuôi): cyl_barrel, cyl_barrel2
       └─ cần xi lanh         slide dọc thân xi lanh, actuator vận tốc (cyl, cyl2): + đẩy ra lật khay, - rút về hạ khay
            đầu cần nối với khay bằng ràng buộc connect -> cơ cấu tay quay - con trượt khép kín
Chạy:  python3 tools/gen_robot.py
"""
import math
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]

CHARCOAL = "0.17 0.17 0.19 1"
STEEL = "0.62 0.64 0.67 1"
WHITE = "0.93 0.93 0.94 1"
RED = "0.62 0.07 0.09 1"
RUBBER = "0.08 0.08 0.09 1"
SENSOR = "0.12 0.45 0.85 1"
COPPER = "0.80 0.50 0.20 1"


def f(*v):
    return " ".join(f"{x:.5g}" for x in v)


def build(cfg):
    ch, wh, cs, tr, cy = cfg["chassis"], cfg["wheels"], cfg["casters"], cfg["tray"], cfg["cylinder"]
    se = cfg["sensors"]
    L, W = ch["length"], ch["width"]
    zc = (ch["bottom"] + ch["top"]) / 2
    hz = (ch["top"] - ch["bottom"]) / 2
    r, tw = wh["radius"], wh["track"] / 2
    pz = tr["pivot_z"]
    s, t = tr["size"], tr["thickness"]
    plate_z = 0.03                                     # tâm tấm khay cao hơn trục bản lề

    # bản lề ở mép phải khay; khay nằm về phía trái của trục bản lề
    yh = -s / 2 + tr["hinge_inset"]
    # xi lanh: chốt đáy P0 trên khung, chốt đầu cần A dưới khay (khung khay, gốc ở trục bản lề)
    p0 = (0.0, cy["base"][1], cy["base"][2])          # x lấy theo cy["xs"] (2 xi lanh đầu / đuôi)
    anchor_local = (0.0, cy["anchor_from_hinge"], plate_z - t / 2 - 0.015)

    def anchor_world(theta):
        y_, z_ = anchor_local[1], anchor_local[2]
        return (yh + y_ * math.cos(theta) - z_ * math.sin(theta), pz + y_ * math.sin(theta) + z_ * math.cos(theta))

    ay, az = anchor_world(0.0)
    vy, vz = ay - p0[1], az - p0[2]
    length = math.hypot(vy, vz)                        # chiều dài xi lanh khi khay nằm ngang (cần rút hết)
    ty, tz = anchor_world(math.radians(tr["max_tilt_deg"]))
    stroke = math.hypot(ty - p0[1], tz - p0[2]) - length   # hành trình cần để lật tới góc tối đa
    alpha = -math.degrees(math.atan2(vy, vz))          # quay quanh x để trục z thân xi lanh hướng về A
    rod_len = stroke + 0.02
    rod0 = length - rod_len                            # chỗ cần thò ra khỏi thân xi lanh
    barrel = length - 0.03
    assert rod0 > 0.03, "xi lanh quá ngắn so với hành trình cần"
    tube_r, rod_r = 0.016, 0.008                       # xi lanh điện: ống ngoài Ø32, cần Ø16 (giống tools/cad_robot.py)

    ts = tr["mass"]
    xml = f"""<!-- SINH TỰ ĐỘNG bởi tools/gen_robot.py từ config/robot.yaml. Đừng sửa tay. -->
<mujoco model="agv">
  <compiler angle="degree"/>
  <default>
    <default class="visual">
      <geom contype="0" conaffinity="0" group="1" density="0"/>
    </default>
  </default>
  <worldbody>
    <body name="agv" pos="0 0 0">
      <freejoint name="root"/>
      <!-- thân: khung + nắp + cản va đỏ trước/sau + dải đèn trạng thái -->
      <geom name="chassis" type="box" pos="0 0 {zc:.4g}" size="{f(L / 2, W / 2, hz)}" rgba="{CHARCOAL}" mass="{ch['mass']}"/>
      <geom class="visual" type="box" pos="0 0 {ch['top'] + 0.004:.4g}" size="{f(L / 2 - 0.02, W / 2 - 0.02, 0.004)}" rgba="0.24 0.24 0.27 1"/>
      <geom class="visual" type="box" pos="{L / 2 + 0.008:.4g} 0 {ch['bottom'] + 0.05:.4g}" size="{f(0.012, W / 2 - 0.01, 0.035)}" rgba="{RED}"/>
      <geom class="visual" type="box" pos="{-L / 2 - 0.008:.4g} 0 {ch['bottom'] + 0.05:.4g}" size="{f(0.012, W / 2 - 0.01, 0.035)}" rgba="{RED}"/>
      <geom class="visual" type="box" pos="0 {W / 2 + 0.002:.4g} {ch['top'] - 0.03:.4g}" size="{f(L / 2 - 0.06, 0.003, 0.008)}" rgba="0.2 0.9 0.4 1"/>
      <geom class="visual" type="box" pos="0 {-W / 2 - 0.002:.4g} {ch['top'] - 0.03:.4g}" size="{f(L / 2 - 0.06, 0.003, 0.008)}" rgba="0.2 0.9 0.4 1"/>
      <!-- bi đỡ: cầu không ma sát (condim 1, priority để bỏ qua ma sát sàn) -->
      <geom name="caster_f" type="sphere" pos="{cs['x']} 0 {cs['radius']}" size="{cs['radius']}" condim="1" priority="1" rgba="{STEEL}" mass="0.1"/>
      <geom name="caster_b" type="sphere" pos="{-cs['x']} 0 {cs['radius']}" size="{cs['radius']}" condim="1" priority="1" rgba="{STEEL}" mass="0.1"/>
      <!-- cảm biến (màu xanh dương cho dễ nhận); vị trí và lý do bố trí: config/robot.yaml mục sensors -->
      <!-- camera đọc QR ở tâm gầm, giữa 2 bánh, có đèn LED vòng; IMU ở tâm thân, trên trục bánh -->
      <geom class="visual" type="cylinder" pos="0 0 {ch['bottom'] - 0.001:.4g}" size="0.045 0.002" rgba="0.95 0.93 0.75 1"/>
      <geom class="visual" type="cylinder" pos="0 0 {ch['bottom'] - 0.004:.4g}" size="0.022 0.003" rgba="{SENSOR}"/>
      <geom class="visual" type="box" pos="0 0 {ch['bottom'] + 0.03:.4g}" size="0.02 0.015 0.006" rgba="{SENSOR}"/>
      <site name="imu" pos="0 0 {ch['bottom'] + 0.03:.4g}" size="0.01"/>
      <camera name="qr_cam" pos="0 0 {ch['bottom'] - 0.005:.4g}" xyaxes="1 0 0 0 1 0" fovy="70"/>
"""
    # ToF nhiều vùng trước / sau (robot chạy lùi ra khỏi gầm máng và dock), đặt trên cản va, chúc xuống 5°
    for name, sx in (("tof_f", 1), ("tof_b", -1)):
        xml += f"""      <geom class="visual" type="box" pos="{sx * (L / 2 + 0.008):.4g} 0 {se['tof_z']}" size="0.008 0.03 0.012" rgba="{SENSOR}"/>
      <site name="{name}" pos="{sx * (L / 2 + 0.017):.4g} 0 {se['tof_z']}" zaxis="{f(sx * math.cos(math.radians(5)), 0, -math.sin(math.radians(5)))}" size="0.008"/>
"""
    # cảm biến hụt sàn ở 4 góc gầm, nhìn thẳng xuống: phát hiện mép lỗ thả trước khi bánh / bi đỡ tới
    for name, sx, sy in (("cliff_fl", 1, 1), ("cliff_fr", 1, -1), ("cliff_bl", -1, 1), ("cliff_br", -1, -1)):
        cx, cyy = sx * se["cliff_x"], sy * se["cliff_y"]
        xml += f"""      <geom class="visual" type="box" pos="{cx:.4g} {cyy:.4g} {ch['bottom'] - 0.004:.4g}" size="0.012 0.01 0.004" rgba="{SENSOR}"/>
      <site name="{name}" pos="{cx:.4g} {cyy:.4g} {ch['bottom'] - 0.009:.4g}" zaxis="0 0 -1" size="0.006"/>
"""
    xml += f"""      <!-- tiếp điểm sạc phía trước dưới cản va, nút dừng khẩn ở mặt sau -->
      <geom class="visual" type="box" pos="{L / 2 + 0.016:.4g} 0.08 {ch['bottom'] + 0.007:.4g}" size="0.004 0.02 0.006" rgba="{COPPER}"/>
      <geom class="visual" type="box" pos="{L / 2 + 0.016:.4g} -0.08 {ch['bottom'] + 0.007:.4g}" size="0.004 0.02 0.006" rgba="{COPPER}"/>
      <geom class="visual" type="cylinder" fromto="{f(-L / 2, -0.14, 0.165, -L / 2 - 0.01, -0.14, 0.165)}" size="0.022" rgba="0.95 0.78 0.1 1"/>
      <geom class="visual" type="cylinder" fromto="{f(-L / 2 - 0.01, -0.14, 0.165, -L / 2 - 0.03, -0.14, 0.165)}" size="0.016" rgba="0.85 0.08 0.08 1"/>
      <!-- hộp pin 21700 7S4P ở giữa thân, tấm mạch trên nắp hộp -->
      <geom class="visual" type="box" pos="0 0 0.0687" size="0.14 0.117 0.0167" rgba="0.3 0.32 0.36 1"/>
      <!-- công tắc khay hạ hết: trên nắp thân, dưới mép trái khay -->
      <geom class="visual" type="box" pos="0 {s / 2 - 0.08:.4g} {ch['top'] + 0.04:.4g}" size="0.01 0.008 0.04" rgba="{SENSOR}"/>
"""
    for side, sy in (("l", 1), ("r", -1)):
        xml += f"""      <body name="wheel_{side}" pos="0 {sy * tw:.4g} {r}">
        <joint name="wheel_{side}" type="hinge" axis="0 1 0" damping="0.05"/>
        <geom type="cylinder" size="{r} {wh['width'] / 2}" zaxis="0 1 0" rgba="{RUBBER}" mass="{wh['mass']}" friction="1.2 0.01 0.001"/>
        <geom class="visual" type="cylinder" size="{r * 0.55:.4g} {wh['width'] / 2 + 0.002:.4g}" zaxis="0 1 0" rgba="{RED}"/>
      </body>
"""
    ly = s - tr["hinge_inset"] - 0.016                 # mặt trong gờ trái (khung khay)
    pz_s = plate_z + t / 2 + 0.015                     # 1.5 cm trên mặt khay: thấy cả kiện dẹt
    parcel = "".join(f"""        <geom class="visual" type="box" pos="{f(px, ly, pz_s)}" size="0.012 0.004 0.008" rgba="{SENSOR}"/>
        <site name="{n}" pos="{f(px, ly - 0.005, pz_s)}" zaxis="0 -1 0" size="0.006"/>
""" for n, px in (("parcel_f", se["parcel_x"]), ("parcel_b", -se["parcel_x"])))
    xml += f"""      <!-- khay lật 1 phía: bản lề dọc thân ở mép phải, 2 gối đỡ bản lề trước / sau -->
      <geom class="visual" type="box" pos="{s / 2 - 0.05:.4g} {yh:.4g} {(ch['top'] + pz) / 2:.4g}" size="{f(0.015, 0.025, (pz - ch['top']) / 2 + 0.01)}" rgba="{STEEL}"/>
      <geom class="visual" type="box" pos="{-s / 2 + 0.05:.4g} {yh:.4g} {(ch['top'] + pz) / 2:.4g}" size="{f(0.015, 0.025, (pz - ch['top']) / 2 + 0.01)}" rgba="{STEEL}"/>
      <body name="tray" pos="0 {yh:.4g} {pz}">
        <joint name="tilt" type="hinge" axis="1 0 0" range="0 {tr['max_tilt_deg']}" damping="2"/>
        <geom class="visual" type="cylinder" fromto="{f(-s / 2 + 0.03, 0, 0, s / 2 - 0.03, 0, 0)}" size="0.012" rgba="{STEEL}"/>
        <geom name="tray" type="box" pos="0 {s / 2 - tr['hinge_inset']:.4g} {plate_z}" size="{f(s / 2, s / 2, t / 2)}" rgba="{WHITE}" mass="{ts}" friction="0.5 0.005 0.0001" priority="1"/>
        <geom name="lip_f" type="box" pos="{s / 2 - 0.008:.4g} {s / 2 - tr['hinge_inset']:.4g} {plate_z + t / 2 + tr['lip'] / 2:.4g}" size="{f(0.008, s / 2, tr['lip'] / 2)}" rgba="{RED}" mass="0.1"/>
        <geom name="lip_b" type="box" pos="{-s / 2 + 0.008:.4g} {s / 2 - tr['hinge_inset']:.4g} {plate_z + t / 2 + tr['lip'] / 2:.4g}" size="{f(0.008, s / 2, tr['lip'] / 2)}" rgba="{RED}" mass="0.1"/>
        <geom name="lip_l" type="box" pos="0 {s - tr['hinge_inset'] - 0.008:.4g} {plate_z + t / 2 + tr['lip'] / 2:.4g}" size="{f(s / 2, 0.008, tr['lip'] / 2)}" rgba="{RED}" mass="0.1"/>
        <geom class="visual" type="box" pos="{f(*anchor_local)}" size="0.02 0.02 0.015" rgba="{STEEL}"/>
        <!-- 2 cảm biến có kiện: mặt trong gờ trái, chiếu ngang khay sang mép phải -->
{parcel}      </body>
      <!-- 2 xi lanh điện 24 V đầu / đuôi: thân quay quanh chốt đáy, cần trượt ra; đầu cần nối khay (equality connect) -->
"""
    for k, xa in enumerate(cy["xs"]):
        sfx = "" if k == 0 else str(k + 1)
        so = 1 if xa > 0 else -1                       # động cơ xi lanh lệch ra phía ngoài
        xml += f"""      <body name="cyl_barrel{sfx}" pos="{f(xa, p0[1], p0[2])}" euler="{alpha:.4g} 0 0">
        <joint name="cyl_base{sfx}" type="hinge" axis="1 0 0" range="-60 60"/>
        <geom class="visual" type="cylinder" fromto="0 0 0.03 0 0 {barrel:.4g}" size="{tube_r}" rgba="0.80 0.82 0.85 1" mass="1.2" density="1000"/>
        <geom class="visual" type="box" pos="{so * 0.022:.4g} 0 0.039" size="0.034 0.019 0.025" rgba="0.80 0.82 0.85 1"/>
        <geom class="visual" type="cylinder" fromto="{f(so * 0.038, 0, 0.045, so * 0.038, 0, 0.135)}" size="0.018" rgba="0.18 0.18 0.2 1"/>
        <geom class="visual" type="box" size="0.0075 0.01 0.02" rgba="{STEEL}"/>
        <body name="cyl_rod{sfx}" pos="0 0 {rod0:.4g}">
          <joint name="cyl{sfx}" type="slide" axis="0 0 1" range="0 {stroke + 0.005:.4g}" armature="0.05" damping="20"/>
          <geom class="visual" type="cylinder" fromto="0 0 0 0 0 {rod_len:.4g}" size="{rod_r}" rgba="0.88 0.89 0.9 1" mass="0.3" density="1000"/>
          <site name="rod_tip{sfx}" pos="0 0 {rod_len:.4g}" size="0.008"/>
        </body>
      </body>
"""
    eq = "".join(f"""    <connect name="cyl_to_tray{'' if k == 0 else k + 1}" body1="cyl_rod{'' if k == 0 else k + 1}" body2="tray" anchor="0 0 {rod_len:.4g}"/>
""" for k in range(len(cy["xs"])))
    act = "".join(f"""    <velocity name="cyl{'' if k == 0 else k + 1}" joint="cyl{'' if k == 0 else k + 1}" kv="20000" ctrlrange="{-cy['speed']} {cy['speed']}" forcerange="{-cy['force']} {cy['force']}"/>
""" for k in range(len(cy["xs"])))
    sen = "".join(f"""    <jointpos name="cyl{'' if k == 0 else k + 1}_pos" joint="cyl{'' if k == 0 else k + 1}"/>
""" for k in range(len(cy["xs"])))
    xml += f"""    </body>
  </worldbody>
  <equality>
{eq}  </equality>
  <actuator>
    <velocity name="wheel_l" joint="wheel_l" kv="10" ctrlrange="{-wh['max_speed']} {wh['max_speed']}" forcerange="{-wh['torque']} {wh['torque']}"/>
    <velocity name="wheel_r" joint="wheel_r" kv="10" ctrlrange="{-wh['max_speed']} {wh['max_speed']}" forcerange="{-wh['torque']} {wh['torque']}"/>
    <!-- xi lanh điện (động cơ DC + vít me): ctrl = tốc độ cần (m/s), + đẩy ra lật khay, - rút về hạ khay;
         lực giới hạn ở lực đẩy định mức, chạy tới cuối hành trình thì dừng (công tắc hành trình / chặn cơ khí) -->
{act}  </actuator>
  <sensor>
    <jointpos name="enc_l" joint="wheel_l"/>
    <jointpos name="enc_r" joint="wheel_r"/>
    <jointpos name="tilt" joint="tilt"/>
{sen}    <gyro name="gyro" site="imu"/>
    <accelerometer name="accel" site="imu"/>
    <rangefinder name="tof_f" site="tof_f"/>
    <rangefinder name="tof_b" site="tof_b"/>
    <rangefinder name="cliff_fl" site="cliff_fl"/>
    <rangefinder name="cliff_fr" site="cliff_fr"/>
    <rangefinder name="cliff_bl" site="cliff_bl"/>
    <rangefinder name="cliff_br" site="cliff_br"/>
    <rangefinder name="parcel_f" site="parcel_f"/>
    <rangefinder name="parcel_b" site="parcel_b"/>
  </sensor>
</mujoco>
"""
    info = {"cyl_length": length, "cyl_angle_deg": alpha, "tray_top": pz + plate_z + t / 2, "stroke": stroke,
            "force": cy["force"]}
    return xml, info


def main():
    cfg = yaml.safe_load((ROOT / "config/robot.yaml").read_text(encoding="utf-8"))
    xml, info = build(cfg)
    out = ROOT / "models/robot/robot.xml"
    out.write_text(xml, encoding="utf-8")
    print(f"{out}: {len(cfg['cylinder']['xs'])} xi lanh điện dài {info['cyl_length']:.3f} m khi rút, hành trình "
          f"{info['stroke'] * 1000:.0f} mm, lực {info['force']:.0f} N, {cfg['cylinder']['speed'] * 1000:.0f} mm/s; "
          f"mặt khay cao {info['tray_top']:.3f} m")


if __name__ == "__main__":
    main()
