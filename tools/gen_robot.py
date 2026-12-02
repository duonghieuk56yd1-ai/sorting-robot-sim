#!/usr/bin/env python3
"""Sinh models/robot/robot.xml (AGV phân loại) từ config/robot.yaml.

Cấu tạo:
  thân (gốc, freejoint)
   ├─ bánh trái / phải       hinge trục y, actuator vận tốc   -> dẫn động vi sai, quay tại chỗ
   ├─ 2 bi đỡ trước / sau     cầu không ma sát
   ├─ khay                    hinge trục x ở MÉP PHẢI           -> chỉ lật sang phải
   └─ thân xi lanh            hinge trục x ở chốt đáy
       └─ cần xi lanh         slide dọc thân xi lanh, actuator khí nén (cylinder): cấp khí đẩy lên, xả khí khay tự hạ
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


def f(*v):
    return " ".join(f"{x:.5g}" for x in v)


def build(cfg):
    ch, wh, cs, tr, cy = cfg["chassis"], cfg["wheels"], cfg["casters"], cfg["tray"], cfg["cylinder"]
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
    p0 = (0.0, cy["base"][1], cy["base"][2])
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
    area = math.pi * (cy["bore"] / 2) ** 2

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
      <!-- cảm biến khoảng cách ToF phía trước + camera đọc mã QR dưới gầm -->
      <geom class="visual" type="box" pos="{L / 2 + 0.012:.4g} 0 0.13" size="0.008 0.03 0.015" rgba="0.05 0.05 0.06 1"/>
      <geom class="visual" type="cylinder" pos="0 0 {ch['bottom'] - 0.002:.4g}" size="0.03 0.003" rgba="0.05 0.05 0.06 1"/>
      <site name="imu" pos="0 0 {zc:.4g}" size="0.01"/>
      <site name="tof" pos="{L / 2 + 0.02:.4g} 0 0.13" zaxis="1 0 0" size="0.01"/>
      <camera name="qr_cam" pos="0 0 {ch['bottom'] - 0.005:.4g}" xyaxes="1 0 0 0 1 0" fovy="70"/>
      <!-- bi đỡ: cầu không ma sát (condim 1, priority để bỏ qua ma sát sàn) -->
      <geom name="caster_f" type="sphere" pos="{cs['x']} 0 {cs['radius']}" size="{cs['radius']}" condim="1" priority="1" rgba="{STEEL}" mass="0.1"/>
      <geom name="caster_b" type="sphere" pos="{-cs['x']} 0 {cs['radius']}" size="{cs['radius']}" condim="1" priority="1" rgba="{STEEL}" mass="0.1"/>
"""
    for side, sy in (("l", 1), ("r", -1)):
        xml += f"""      <body name="wheel_{side}" pos="0 {sy * tw:.4g} {r}">
        <joint name="wheel_{side}" type="hinge" axis="0 1 0" damping="0.05"/>
        <geom type="cylinder" size="{r} {wh['width'] / 2}" zaxis="0 1 0" rgba="{RUBBER}" mass="{wh['mass']}" friction="1.2 0.01 0.001"/>
        <geom class="visual" type="cylinder" size="{r * 0.55:.4g} {wh['width'] / 2 + 0.002:.4g}" zaxis="0 1 0" rgba="{RED}"/>
      </body>
"""
    xml += f"""      <!-- khay lật 1 phía: bản lề dọc thân ở mép phải, 2 gối đỡ bản lề trước / sau -->
      <geom class="visual" type="box" pos="{s / 2 - 0.05:.4g} {yh:.4g} {(ch['top'] + pz) / 2:.4g}" size="{f(0.015, 0.025, (pz - ch['top']) / 2 + 0.01)}" rgba="{STEEL}"/>
      <geom class="visual" type="box" pos="{-s / 2 + 0.05:.4g} {yh:.4g} {(ch['top'] + pz) / 2:.4g}" size="{f(0.015, 0.025, (pz - ch['top']) / 2 + 0.01)}" rgba="{STEEL}"/>
      <body name="tray" pos="0 {yh:.4g} {pz}">
        <joint name="tilt" type="hinge" axis="1 0 0" range="0 {tr['max_tilt_deg']}" damping="2"/>
        <geom class="visual" type="cylinder" fromto="{f(-s / 2 + 0.03, 0, 0, s / 2 - 0.03, 0, 0)}" size="0.012" rgba="{STEEL}"/>
        <geom name="tray" type="box" pos="0 {s / 2 - tr['hinge_inset']:.4g} {plate_z}" size="{f(s / 2, s / 2, t / 2)}" rgba="{WHITE}" mass="{ts}" friction="0.5 0.005 0.0001"/>
        <geom name="lip_f" type="box" pos="{s / 2 - 0.008:.4g} {s / 2 - tr['hinge_inset']:.4g} {plate_z + t / 2 + tr['lip'] / 2:.4g}" size="{f(0.008, s / 2, tr['lip'] / 2)}" rgba="{RED}" mass="0.1"/>
        <geom name="lip_b" type="box" pos="{-s / 2 + 0.008:.4g} {s / 2 - tr['hinge_inset']:.4g} {plate_z + t / 2 + tr['lip'] / 2:.4g}" size="{f(0.008, s / 2, tr['lip'] / 2)}" rgba="{RED}" mass="0.1"/>
        <geom name="lip_l" type="box" pos="0 {s - tr['hinge_inset'] - 0.008:.4g} {plate_z + t / 2 + tr['lip'] / 2:.4g}" size="{f(s / 2, 0.008, tr['lip'] / 2)}" rgba="{RED}" mass="0.1"/>
        <geom class="visual" type="box" pos="{f(*anchor_local)}" size="0.02 0.02 0.015" rgba="{STEEL}"/>
      </body>
      <!-- xi lanh khí nén: thân quay quanh chốt đáy, cần trượt ra; đầu cần nối khay (equality connect) -->
      <body name="cyl_barrel" pos="{f(*p0)}" euler="{alpha:.4g} 0 0">
        <joint name="cyl_base" type="hinge" axis="1 0 0" range="-60 60"/>
        <geom class="visual" type="cylinder" fromto="0 0 0 0 0 {barrel:.4g}" size="{cy['bore'] / 2 + 0.006:.4g}" rgba="0.70 0.72 0.75 1" mass="0.5" density="1000"/>
        <geom class="visual" type="cylinder" fromto="0 0 {barrel - 0.02:.4g} 0 0 {barrel:.4g}" size="{cy['bore'] / 2 + 0.008:.4g}" rgba="{RED}"/>
        <geom class="visual" type="box" size="0.02 0.03 0.015" rgba="{STEEL}"/>
        <body name="cyl_rod" pos="0 0 {rod0:.4g}">
          <joint name="cyl" type="slide" axis="0 0 1" range="0 {stroke + 0.005:.4g}" armature="0.05" damping="{cy['flow_damping']}"/>
          <geom class="visual" type="cylinder" fromto="0 0 0 0 0 {rod_len:.4g}" size="0.006" rgba="0.88 0.89 0.9 1" mass="0.15" density="1000"/>
          <site name="rod_tip" pos="0 0 {rod_len:.4g}" size="0.008"/>
        </body>
      </body>
    </body>
  </worldbody>
  <equality>
    <connect name="cyl_to_tray" body1="cyl_rod" body2="tray" anchor="0 0 {rod_len:.4g}"/>
  </equality>
  <actuator>
    <velocity name="wheel_l" joint="wheel_l" kv="10" ctrlrange="{-wh['max_speed']} {wh['max_speed']}" forcerange="{-wh['torque']} {wh['torque']}"/>
    <velocity name="wheel_r" joint="wheel_r" kv="10" ctrlrange="{-wh['max_speed']} {wh['max_speed']}" forcerange="{-wh['torque']} {wh['torque']}"/>
    <!-- xi lanh khí nén tác động đơn: ctrl = áp cấp vào (Pa), 0 = xả khí; lực = diện tích piston x áp -->
    <cylinder name="cyl" joint="cyl" area="{area:.5g}" timeconst="{cy['timeconst']}" ctrlrange="0 {cy['pressure']:.6g}"/>
  </actuator>
  <sensor>
    <jointpos name="enc_l" joint="wheel_l"/>
    <jointpos name="enc_r" joint="wheel_r"/>
    <jointpos name="tilt" joint="tilt"/>
    <jointpos name="cyl_pos" joint="cyl"/>
    <gyro name="gyro" site="imu"/>
    <accelerometer name="accel" site="imu"/>
    <rangefinder name="tof" site="tof"/>
  </sensor>
</mujoco>
"""
    info = {"cyl_length": length, "cyl_angle_deg": alpha, "tray_top": pz + plate_z + t / 2, "stroke": stroke,
            "force": area * cy["pressure"]}
    return xml, info


def main():
    cfg = yaml.safe_load((ROOT / "config/robot.yaml").read_text(encoding="utf-8"))
    xml, info = build(cfg)
    out = ROOT / "models/robot/robot.xml"
    out.write_text(xml, encoding="utf-8")
    print(f"{out}: xi lanh khí nén dài {info['cyl_length']:.3f} m khi rút, hành trình {info['stroke'] * 1000:.0f} mm, "
          f"lực đẩy {info['force']:.0f} N ở {cfg['cylinder']['pressure'] / 1e5:g} bar; mặt khay cao {info['tray_top']:.3f} m")


if __name__ == "__main__":
    main()
