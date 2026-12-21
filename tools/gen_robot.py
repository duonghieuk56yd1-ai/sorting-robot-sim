#!/usr/bin/env python3
"""Sinh models/robot/robot.xml (AGV phân loại) từ config/robot.yaml.

Hình dáng theo bản vẽ FreeCAD của nhóm: khung nhôm định hình hở, sàn đỡ nhựa trắng, pack pin ghép cell,
động cơ có hộp số nằm cạnh bánh, khay lật 1 phía nâng bằng 2 xi lanh khí nén.

Cấu tạo (cây body):
  thân (gốc, freejoint)       khối va chạm: hộp 0.50 x 0.44 có hốc ở tâm (ẩn, group 3); hình nhìn: khung nhôm,
   │                          sàn có lỗ camera, pin, động cơ, bình khí, mạch, cảm biến
   ├─ bánh trái / phải       hinge trục y, actuator vận tốc   -> dẫn động vi sai, quay tại chỗ
   ├─ 2 bi đỡ trước / sau     cầu không ma sát
   ├─ khay                    hinge trục x ở MÉP PHẢI           -> chỉ lật sang phải
   └─ 2 thân xi lanh          hinge trục x ở chốt đáy, đặt ở x = ±base[0]
       └─ cần xi lanh         slide dọc thân xi lanh, actuator khí nén (cylinder): cấp khí đẩy lên, xả khí khay tự hạ
            đầu cần nối với khay bằng ràng buộc connect -> 2 cơ cấu tay quay - con trượt khép kín
Chạy:  python3 tools/gen_robot.py
"""
import math
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]

ALU = "0.74 0.76 0.79 1"          # nhôm định hình
PLATE = "0.93 0.93 0.94 1"        # sàn đỡ nhựa trắng
CHARCOAL = "0.17 0.17 0.19 1"
STEEL = "0.62 0.64 0.67 1"
WHITE = "0.93 0.93 0.94 1"
RED = "0.62 0.07 0.09 1"
RUBBER = "0.08 0.08 0.09 1"
SENSOR = "0.12 0.45 0.85 1"
COPPER = "0.80 0.50 0.20 1"
CELL = "0.33 0.66 0.36 1"         # cell pin LiFePO4 (vỏ co xanh lá)
PCB = "0.16 0.45 0.22 1"
MOTOR = "0.10 0.10 0.11 1"
CAP = "0.15 0.38 0.85 1"          # nắp đuôi động cơ (xanh dương)


def f(*v):
    return " ".join(f"{x:.5g}" for x in v)


def vbox(pos, size, rgba):
    return f'      <geom class="visual" type="box" pos="{f(*pos)}" size="{f(*size)}" rgba="{rgba}"/>\n'


def vcyl(a, b, r, rgba, indent=6):
    return " " * indent + f'<geom class="visual" type="cylinder" fromto="{f(*a, *b)}" size="{r:.4g}" rgba="{rgba}"/>\n'


def build(cfg):
    ch, wh, cs, tr, cy = cfg["chassis"], cfg["wheels"], cfg["casters"], cfg["tray"], cfg["cylinder"]
    se = cfg["sensors"]
    L, W = ch["length"], ch["width"]
    zb, zt = ch["bottom"], ch["top"]
    a = ch.get("profile", 0.02)
    r, tw = wh["radius"], wh["track"] / 2
    pz = tr["pivot_z"]
    s, t = tr["size"], tr["thickness"]
    plate_z = 0.03                                     # tâm tấm khay cao hơn trục bản lề
    zq, w = se["qr_cam_z"], se["qr_well"]

    # bản lề ở mép phải khay; khay nằm về phía trái của trục bản lề
    yh = -s / 2 + tr["hinge_inset"]
    # xi lanh: chốt đáy P0 trên khung, chốt đầu cần A dưới khay (khung khay, gốc ở trục bản lề)
    xc = cy["base"][0]
    n_cyl = cy.get("count", 1)
    cyl_xs = [xc, -xc] if n_cyl == 2 else [xc]
    p0 = (cy["base"][1], cy["base"][2])
    anchor_yz = (cy["anchor_from_hinge"], plate_z - t / 2 - 0.015)

    def anchor_world(theta):
        y_, z_ = anchor_yz
        return (yh + y_ * math.cos(theta) - z_ * math.sin(theta), pz + y_ * math.sin(theta) + z_ * math.cos(theta))

    ay, az = anchor_world(0.0)
    vy, vz = ay - p0[0], az - p0[1]
    length = math.hypot(vy, vz)                        # chiều dài xi lanh khi khay nằm ngang (cần rút hết)
    ty, tz = anchor_world(math.radians(tr["max_tilt_deg"]))
    stroke = math.hypot(ty - p0[0], tz - p0[1]) - length   # hành trình cần để lật tới góc tối đa
    alpha = -math.degrees(math.atan2(vy, vz))          # quay quanh x để trục z thân xi lanh hướng về A
    rod_len = stroke + 0.02
    rod0 = length - rod_len                            # chỗ cần thò ra khỏi thân xi lanh
    barrel = length - 0.03
    assert rod0 > 0.03, "xi lanh quá ngắn so với hành trình cần"
    area = math.pi * (cy["bore"] / 2) ** 2

    # ---------------- khối va chạm của thân: phần trên đặc + 4 khối quanh hốc camera (ẩn, group 3)
    # khối lượng chia theo thể tích, tổng = chassis.mass
    zw = zq + 0.02
    assert zb + 0.03 < zq < zt - 0.05 and w < min(L, W) - 0.1, "lỗ camera không vừa thân"
    blocks = [("chassis", (0, 0, (zw + zt) / 2), (L / 2, W / 2, (zt - zw) / 2))]
    hb, hw = (zw - zb) / 2, (zw + zb) / 2
    for n, sx in (("chassis_f", 1), ("chassis_b", -1)):
        blocks.append((n, (sx * (L / 2 + w / 2) / 2, 0, hw), ((L / 2 - w / 2) / 2, W / 2, hb)))
    for n, sy in (("chassis_l", 1), ("chassis_r", -1)):
        blocks.append((n, (0, sy * (W / 2 + w / 2) / 2, hw), (w / 2, (W / 2 - w / 2) / 2, hb)))
    vol = sum(h[0] * h[1] * h[2] for _, _, h in blocks)
    body = "      <!-- khối va chạm của thân (ẩn: group 3): hộp 0.50 x 0.44 có hốc ở tâm cho camera QR -->\n"
    body += "".join(f'      <geom name="{n}" class="hidden" type="box" pos="{f(*p)}" size="{f(*h)}" '
                    f'mass="{ch["mass"] * h[0] * h[1] * h[2] / vol:.4g}"/>\n' for n, p, h in blocks)

    # ---------------- khung nhôm định hình a x a: 2 khung chữ nhật (đáy, nóc) + cột đứng + thanh ngang trên nóc
    xa, ya = L / 2 - a / 2, W / 2 - a / 2              # tâm thanh ở mép ngoài
    z1, z2 = zb + a / 2, zt - a / 2
    body += "      <!-- khung nhôm định hình 20 x 20: khung đáy, khung nóc, cột đứng, 2 thanh ngang trên nóc -->\n"
    for z in (z1, z2):
        for sy in (1, -1):
            body += vbox((0, sy * ya, z), (L / 2, a / 2, a / 2), ALU)
        for sx in (1, -1):
            body += vbox((sx * xa, 0, z), (a / 2, W / 2 - a, a / 2), ALU)
    hpost = (z2 - z1) / 2 - a / 2
    for px in (xa, -xa, 0.10, -0.10):
        for sy in (1, -1):
            body += vbox((px, sy * ya, (z1 + z2) / 2), (a / 2, a / 2, hpost), ALU)
    for sx in (1, -1):                                  # cột giữa mặt trước / sau: giá ToF
        body += vbox((sx * xa, 0, (z1 + z2) / 2), (a / 2, a / 2, hpost), ALU)
    for px in (0.10, -0.10):                            # thanh ngang trên nóc
        body += vbox((px, 0, z2), (a / 2, W / 2 - a, a / 2), ALU)

    # ---------------- sàn đỡ nhựa trắng 6 mm: chừa lỗ camera ở tâm và rãnh cho 2 bánh
    zp, hp = zb + 0.003, 0.003
    yin = tw - wh["width"] / 2 - 0.01                   # mép trong rãnh bánh
    xs_ = r + 0.01                                      # nửa dài rãnh bánh
    body += "      <!-- sàn đỡ nhựa 6 mm: lỗ vuông ở tâm cho camera QR, rãnh 2 bên cho bánh -->\n"
    for sx in (1, -1):
        body += vbox((sx * (L / 2 - a + w / 2) / 2, 0, zp), ((L / 2 - a - w / 2) / 2, yin, hp), PLATE)
        body += vbox((sx * (xa + xs_) / 2, 0, zp), ((xa - xs_) / 2, W / 2 - a, hp), PLATE)
    for sy in (1, -1):
        body += vbox((0, sy * (yin + w / 2) / 2, zp), (w / 2, (yin - w / 2) / 2, hp), PLATE)

    # ---------------- cản va trước / sau: có va chạm; site ôm cản va = công tắc hành trình
    body += f"""      <!-- cản va trước / sau: có va chạm (khối lượng tính trong thân); vùng site bao quanh = công tắc hành trình -->
      <geom name="bumper_f" type="box" pos="{L / 2 + 0.008:.4g} 0 {zb + 0.05:.4g}" size="{f(0.012, W / 2 - 0.01, 0.035)}" rgba="{RED}" density="0"/>
      <geom name="bumper_b" type="box" pos="{-L / 2 - 0.008:.4g} 0 {zb + 0.05:.4g}" size="{f(0.012, W / 2 - 0.01, 0.035)}" rgba="{RED}" density="0"/>
      <site name="bumper_f" type="box" pos="{L / 2 + 0.012:.4g} 0 {zb + 0.05:.4g}" size="{f(0.012, W / 2 - 0.008, 0.037)}" rgba="1 0 0 0.15"/>
      <site name="bumper_b" type="box" pos="{-L / 2 - 0.012:.4g} 0 {zb + 0.05:.4g}" size="{f(0.012, W / 2 - 0.008, 0.037)}" rgba="1 0 0 0.15"/>
      <!-- dải đèn trạng thái dưới thanh nóc 2 bên -->
"""
    for sy in (1, -1):
        body += vbox((0, sy * (W / 2 + 0.002), z2 - a / 2 - 0.006), (L / 2 - 0.06, 0.003, 0.006), "0.2 0.9 0.4 1")
    body += f"""      <!-- bi đỡ: cầu không ma sát (condim 1, priority để bỏ qua ma sát sàn) -->
      <geom name="caster_f" type="sphere" pos="{cs['x']} 0 {cs['radius']}" size="{cs['radius']}" condim="1" priority="1" rgba="{STEEL}" mass="0.1"/>
      <geom name="caster_b" type="sphere" pos="{-cs['x']} 0 {cs['radius']}" size="{cs['radius']}" condim="1" priority="1" rgba="{STEEL}" mass="0.1"/>
"""

    # ---------------- động cơ có hộp số nằm ngang cạnh mỗi bánh (thân đen, nắp đuôi xanh), hộp số xám sát bánh
    body += "      <!-- 2 động cơ BLDC có hộp số: thân đen + nắp đuôi xanh, hộp số xám sát bánh -->\n"
    for sy in (1, -1):
        y_gear = tw - wh["width"] / 2 - 0.011
        y_m0, y_m1 = y_gear - 0.009, 0.072
        body += vbox((0, sy * y_gear, r), (0.032, 0.009, 0.032), STEEL)
        body += vcyl((0, sy * y_m0, r), (0, sy * (y_m1 + 0.008), r), 0.029, MOTOR)
        body += vcyl((0, sy * (y_m1 + 0.008), r), (0, sy * y_m1, r), 0.030, CAP)

    # ---------------- pack pin 8S2P: 16 cell LiFePO4 32700 đứng (Ø32 x 70) + mạch BMS, ở nửa trước bên trái
    body += "      <!-- pack pin 8S2P: 16 cell LiFePO4 32700 (3.2 V, 6 Ah) -> 25.6 V 12 Ah, mạch BMS xanh đậm bên cạnh -->\n"
    for i in range(4):
        for j in range(4):
            cx, cy_ = 0.090 + 0.033 * i, 0.012 + 0.033 * j
            body += vcyl((cx, cy_, zb + 0.006), (cx, cy_, zb + 0.076), 0.016, CELL)
    body += vbox((0.14, -0.06, zb + 0.012), (0.05, 0.045, 0.006), PCB)

    # ---------------- khí nén, mạch điều khiển ở nửa sau
    body += f"""      <!-- bình khí 0.5 l + cảm biến áp, máy nén mini, van điện từ 3/2 -->
{vcyl((-0.21, 0.12, 0.085), (-0.07, 0.12, 0.085), 0.032, "0.55 0.57 0.6 1")}{vbox((-0.06, 0.12, 0.085), (0.008, 0.012, 0.012), SENSOR)}{vbox((-0.13, -0.13, 0.075), (0.045, 0.035, 0.035), "0.35 0.36 0.4 1")}{vbox((-0.13, -0.04, 0.06), (0.02, 0.012, 0.015), "0.25 0.25 0.3 1")}      <!-- tầng mạch trên tấm mica: Raspberry Pi 5 (xanh lá) + STM32 (xanh dương) -->
{vbox((-0.15, 0.03, 0.165), (0.07, 0.08, 0.002), "0.85 0.9 0.95 0.5")}{vbox((-0.15, 0.06, 0.171), (0.043, 0.028, 0.003), PCB)}{vbox((-0.15, -0.03, 0.171), (0.035, 0.025, 0.003), "0.12 0.2 0.45 1")}"""

    # ---------------- cảm biến
    body += f"""      <!-- cảm biến (màu xanh dương); vị trí và lý do bố trí: config/robot.yaml mục sensors -->
      <!-- camera đọc QR ở tâm quay, trên giá cao, nhìn xuống qua lỗ vuông ở sàn đỡ; đèn LED vòng quanh thấu kính.
           Camera MuJoCo nhìn theo -z của nó: xyaxes "1 0 0 0 1 0" -> nhìn thẳng xuống, mép trên ảnh = bên trái robot -->
      <geom class="visual" type="cylinder" pos="0 0 {zq + 0.006:.4g}" size="{w / 2 - 0.012:.4g} 0.002" rgba="0.95 0.93 0.75 1"/>
      <geom class="visual" type="cylinder" pos="0 0 {zq + 0.003:.4g}" size="0.014 0.003" rgba="{SENSOR}"/>
      <geom class="visual" type="box" pos="0 0 {zq + 0.012:.4g}" size="0.02 0.02 0.004" rgba="{SENSOR}"/>
{vbox((0, 0, zq + 0.018), (0.012, w / 2 + 0.01, 0.002), ALU)}{vbox((0, w / 2 + 0.008, (zb + zq) / 2 + 0.01), (0.008, 0.004, (zq - zb) / 2 + 0.008), ALU)}{vbox((0, -w / 2 - 0.008, (zb + zq) / 2 + 0.01), (0.008, 0.004, (zq - zb) / 2 + 0.008), ALU)}      <camera name="qr_cam" pos="0 0 {zq:.4g}" xyaxes="1 0 0 0 1 0" fovy="{se['qr_fov_deg']}"/>
      <!-- IMU trên trục quay, ngay trên giá camera -->
      <geom class="visual" type="box" pos="0 0 {zw + 0.012:.4g}" size="0.02 0.015 0.006" rgba="{SENSOR}"/>
      <site name="imu" pos="0 0 {zw + 0.012:.4g}" size="0.01"/>
"""
    for name, sx in (("tof_f", 1), ("tof_b", -1)):      # ToF trước / sau trên cột giữa, chúc 5°
        body += f"""      <geom class="visual" type="box" pos="{sx * (L / 2 + 0.008):.4g} 0 {se['tof_z']}" size="0.008 0.03 0.012" rgba="{SENSOR}"/>
      <site name="{name}" pos="{sx * (L / 2 + 0.017):.4g} 0 {se['tof_z']}" zaxis="{f(sx * math.cos(math.radians(5)), 0, -math.sin(math.radians(5)))}" size="0.008"/>
"""
    for name, sx, sy in (("cliff_fl", 1, 1), ("cliff_fr", 1, -1), ("cliff_bl", -1, 1), ("cliff_br", -1, -1)):
        cx, cyy = sx * se["cliff_x"], sy * se["cliff_y"]
        body += f"""      <geom class="visual" type="box" pos="{cx:.4g} {cyy:.4g} {zb - 0.004:.4g}" size="0.012 0.01 0.004" rgba="{SENSOR}"/>
      <site name="{name}" pos="{cx:.4g} {cyy:.4g} {zb - 0.009:.4g}" zaxis="0 0 -1" size="0.006"/>
"""
    body += f"""      <!-- tiếp điểm sạc phía trước dưới cản va; nút dừng khẩn (vàng + đỏ) ở góc sau trên khung nóc -->
      <geom class="visual" type="box" pos="{L / 2 + 0.016:.4g} 0.08 {zb + 0.007:.4g}" size="0.004 0.02 0.006" rgba="{COPPER}"/>
      <geom class="visual" type="box" pos="{L / 2 + 0.016:.4g} -0.08 {zb + 0.007:.4g}" size="0.004 0.02 0.006" rgba="{COPPER}"/>
{vcyl((-xa, ya - 0.03, zt), (-xa, ya - 0.03, zt + 0.02), 0.024, "0.95 0.78 0.1 1")}{vcyl((-xa, ya - 0.03, zt + 0.02), (-xa, ya - 0.03, zt + 0.035), 0.016, "0.85 0.08 0.08 1")}      <!-- công tắc khay hạ hết: trên thanh nóc trái, dưới mép trái khay -->
      <geom class="visual" type="box" pos="0 {ya:.4g} {zt + 0.04:.4g}" size="0.01 0.008 0.04" rgba="{SENSOR}"/>
"""
    # ---------------- bánh: lốp đen + mâm đỏ 4 lỗ bulông
    for side, sy in (("l", 1), ("r", -1)):
        hub = "".join(vcyl((0.022 * math.cos(k * math.pi / 2 + math.pi / 4), sy * (wh["width"] / 2 + 0.0015),
                            0.022 * math.sin(k * math.pi / 2 + math.pi / 4)),
                           (0.022 * math.cos(k * math.pi / 2 + math.pi / 4), sy * (wh["width"] / 2 + 0.003),
                            0.022 * math.sin(k * math.pi / 2 + math.pi / 4)), 0.006, "0.3 0.05 0.06 1", 8) for k in range(4))
        body += f"""      <body name="wheel_{side}" pos="0 {sy * tw:.4g} {r}">
        <joint name="wheel_{side}" type="hinge" axis="0 1 0" damping="0.05"/>
        <geom type="cylinder" size="{r} {wh['width'] / 2}" zaxis="0 1 0" rgba="{RUBBER}" mass="{wh['mass']}" friction="1.2 0.01 0.001"/>
        <geom class="visual" type="cylinder" size="{r * 0.62:.4g} {wh['width'] / 2 + 0.0015:.4g}" zaxis="0 1 0" rgba="{RED}"/>
{hub}      </body>
"""
    # ---------------- khay + 2 gối bản lề
    ly = s - tr["hinge_inset"] - 0.016                 # mặt trong gờ trái (khung khay)
    pz_s = plate_z + t / 2 + 0.015                     # 1.5 cm trên mặt khay: thấy cả kiện dẹt
    parcel = "".join(f"""        <geom class="visual" type="box" pos="{f(px, ly, pz_s)}" size="0.012 0.004 0.008" rgba="{SENSOR}"/>
        <site name="{n}" pos="{f(px, ly - 0.005, pz_s)}" zaxis="0 -1 0" size="0.006"/>
""" for n, px in (("parcel_f", se["parcel_x"]), ("parcel_b", -se["parcel_x"])))
    yc = s / 2 - tr["hinge_inset"]                     # tâm khay (khung khay)
    zf = plate_z - t / 2 - a / 2                       # thanh nhôm dưới khay
    tray_frame = "".join(f'        <geom class="visual" type="box" pos="{f(*p_)}" size="{f(*h_)}" rgba="{ALU}"/>\n' for p_, h_ in (
        ((0, 0.03, zf), (s / 2 - 0.02, a / 2, a / 2)), ((0, s - 0.06, zf), (s / 2 - 0.02, a / 2, a / 2)),
        *(((sx * xc, yc, zf), (a / 2, s / 2 - 0.05, a / 2)) for sx in (1, -1))))
    anchors = "".join(f'        <geom class="visual" type="box" pos="{f(x_, anchor_yz[0], anchor_yz[1])}" size="0.02 0.02 0.015" rgba="{STEEL}"/>\n'
                      for x_ in cyl_xs)
    body += """      <!-- khay lật 1 phía: trục bản lề dọc thân ở mép phải, đỡ bởi 2 gối bi trên 2 cột nhôm -->
"""
    for sx in (1, -1):
        body += vbox((sx * (s / 2 - 0.05), yh, (zt + pz) / 2 - 0.01), (a / 2, a / 2, (pz - zt) / 2), ALU)
        body += vbox((sx * (s / 2 - 0.05), yh, pz), (0.02, 0.026, 0.022), STEEL)
    body += f"""      <body name="tray" pos="0 {yh:.4g} {pz}">
        <joint name="tilt" type="hinge" axis="1 0 0" range="0 {tr['max_tilt_deg']}" damping="2"/>
        <geom class="visual" type="cylinder" fromto="{f(-s / 2 + 0.02, 0, 0, s / 2 - 0.02, 0, 0)}" size="0.012" rgba="{STEEL}"/>
        <geom name="tray" type="box" pos="0 {yc:.4g} {plate_z}" size="{f(s / 2, s / 2, t / 2)}" rgba="{WHITE}" mass="{tr['mass']}" friction="0.5 0.005 0.0001"/>
        <geom name="lip_f" type="box" pos="{s / 2 - 0.008:.4g} {yc:.4g} {plate_z + t / 2 + tr['lip'] / 2:.4g}" size="{f(0.008, s / 2, tr['lip'] / 2)}" rgba="{RED}" mass="0.1"/>
        <geom name="lip_b" type="box" pos="{-s / 2 + 0.008:.4g} {yc:.4g} {plate_z + t / 2 + tr['lip'] / 2:.4g}" size="{f(0.008, s / 2, tr['lip'] / 2)}" rgba="{RED}" mass="0.1"/>
        <geom name="lip_l" type="box" pos="0 {s - tr['hinge_inset'] - 0.008:.4g} {plate_z + t / 2 + tr['lip'] / 2:.4g}" size="{f(s / 2, 0.008, tr['lip'] / 2)}" rgba="{RED}" mass="0.1"/>
        <!-- khung nhôm dưới khay + tai nối đầu cần xi lanh -->
{tray_frame}{anchors}        <!-- 2 cảm biến có kiện: mặt trong gờ trái, chiếu ngang khay sang mép phải -->
{parcel}      </body>
"""
    # ---------------- xi lanh: 1 hoặc 2 cây, cây thứ 2 đặt đối xứng ở -x
    equality, act, sens = "", "", ""
    for k, x_ in enumerate(cyl_xs):
        sfx = "" if k == 0 else str(k + 1)
        # 2 công tắc từ (reed) chỉ gắn trên xi lanh 1: các xi lanh chung van, chạy cùng nhau nên đo 1 cây là đủ
        reed = f"""        <!-- 2 công tắc từ (reed) trên thân xi lanh: piston ở đầu rút / đầu đẩy -->
        <geom class="visual" type="box" pos="0 {cy['bore'] / 2 + 0.009:.4g} 0.03" size="0.004 0.003 0.01" rgba="{SENSOR}"/>
        <geom class="visual" type="box" pos="0 {cy['bore'] / 2 + 0.009:.4g} {barrel - 0.035:.4g}" size="0.004 0.003 0.01" rgba="{SENSOR}"/>
"""
        body += f"""      <!-- xi lanh khí nén {k + 1}: thân quay quanh chốt đáy, cần trượt ra; đầu cần nối khay (equality connect) -->
      <body name="cyl_barrel{sfx}" pos="{f(x_, *p0)}" euler="{alpha:.4g} 0 0">
        <joint name="cyl_base{sfx}" type="hinge" axis="1 0 0" range="-60 60"/>
        <geom class="visual" type="cylinder" fromto="0 0 0 0 0 {barrel:.4g}" size="{cy['bore'] / 2 + 0.006:.4g}" rgba="0.93 0.93 0.94 1" mass="0.4" density="1000"/>
        <geom class="visual" type="cylinder" fromto="0 0 {barrel - 0.02:.4g} 0 0 {barrel:.4g}" size="{cy['bore'] / 2 + 0.008:.4g}" rgba="{STEEL}"/>
        <geom class="visual" type="cylinder" fromto="0 0 0 0 0 0.02" size="{cy['bore'] / 2 + 0.008:.4g}" rgba="{STEEL}"/>
        <geom class="visual" type="box" size="0.02 0.03 0.012" rgba="{STEEL}"/>
{reed if k == 0 else ""}        <body name="cyl_rod{sfx}" pos="0 0 {rod0:.4g}">
          <joint name="cyl{sfx}" type="slide" axis="0 0 1" range="0 {stroke + 0.005:.4g}" armature="0.05" damping="{cy['flow_damping']}"/>
          <geom class="visual" type="cylinder" fromto="0 0 0 0 0 {rod_len:.4g}" size="0.006" rgba="0.88 0.89 0.9 1" mass="0.12" density="1000"/>
          <site name="rod_tip{sfx}" pos="0 0 {rod_len:.4g}" size="0.008"/>
        </body>
      </body>
"""
        equality += f'    <connect name="cyl_to_tray{sfx}" body1="cyl_rod{sfx}" body2="tray" anchor="0 0 {rod_len:.4g}" solref="0.01 1"/>\n'
        act += f'    <cylinder name="cyl{sfx}" joint="cyl{sfx}" area="{area:.5g}" timeconst="{cy["timeconst"]}" ctrlrange="0 {cy["pressure"]:.6g}"/>\n'
        sens += f'    <jointpos name="cyl_pos{sfx}" joint="cyl{sfx}"/>\n    <actuatorfrc name="cyl_force{sfx}" actuator="cyl{sfx}"/>\n'

    xml = f"""<!-- SINH TỰ ĐỘNG bởi tools/gen_robot.py từ config/robot.yaml. Đừng sửa tay. -->
<mujoco model="agv">
  <compiler angle="degree"/>
  <default>
    <default class="visual">
      <geom contype="0" conaffinity="0" group="1" density="0"/>
    </default>
    <default class="hidden">
      <!-- khối va chạm đơn giản: vẫn va chạm, có khối lượng, chỉ ẩn khỏi màn hình -->
      <geom group="3" rgba="{CHARCOAL}"/>
    </default>
  </default>
  <worldbody>
    <body name="agv" pos="0 0 0">
      <freejoint name="root"/>
{body}    </body>
  </worldbody>
  <equality>
{equality}  </equality>
  <actuator>
    <velocity name="wheel_l" joint="wheel_l" kv="10" ctrlrange="{-wh['max_speed']} {wh['max_speed']}" forcerange="{-wh['torque']} {wh['torque']}"/>
    <velocity name="wheel_r" joint="wheel_r" kv="10" ctrlrange="{-wh['max_speed']} {wh['max_speed']}" forcerange="{-wh['torque']} {wh['torque']}"/>
    <!-- xi lanh khí nén tác động đơn: ctrl = áp cấp vào (Pa), 0 = xả khí; lực = diện tích piston x áp.
         Các xi lanh dùng chung 1 van: bộ điều khiển đặt cùng 1 áp cho tất cả -->
{act}  </actuator>
  <sensor>
    <jointpos name="enc_l" joint="wheel_l"/>
    <jointpos name="enc_r" joint="wheel_r"/>
    <jointpos name="tilt" joint="tilt"/>
    <gyro name="gyro" site="imu"/>
    <accelerometer name="accel" site="imu"/>
    <rangefinder name="tof_f" site="tof_f"/>
    <rangefinder name="tof_b" site="tof_b"/>
    <rangefinder name="cliff_fl" site="cliff_fl"/>
    <rangefinder name="cliff_fr" site="cliff_fr"/>
    <rangefinder name="cliff_bl" site="cliff_bl"/>
    <rangefinder name="cliff_br" site="cliff_br"/>
    <rangefinder name="parcel_f" site="parcel_f"/>
    <rangefinder name="parcel_b" site="parcel_b"/>
    <touch name="bumper_f" site="bumper_f"/>
    <touch name="bumper_b" site="bumper_b"/>
    <!-- vị trí cần (2 công tắc từ) + lực xi lanh (cảm biến áp: áp = lực / diện tích piston) -->
{sens}  </sensor>
</mujoco>
"""
    info = {"qr_view": 2 * zq * math.tan(math.radians(se["qr_fov_deg"] / 2)), "cyl_length": length, "cyl_angle_deg": alpha,
            "tray_top": pz + plate_z + t / 2, "stroke": stroke, "force": area * cy["pressure"], "n_cyl": len(cyl_xs)}
    return xml, info


def main():
    cfg = yaml.safe_load((ROOT / "config/robot.yaml").read_text(encoding="utf-8"))
    xml, info = build(cfg)
    out = ROOT / "models/robot/robot.xml"
    out.write_text(xml, encoding="utf-8")
    print(f"{out}: {info['n_cyl']} xi lanh khí nén dài {info['cyl_length']:.3f} m khi rút, hành trình {info['stroke'] * 1000:.0f} mm, "
          f"lực đẩy {info['n_cyl']} x {info['force']:.0f} N ở {cfg['cylinder']['pressure'] / 1e5:g} bar; mặt khay cao {info['tray_top']:.3f} m; "
          f"camera QR nhìn được {info['qr_view'] * 1000:.0f} mm trên sàn")


if __name__ == "__main__":
    main()
