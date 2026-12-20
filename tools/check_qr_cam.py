#!/usr/bin/env python3
"""Kiểm tra camera QR dưới gầm: đặt robot ở nhiều vị trí / hướng quanh tâm 1 ô, đọc mã, so với vị trí thật.

Chạy:  MUJOCO_GL=egl python3 tools/check_qr_cam.py      (máy có màn hình: MUJOCO_GL=glfw hoặc bỏ trống)
Ảnh:   media/images/robot/qr_cam.png  (ảnh camera thấy ở từng vị trí + gầm xe nhìn từ dưới lên)
"""
import math
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from sim.qr import QrReader, pose_from_fix  # noqa: E402

CELL = 0.8
QR = 0.08                                              # cạnh mã QR, như config/warehouse.yaml grid.qr
# (lệch x, lệch y, hướng độ): tâm ô, lệch vài cm, quay lệch; 2 vị trí cuối mã ra ngoài khung (phải báo không thấy)
POSES = [(0, 0, 0), (0.03, -0.02, 0), (-0.035, 0.03, 90), (0.02, 0.015, 183), (0, 0.035, -90),
         (-0.015, 0.01, 45), (-0.03, -0.03, -30), (0.07, 0, 0)]


def build():
    spec = mujoco.MjSpec.from_string("""<mujoco>
      <visual><headlight ambient="0.28 0.28 0.28" diffuse="0.32 0.32 0.32" specular="0.05 0.05 0.05"/>
        <global offwidth="900" offheight="700"/></visual>
      <asset>
        <material name="m_grid" rgba="0.62 0.58 0.58 1"/><material name="m_lane" rgba="0.93 0.66 0.65 1"/>
        <material name="m_qr" rgba="0.12 0.12 0.13 1"/>
      </asset>
      <worldbody>
        <light pos="0 0 6" dir="0 0 -1" directional="true" diffuse="0.6 0.6 0.6"/>
        <geom name="floor" type="plane" size="3 3 0.1" material="m_grid"/>
      </worldbody></mujoco>""")
    for i in (-1, 0, 1):                               # 3 x 3 ô lát + mã QR, giống tools/gen_world.py
        for j in (-1, 0, 1):
            x, y = i * CELL, j * CELL
            spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=[x, y, 0.0005],
                                    size=[CELL / 2 - 0.015, CELL / 2 - 0.015, 0.0005], material="m_lane",
                                    contype=0, conaffinity=0)
            spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=[x, y, 0.0015], size=[QR / 2, QR / 2, 0.0005],
                                    material="m_qr", contype=0, conaffinity=0)
    robot = mujoco.MjSpec.from_file(str(ROOT / "models/robot/robot.xml"))
    spec.attach(robot, prefix="R01/", frame=spec.worldbody.add_frame())
    m = spec.compile()
    return m, mujoco.MjData(m)


def code_in_view(reader, dx, dy, yaw):
    """Theo hình học: 4 góc mã (tâm ô = gốc) có nằm trọn trong vùng camera nhìn khi robot ở (dx, dy, yaw) không."""
    half = reader.scale * reader.size / 2 - 2 * reader.scale
    c, s = math.cos(yaw), math.sin(yaw)
    for cx in (-reader.code / 2, reader.code / 2):
        for cy in (-reader.code / 2, reader.code / 2):
            px, py = cx - dx, cy - dy                    # góc mã so với robot, khung kho -> khung robot
            if max(abs(c * px + s * py), abs(-s * px + c * py)) > half:
                return False
    return True


def place(m, d, x, y, yaw):
    q = m.jnt_qposadr[m.joint("R01/root").id]
    d.qpos[q:q + 7] = [x, y, 0, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
    mujoco.mj_forward(m, d)


def main():
    m, d = build()
    reader = QrReader(m, prefix="R01/")
    print(f"Camera QR cao {m.cam_pos[reader.cam][2] * 1000:.0f} mm, vùng nhìn {reader.scale * reader.size * 1000:.0f} mm, "
          f"{reader.scale * 1000:.2f} mm/pixel")
    print(f"{'thật (x mm, y mm, hướng °)':>30} | {'đọc QR (x mm, y mm, hướng °)':>30} | sai số")
    imgs, ok = [], True
    for dx, dy, deg in POSES:
        yaw = math.radians(deg)
        place(m, d, dx, dy, yaw)
        img = reader.image(d)
        fix = reader.read(d, img)
        truth = f"{dx * 1000:6.0f} {dy * 1000:6.0f} {deg:6.0f}"
        if fix is None:
            print(f"{truth:>30} | {'không thấy trọn mã':>30} |")
            ok &= not code_in_view(reader, dx, dy, yaw)      # chỉ được phép bỏ qua khi mã thật sự ra ngoài khung
            imgs.append((img, f"lệch ({dx * 100:.0f}, {dy * 100:.0f}) cm, {deg}°\nkhông thấy trọn mã"))
            continue
        ok &= code_in_view(reader, dx, dy, yaw)
        guess = yaw + math.radians(8)                       # hướng từ IMU, sai 8° vẫn chọn đúng
        x, y, yaw_e = pose_from_fix(fix, (0, 0), guess)
        e_xy = math.hypot(x - dx, y - dy) * 1000
        e_yaw = abs(math.degrees((yaw_e - yaw + math.pi) % (2 * math.pi) - math.pi))
        ok &= e_xy < 3 and e_yaw < 1
        print(f"{truth:>30} | {x * 1000:6.1f} {y * 1000:6.1f} {math.degrees(yaw_e):6.1f}      | "
              f"{e_xy:.1f} mm, {e_yaw:.2f}°")
        imgs.append((img, f"lệch ({dx * 100:.1f}, {dy * 100:.1f}) cm, {deg}°\nđọc lệch {e_xy:.1f} mm, {e_yaw:.1f}°"))
    reader.close()

    # ảnh: camera thấy gì ở từng vị trí + gầm xe nhìn từ dưới lên (thấy hốc camera)
    place(m, d, 0, 0, 0)
    floor = [g for g in range(m.ngeom) if m.geom_bodyid[g] == 0]
    m.geom_rgba[floor, 3] = 0
    cam = mujoco.MjvCamera()
    cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = [0, 0, 0.05], 1.0, 90, 80
    with mujoco.Renderer(m, 700, 900) as r:
        r.update_scene(d, cam)
        under = r.render()
    fig = plt.figure(figsize=(16, 7.5), dpi=100)
    ax = fig.add_axes([0.0, 0.02, 0.42, 0.9])
    ax.imshow(under)
    ax.axis("off")
    ax.set_title("Gầm xe: camera QR nằm trong hốc ở tâm, nhìn xuống qua lỗ tấm đáy", fontsize=13)
    for k, (img, t) in enumerate(imgs):
        a = fig.add_axes([0.44 + (k % 4) * 0.14, 0.52 - (k // 4) * 0.47, 0.125, 0.37])
        a.imshow(img)
        a.set_xticks([])
        a.set_yticks([])
        a.set_title(t, fontsize=9.5)
    fig.text(0.72, 0.95, "Ảnh camera QR (mép trên ảnh = bên trái robot, chiều tiến sang phải)", ha="center", fontsize=13)
    out = ROOT / "media/images/robot/qr_cam.png"
    fig.savefig(out)
    print(f"Ảnh: {out}")
    print("ĐẠT" if ok else "CHƯA ĐẠT")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
