#!/usr/bin/env python3
"""Hình tách lớp (exploded view) của AGV, kiểu bản vẽ lắp CAD: các cụm tách theo chiều đứng, có đường gióng.

Chi tiết lấy thẳng từ models/robot/robot.xml (sinh từ config/robot.yaml) nên luôn khớp robot mô phỏng; các linh kiện
bên trong (pin, mạch, máy nén...) là khối minh hoạ đúng cỡ đề xuất trong báo cáo, chưa phải bản vẽ chi tiết.
Chạy:  MUJOCO_GL=glfw python3 tools/exploded_robot.py         -> media/images/robot/tach_lop.png
       python3 tools/exploded_robot.py --view                  # xoay xem trong cửa sổ
"""
import argparse
import math
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import mujoco
import mujoco.viewer
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from view_robot import H, OUT, W, _label, camera, project  # noqa: E402

G = mujoco.mjtGeom
CHAR, DARK, STEEL, WHITE, RED = [.17, .17, .19, 1], [.08, .08, .09, 1], [.62, .64, .67, 1], [.93, .93, .94, 1], [.62, .07, .09, 1]
BLUE, NAVY, PCB, COPPER, ACRYL = [.12, .45, .85, 1], [.14, .16, .38, 1], [.10, .45, .25, 1], [.8, .5, .2, 1], [.80, .88, .95, .55]

# độ nâng của từng cụm khi tách (m)
LIFT = {"gam": -0.22, "day": 0.0, "mach": 0.30, "khung": 0.62, "banle": 0.92, "khay": 1.10}
WHEEL_OUT = 0.16                                         # bánh kéo ra 2 bên


def parts(cfg):
    """Lấy từng chi tiết nhìn thấy trong models/robot/robot.xml (khay nằm ngang) và xếp vào cụm lắp ráp:
    gầm (bi đỡ, hụt sàn) | sàn đỡ + linh kiện đặt trên sàn | tầng mạch | khung nhôm | bản lề | khay.
    Lấy thẳng từ robot.xml nên hình tách lớp luôn khớp robot mô phỏng."""
    m = mujoco.MjModel.from_xml_path(str(ROOT / "models/robot/robot.xml"))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    zb, zt = cfg["chassis"]["bottom"], cfg["chassis"]["top"]
    alu = [.74, .76, .79]
    tray = m.body("tray").id
    out = []
    for g in range(m.ngeom):
        if m.geom_group[g] >= 3:                         # khối va chạm ẩn
            continue
        b = m.geom_bodyid[g]
        bname = m.body(b).name
        pos, quat = d.geom_xpos[g].copy(), np.zeros(4)
        mujoco.mju_mat2Quat(quat, d.geom_xmat[g])
        rgba = list(m.geom_rgba[g])
        z = pos[2]
        if b == tray:
            grp = "khay"
        elif bname.startswith("wheel"):
            grp = "day"
            pos[1] += np.sign(pos[1]) * WHEEL_OUT
        elif bname.startswith("cyl"):
            grp = "day"
        elif m.geom_type[g] == G.mjGEOM_SPHERE or z < zb:
            grp = "gam"
        elif z > zt + 0.005 or (abs(pos[1] - (-cfg["tray"]["size"] / 2 + cfg["tray"]["hinge_inset"])) < 0.03 and z > zt - 0.03):
            grp = "banle"                                # cột + gối bản lề, công tắc khay, nút dừng khẩn
        elif np.allclose(rgba[:3], alu, atol=0.01) and (z > zt - 0.03 or z < zb + 0.03 or abs(z - (zb + zt) / 2) < 0.05
                                                         and m.geom_size[g][2] > 0.05):
            grp = "khung"                                # thanh nhôm khung đáy, khung nóc, cột đứng
        elif 0.16 < z < zt - 0.02:
            grp = "mach"
        else:
            grp = "day"
        out.append((grp, int(m.geom_type[g]), m.geom_size[g].copy(), pos, quat.copy(), rgba))
    return out


def build(cfg):
    spec = mujoco.MjSpec()
    spec.visual.global_.offwidth, spec.visual.global_.offheight = W, H
    spec.visual.headlight.ambient = [.4, .4, .4]
    spec.visual.headlight.diffuse = [.5, .5, .5]
    spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                     rgb1=[1, 1, 1], rgb2=[.96, .97, .98], width=256, height=256)
    tex = spec.add_texture(name="grid", type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                           mark=mujoco.mjtMark.mjMARK_EDGE, rgb1=[.97, .97, .98], rgb2=[.97, .97, .98],
                           markrgb=[.82, .84, .88], width=512, height=512)
    del tex
    mat = spec.add_material(name="grid")
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "grid"
    mat.texrepeat = [64, 64]
    spec.worldbody.add_geom(type=G.mjGEOM_PLANE, size=[8, 8, .1], pos=[0, 0, -.3], material="grid")
    spec.worldbody.add_light(pos=[1.5, -1.5, 3], dir=[-.4, .4, -1], diffuse=[.45, .45, .45], castshadow=False)
    for grp, typ, size, pos, quat, rgba in parts(cfg):
        spec.worldbody.add_geom(type=typ, size=size, rgba=rgba, contype=0, conaffinity=0,
                                pos=[pos[0], pos[1], pos[2] + LIFT.get(grp, 0.0)], quat=quat)
    # đường gióng: 4 góc thân, từ gầm lên khay
    L, Wd = cfg["chassis"]["length"], cfg["chassis"]["width"]
    for sx in (1, -1):
        for sy in (1, -1):
            spec.worldbody.add_geom(type=G.mjGEOM_CYLINDER, size=[.0015, 0, 0], rgba=[.55, .6, .7, .6], contype=0, conaffinity=0,
                                    fromto=[sx * L / 2, sy * Wd / 2, LIFT["gam"], sx * L / 2, sy * Wd / 2, LIFT["khay"] + .3])
    m = spec.compile()
    return m, mujoco.MjData(m)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--view", action="store_true")
    args = ap.parse_args()
    cfg = yaml.safe_load((ROOT / "config/robot.yaml").read_text(encoding="utf-8"))
    m, d = build(cfg)
    mujoco.mj_forward(m, d)
    if args.view:
        with mujoco.viewer.launch_passive(m, d) as v:
            v.cam.lookat[:], v.cam.distance, v.cam.azimuth, v.cam.elevation = [0, 0, .42], 2.5, 135, -22
            while v.is_running():
                v.sync()
        return
    s = cfg["tray"]["size"]
    yh = -s / 2 + cfg["tray"]["hinge_inset"]
    z = lambda g, h: h + LIFT[g]
    cx = cfg["cylinder"]["base"][0]
    labels = [  # (tên, điểm 3D)
        ("Khay lật 520 × 520 + gờ chắn 3 phía", [.0, .25, z("khay", .33)]),
        ("2 cảm biến có kiện trên gờ trái", [.13, .26, z("khay", .32)]),
        ("Bản lề mép phải: 2 cột nhôm, 2 gối bi, trục Ø24", [-.21, yh, z("banle", .27)]),
        ("Công tắc khay hạ hết", [0, .21, z("banle", .25)]),
        ("Nút dừng khẩn", [-.24, .18, z("banle", .225)]),
        ("Khung nhôm định hình 20 × 20", [.24, .21, z("khung", .2)]),
        ("Dải đèn trạng thái", [0, .222, z("day", .18)]),
        ("Tầng mạch: Raspberry Pi 5, STM32 trên tấm mica", [-.15, .06, z("mach", .171)]),
        ("Pin 8S2P: 16 cell LiFePO4 32700 + BMS", [.14, .06, z("day", .11)]),
        ("2 xi lanh khí nén Ø20", [cx, -.06, z("day", .17)]),
        ("Camera QR + đèn LED vòng trên giá, nhìn qua lỗ sàn", [0, 0, z("day", cfg["sensors"]["qr_cam_z"])]),
        ("Bình khí 0.5 l + máy nén + van 3/2", [-.15, .12, z("day", .1)]),
        ("Cản va + ToF trước / sau", [.26, 0, z("day", .1)]),
        ("Sàn đỡ nhựa: lỗ camera, rãnh bánh", [.18, -.12, z("day", .04)]),
        ("Bánh Ø150 + động cơ BLDC có hộp số", [0, -(cfg["wheels"]["track"] / 2 + WHEEL_OUT), .075]),
        ("Bi đỡ, 4 cảm biến hụt sàn", [cfg["casters"]["x"], 0, z("gam", .02)]),
    ]
    with mujoco.Renderer(m, H, W) as r:
        r.update_scene(d, camera([0, 0, .47], 3.1, 135, -36))
        img = r.render()
        fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
        ax = fig.add_axes([0, 0, 1, 1])
        ax.imshow(img)
        ax.axis("off")
        pts = sorted(((n, *project(r, p)) for n, p in labels), key=lambda q: q[2])
        left = [q for q in pts if q[1] < W / 2]
        right = [q for q in pts if q[1] >= W / 2]
        for group, x_txt, ha in ((left, .02, "left"), (right, .98, "right")):
            ys = [.1 + .82 * k / max(1, len(group) - 1) for k in range(len(group))]
            for (name, u, v), ty in zip(group, ys):
                _label(ax, name, u, v, x_txt, ty, ha)
        ax.text(.5 * W, .04 * H, "AGV phân loại – hình tách lớp các cụm lắp ráp", ha="center", fontsize=17, weight="bold", color="#2A2A2E")
        fig.savefig(OUT / "tach_lop.png")
        plt.close(fig)
    print(OUT / "tach_lop.png")


if __name__ == "__main__":
    main()
