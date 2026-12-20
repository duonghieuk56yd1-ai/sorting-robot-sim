#!/usr/bin/env python3
"""Hình tách lớp (exploded view) của AGV, kiểu bản vẽ lắp CAD: các cụm tách theo chiều đứng, có đường gióng.

Kích thước lấy từ config/robot.yaml (cùng nguồn với models/robot/robot.xml); các linh kiện bên trong (pin, mạch,
máy nén...) là khối minh hoạ đúng cỡ đề xuất trong báo cáo, chưa phải bản vẽ chi tiết.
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
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from view_robot import H, OUT, W, _label, camera, project  # noqa: E402

G = mujoco.mjtGeom
CHAR, DARK, STEEL, WHITE, RED = [.17, .17, .19, 1], [.08, .08, .09, 1], [.62, .64, .67, 1], [.93, .93, .94, 1], [.62, .07, .09, 1]
BLUE, NAVY, PCB, COPPER, ACRYL = [.12, .45, .85, 1], [.14, .16, .38, 1], [.10, .45, .25, 1], [.8, .5, .2, 1], [.80, .88, .95, .55]

# độ nâng của từng cụm khi tách (m)
LIFT = {"gam": -0.22, "day": 0.0, "mach": 0.28, "vo": 0.66, "banle": 0.92, "khay": 1.10}


def parts(cfg):
    ch, wh, cs, tr, cy, se = (cfg[k] for k in ("chassis", "wheels", "casters", "tray", "cylinder", "sensors"))
    L, Wd, zb, zt = ch["length"], ch["width"], ch["bottom"], ch["top"]
    r, tw, s = wh["radius"], wh["track"] / 2, tr["size"]
    yh = -s / 2 + tr["hinge_inset"]
    P = []                                               # (cụm, loại, size, pos, rgba, euler hoặc fromto)

    def box(g, size, pos, rgba):
        P.append((g, G.mjGEOM_BOX, size, pos, rgba, None))

    def cyl(g, rad, a, b, rgba):
        P.append((g, G.mjGEOM_CYLINDER, [rad, 0, 0], None, rgba, (*a, *b)))

    # --- gầm: bi đỡ, cảm biến hụt sàn (camera QR nằm trong hốc ở tấm đáy, cụm "day")
    for sx in (1, -1):
        P.append(("gam", G.mjGEOM_SPHERE, [cs["radius"], 0, 0], [sx * cs["x"], 0, cs["radius"]], STEEL, None))
        box("gam", [.025, .025, .006], [sx * cs["x"], 0, zb - .008], STEEL)
        for sy in (1, -1):
            box("gam", [.012, .01, .004], [sx * se["cliff_x"], sy * se["cliff_y"], zb - .006], BLUE)
    # --- bánh: kéo ra hai bên (cụm "day" nhưng dịch ngang)
    for sy in (1, -1):
        y = sy * (tw + .16)
        cyl("banh", r, [0, y - wh["width"] / 2, r], [0, y + wh["width"] / 2, r], DARK)
        cyl("banh", r * .55, [0, y - wh["width"] / 2 - .002, r], [0, y + wh["width"] / 2 + .002, r], RED)
    # --- tấm đáy + các khối nặng đặt thấp: pin, driver, máy nén, bình khí, xi lanh, IMU
    zq, hw = se["qr_cam_z"], se["qr_well"] / 2           # tấm đáy khoét lỗ vuông ở tâm cho camera QR nhìn xuống
    for sx in (1, -1):
        box("day", [(L / 2 - hw) / 2, Wd / 2, .004], [sx * (L / 2 + hw) / 2, 0, zb + .004], [.78, .79, .81, 1])
        box("day", [hw, (Wd / 2 - hw) / 2, .004], [0, sx * (Wd / 2 + hw) / 2, zb + .004], [.78, .79, .81, 1])
    cyl("day", hw - .012, [0, 0, zq + .005], [0, 0, zq + .008], [.95, .93, .75, 1])   # đèn LED vòng
    cyl("day", .014, [0, 0, zq], [0, 0, zq + .006], BLUE)                             # camera QR
    for sx in (1, -1):                                   # giá đỡ camera
        cyl("day", .003, [sx * (hw - .01), 0, zb + .008], [sx * (hw - .01), 0, zq + .008], STEEL)
    for sx in (1, -1):                                   # gối động cơ 2 bên
        box("day", [.03, .02, .03], [0, sx * (tw - .045), zb + .038], STEEL)
    box("day", [.09, .065, .035], [.15, .08, zb + .043], [.20, .30, .55, 1])          # pin LiFePO4
    box("day", [.06, .045, .02], [.15, -.11, zb + .028], CHAR)                       # driver ZLAC
    box("day", [.05, .04, .04], [-.15, -.13, zb + .048], [.35, .36, .40, 1])          # máy nén
    cyl("day", .032, [-.21, .12, .10], [-.05, .12, .10], [.55, .57, .6, 1])           # bình khí
    box("day", [.008, .012, .012], [-.04, .12, .10], BLUE)                           # cảm biến áp
    box("day", [.02, .015, .006], [0, 0, zq + .032], BLUE)                           # IMU (trên hốc camera)
    a, b = list(cy["base"]), [cy["base"][0], -.08, .275]       # chốt đáy -> chốt đầu cần (khay nằm ngang)
    cyl("day", cy["bore"] / 2 + .006, a, [a[0], a[1] + (b[1] - a[1]) * .7, a[2] + (b[2] - a[2]) * .7], [.70, .72, .75, 1])
    cyl("day", .006, [a[0], a[1] + (b[1] - a[1]) * .7, a[2] + (b[2] - a[2]) * .7], b, [.88, .89, .9, 1])
    for sx in (1, -1):                                   # cản va + ToF + tiếp điểm sạc
        box("day", [.012, Wd / 2 - .01, .035], [sx * (L / 2 + .008), 0, zb + .05], RED)
        box("day", [.008, .03, .012], [sx * (L / 2 + .02), 0, se["tof_z"]], BLUE)
    for sy in (.08, -.08):
        box("day", [.004, .02, .006], [L / 2 + .016, sy, zb + .007], COPPER)
    # --- tầng mạch: tấm mica, Raspberry Pi 5, STM32, hạ áp, van điện từ
    zm = .15
    box("mach", [.2, .17, .003], [0, 0, zm], ACRYL)
    for sx in (1, -1):
        for sy in (1, -1):
            cyl("mach", .004, [sx * .18, sy * .15, zb + .01], [sx * .18, sy * .15, zm], STEEL)
    box("mach", [.043, .028, .003], [.08, .06, zm + .006], PCB)                      # Pi 5
    box("mach", [.012, .012, .008], [.06, .07, zm + .015], STEEL)
    box("mach", [.035, .025, .003], [.08, -.07, zm + .006], [.12, .2, .45, 1])       # STM32
    box("mach", [.02, .015, .008], [-.06, .08, zm + .011], [.85, .7, .2, 1])         # hạ áp 5 V
    box("mach", [.02, .015, .008], [-.06, .03, zm + .011], [.85, .7, .2, 1])
    box("mach", [.025, .012, .015], [-.1, -.08, zm + .018], [.25, .25, .3, 1])       # van 3/2
    # --- vỏ thân: 4 vách + nắp có lỗ cho xi lanh, đèn trạng thái, nút dừng khẩn
    hz = (zt - zb) / 2
    zc = (zt + zb) / 2
    box("vo", [L / 2, .006, hz], [0, Wd / 2 - .006, zc], CHAR)
    box("vo", [L / 2, .006, hz], [0, -Wd / 2 + .006, zc], CHAR)
    box("vo", [.006, Wd / 2, hz], [L / 2 - .006, 0, zc], CHAR)
    box("vo", [.006, Wd / 2, hz], [-L / 2 + .006, 0, zc], CHAR)
    box("vo", [L / 2, .1, .004], [0, .12, zt], [.24, .24, .27, 1])
    box("vo", [L / 2, .05, .004], [0, -.17, zt], [.24, .24, .27, 1])
    hx = cy["base"][0]                                   # lỗ nắp 80 x 140 mm ngay trên xi lanh
    box("vo", [(L / 2 - hx - .04) / 2, .07, .004], [(L / 2 + hx + .04) / 2, -.05, zt], [.24, .24, .27, 1])
    box("vo", [(L / 2 + hx - .04) / 2, .07, .004], [(-L / 2 + hx - .04) / 2, -.05, zt], [.24, .24, .27, 1])
    for sy in (1, -1):
        box("vo", [L / 2 - .06, .003, .008], [0, sy * (Wd / 2 + .002), zt - .03], [.2, .9, .4, 1])
    cyl("vo", .022, [-L / 2, -.14, .165], [-L / 2 - .01, -.14, .165], [.95, .78, .1, 1])
    cyl("vo", .016, [-L / 2 - .01, -.14, .165], [-L / 2 - .03, -.14, .165], [.85, .08, .08, 1])
    # --- bản lề: 2 gối đỡ, trục, công tắc khay hạ hết
    pz = tr["pivot_z"]
    for sx in (1, -1):
        box("banle", [.015, .025, (pz - zt) / 2 + .01], [sx * (s / 2 - .05), yh, (zt + pz) / 2], STEEL)
    cyl("banle", .012, [-s / 2 + .03, yh, pz], [s / 2 - .03, yh, pz], STEEL)
    box("banle", [.01, .008, .04], [0, s / 2 - .08, zt + .04], BLUE)
    # --- khay + gờ + 2 cảm biến có kiện + gối đầu cần
    zk = pz + .03
    yk = yh + s / 2 - tr["hinge_inset"]
    t, lip = tr["thickness"], tr["lip"]
    box("khay", [s / 2, s / 2, t / 2], [0, yk, zk], WHITE)
    for sx in (1, -1):
        box("khay", [.008, s / 2, lip / 2], [sx * (s / 2 - .008), yk, zk + t / 2 + lip / 2], RED)
        box("khay", [.012, .004, .008], [sx * se["parcel_x"], yk + s / 2 - .036, zk + t / 2 + .015], BLUE)
    box("khay", [s / 2, .008, lip / 2], [0, yk + s / 2 - .008, zk + t / 2 + lip / 2], RED)
    box("khay", [.02, .02, .015], [0, yh + cy["anchor_from_hinge"], zk - t / 2 - .015], STEEL)
    return P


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
    anchors = {}
    for k, (grp, typ, size, pos, rgba, ft) in enumerate(parts(cfg)):
        dz = LIFT.get(grp, 0.0)
        g = spec.worldbody.add_geom(type=typ, size=size, rgba=rgba, contype=0, conaffinity=0)
        if ft is not None:
            g.fromto = [ft[0], ft[1], ft[2] + dz, ft[3], ft[4], ft[5] + dz]
        else:
            g.pos = [pos[0], pos[1], pos[2] + dz]
        anchors.setdefault(grp, []).append(k)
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
    labels = [  # (tên, điểm 3D)
        ("Khay lật 520 × 520 + gờ chắn 3 phía", [.0, .25, z("khay", .33)]),
        ("2 cảm biến có kiện trên gờ trái", [.13, .26, z("khay", .32)]),
        ("Bản lề mép phải: 2 gối + trục Ø24", [-.21, yh, z("banle", .25)]),
        ("Công tắc khay hạ hết", [0, .18, z("banle", .25)]),
        ("Vỏ thân thép sơn, nắp hở cho xi lanh", [.25, -.1, z("vo", .2)]),
        ("Dải đèn trạng thái", [0, .222, z("vo", .18)]),
        ("Nút dừng khẩn (mặt sau)", [-.28, -.14, z("vo", .165)]),
        ("Tầng mạch: Raspberry Pi 5, STM32, hạ áp, van khí", [.08, .06, z("mach", .16)]),
        ("Pin LiFePO4 24 V 10 Ah", [.15, .08, z("day", .08)]),
        ("Xi lanh khí nén Ø25", [cfg["cylinder"]["base"][0], -.06, z("day", .17)]),
        ("Camera QR + đèn LED vòng, nhìn xuống qua lỗ tấm đáy", [0, 0, z("day", cfg["sensors"]["qr_cam_z"])]),
        ("Bình khí 0.5 l + máy nén", [-.15, .12, z("day", .1)]),
        ("Cản va + ToF trước / sau", [.26, 0, z("day", .1)]),
        ("Tấm đáy + driver động cơ", [.15, -.11, z("day", .06)]),
        ("Bánh chủ động Ø150 (động cơ BLDC liền bánh)", [0, -(cfg["wheels"]["track"] / 2 + .16), .075]),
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
