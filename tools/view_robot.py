#!/usr/bin/env python3
"""Xem riêng robot AGV và xuất ảnh cấu tạo.

Chạy:  python3 tools/view_robot.py --view          # cửa sổ: robot trên nền trơn, thân trong suốt, khay tự lật / hạ
       python3 tools/view_robot.py --view --solid  # thân đặc
       MUJOCO_GL=glfw python3 tools/view_robot.py  # xuất ảnh vào media/images/robot/
Ảnh: cau_tao.png (có chú thích bộ phận), truoc.png (khay ngang / khay lật), canh.png, tren.png, gam.png, toan_canh.png,
     cam_bien_truoc.png, cam_bien_sau.png, cam_bien_gam.png (vị trí cảm biến), bo_tri_cam_bien.png (bản vẽ 2D vùng nhìn)
"""
import argparse
import math
import time
from pathlib import Path

import matplotlib.pyplot as plt
import mujoco
import mujoco.viewer
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "media/images/robot"
W, H = 1600, 1000


def build(xray):
    spec = mujoco.MjSpec.from_file(str(ROOT / "models/robot/robot.xml"))
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.visual.global_.offwidth, spec.visual.global_.offheight = W, H
    spec.visual.headlight.ambient = [0.35, 0.35, 0.35]
    spec.visual.headlight.diffuse = [0.45, 0.45, 0.45]
    tex = spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
                           builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT, rgb1=[0.95, 0.95, 0.96], rgb2=[0.78, 0.79, 0.82],
                           width=256, height=256)
    del tex
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[4, 4, 0.1], rgba=[0.55, 0.56, 0.58, 1])
    spec.worldbody.add_light(pos=[1.5, -1.5, 3], dir=[-0.4, 0.4, -1], diffuse=[0.5, 0.5, 0.5], castshadow=True)
    spec.worldbody.add_light(pos=[-1.5, 1.5, 3], dir=[0.4, -0.4, -1], diffuse=[0.25, 0.25, 0.25], castshadow=False)
    m = spec.compile()
    if xray:                                            # thân + nắp trong suốt để thấy xi lanh, bánh
        body = m.body("agv").id
        for g in range(m.ngeom):
            if m.geom_bodyid[g] == body and m.geom(g).name.startswith("chassis"):   # khối va chạm (đã ẩn)
                m.geom_rgba[g][3] = 0.22
        m.geom_rgba[m.geom("tray").id][3] = 0.45                # khay mờ để thấy xi lanh khi nhìn từ trên
    return m, mujoco.MjData(m)


def cyl_ids(m):
    """Các xi lanh (cyl, cyl2): dùng chung 1 van nên luôn đặt cùng 1 áp."""
    return [i for i in range(m.nu) if m.actuator(i).name in ("cyl", "cyl2")]


def settle(m, d, cyl, steps=1500):
    for a in cyl_ids(m):
        d.ctrl[a] = cyl
    for _ in range(steps):
        mujoco.mj_step(m, d)


def camera(lookat, dist, az, el):
    c = mujoco.MjvCamera()
    c.lookat[:], c.distance, c.azimuth, c.elevation = lookat, dist, az, el
    return c


def project(r, p):
    """Chiếu điểm 3D lên ảnh theo camera của lần update_scene gần nhất."""
    cam = r.scene.camera[0]
    pos, fwd, up = np.array(cam.pos), np.array(cam.forward), np.array(cam.up)
    right = np.cross(fwd, up)
    v = np.asarray(p) - pos
    z = v @ fwd
    x, y = (v @ right) / z * cam.frustum_near, (v @ up) / z * cam.frustum_near
    half_w = (cam.frustum_top - cam.frustum_bottom) / 2 * W / H
    u = (x - (cam.frustum_center - half_w)) / (2 * half_w) * W
    vv = (cam.frustum_top - y) / (cam.frustum_top - cam.frustum_bottom) * H
    return u, vv


def _label(ax, name, u, v, tx, ty, ha):
    ax.annotate(name, xy=(u, v), xytext=(tx * W, ty * H), fontsize=14, color="#2A2A2E", weight="bold",
                ha=ha, va="center", bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="#9E1218", lw=1.2),
                arrowprops=dict(arrowstyle="-|>", color="#9E1218", lw=1.5, shrinkA=0, shrinkB=2))
    ax.plot(u, v, "o", color="#9E1218", ms=5)


def export():
    OUT.mkdir(parents=True, exist_ok=True)
    m, d = build(xray=True)
    settle(m, d, 0.0)
    P = m.actuator_ctrlrange[m.actuator("cyl").id][1]
    g = lambda name: d.geom_xpos[m.geom(name).id].copy()
    b = lambda name: d.xpos[m.body(name).id].copy()
    s = lambda name: d.site_xpos[m.site(name).id].copy()
    barrel, rod = b("cyl_barrel"), s("rod_tip")
    cam = camera([0.0, 0.0, 0.17], 1.3, 160, -24)
    with mujoco.Renderer(m, H, W) as r:
        r.update_scene(d, cam)
        cpos = np.array(r.scene.camera[0].pos)
        wheel = min(("wheel_l", "wheel_r"), key=lambda n: np.linalg.norm(b(n) - cpos))   # bánh phía camera
        led = [g_ for g_ in range(m.ngeom) if m.geom_rgba[g_][1] > 0.8 and m.geom_rgba[g_][0] < 0.3]
        led_p = min((d.geom_xpos[i] for i in led), key=lambda p_: np.linalg.norm(p_ - cpos))
        tray_c = g("tray")
        parts = [   # (tên, điểm 3D, vị trí chữ theo tỉ lệ ảnh, căn trái / phải)
            ("Khay lật 0.52 × 0.52 m (mặt khay cao 0.31 m)", tray_c + [-0.05, 0.1, 0.01], (0.04, 0.12), "left"),
            ("Gờ chắn trước / sau / trái (mép phải để trống)", g("lip_f") + [0, -0.18, 0.0], (0.97, 0.12), "right"),
            ("Bản lề ở mép phải: khay chỉ lật sang phải", b("tray") + [-0.1, 0, 0], (0.97, 0.26), "right"),
            ("2 xi lanh khí nén Ø20, 6 bar, hành trình 108 mm", barrel + (rod - barrel) * 0.3, (0.04, 0.34), "left"),
            ("Pin 8S2P: 16 cell LiFePO4 32700", [0.14, 0.06, 0.11], (0.97, 0.38), "right"),
            ("Động cơ BLDC có hộp số", [0, 0.11, 0.105], (0.04, 0.6), "left"),
            ("Cần piston, đầu cần nối dưới khay", barrel + (rod - barrel) * 0.8, (0.04, 0.22), "left"),
            ("Bánh chủ động Ø150 (vi sai, 2 bánh)", b(wheel), (0.97, 0.50), "right"),
            ("Dải đèn trạng thái", led_p, (0.04, 0.48), "left"),
            ("Cản va trước / sau", [0.258, -0.12, 0.085], (0.04, 0.70), "left"),
            ("Cảm biến khoảng cách ToF", s("tof_f") + [-0.01, 0, 0], (0.97, 0.66), "right"),
            ("Bi đỡ Ø40 trước / sau", g("caster_f"), (0.97, 0.86), "right"),
            ("Khung nhôm định hình 20×20, sàn nhựa (0.50 × 0.44 m)", [0.24, 0.21, 0.2], (0.04, 0.86), "left"),
        ]
        img = r.render()
        fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
        ax = fig.add_axes([0, 0, 1, 1])
        ax.imshow(img)
        ax.axis("off")
        pts = [(name, *project(r, p)) for name, p, _, _ in parts]
        u_mid = float(np.median([u for _, u, _ in pts]))
        for side, ha, x_txt in (("L", "left", 0.04), ("R", "right", 0.97)):
            group = sorted([q for q in pts if (q[1] < u_mid) == (side == "L")], key=lambda q: q[2])
            ys = np.linspace(0.12, 0.88, len(group)) if len(group) > 1 else [0.5]
            for (name, u, v), ty in zip(group, ys):
                _label(ax, name, u, v, x_txt, ty, ha)
        ax.text(0.5 * W, 0.04 * H, "AGV phân loại: dẫn động vi sai, khay lật 1 phía bằng xi lanh khí nén — 30 kg",
                ha="center", fontsize=17, weight="bold", color="#2A2A2E")
        ax.text(0.5 * W, 0.965 * H, "Khung nhôm hở nên thấy được pin, động cơ, xi lanh bên trong. Camera đọc QR nhìn xuống qua lỗ sàn (xem gam.png).",
                ha="center", fontsize=12, color="#555")
        fig.savefig(OUT / "cau_tao.png")
        plt.close(fig)

        # mặt trước: 3 trạng thái khay
        imgs = []
        for cyl, label in ((0.0, "Xả khí: khay nằm ngang (cần rút hết)"),
                           (P, "Cấp khí 6 bar: cần đẩy 108 mm → khay lật sang phải 40°")):
            settle(m, d, cyl)
            r.update_scene(d, camera([0, 0, 0.2], 1.3, 180, -6))
            im = r.render()[220:880, 380:1220]
            imgs.append((im, label))
        fig, axs = plt.subplots(1, 2, figsize=(16, 6.6), dpi=100)
        for a, (im, label) in zip(axs, imgs):
            a.imshow(im)
            a.set_title(label, fontsize=15, weight="bold", color="#2A2A2E")
            a.axis("off")
        fig.tight_layout()
        fig.savefig(OUT / "truoc.png")
        plt.close(fig)

        # các hình chiếu khác (thân đặc) + gầm xe
        m2, d2 = build(xray=False)
        settle(m2, d2, 0.0)
    with mujoco.Renderer(m2, H, W) as r2:
        for name, cam in (("canh", camera([0, 0, 0.18], 1.3, 90, -4)),
                          ("tren", camera([0, 0, 0.2], 1.3, 90, -89)),
                          ("toan_canh", camera([0, 0, 0.17], 1.4, 135, -25))):
            r2.update_scene(d2, cam)
            plt.imsave(OUT / f"{name}.png", r2.render())
        # gầm xe: nhìn từ dưới lên (ẩn nền) để thấy 2 bánh, 2 bi đỡ, camera QR
        opt = mujoco.MjvOption()
        plane = [i for i in range(m2.ngeom) if m2.geom_type[i] == mujoco.mjtGeom.mjGEOM_PLANE][0]
        m2.geom_rgba[plane][3] = 0.0
        r2.update_scene(d2, camera([0, 0, 0.05], 1.2, 90, 75), scene_option=opt)
        img = r2.render()
        g2 = lambda name: d2.geom_xpos[m2.geom(name).id].copy()
        b2 = lambda name: d2.xpos[m2.body(name).id].copy()
        fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
        ax = fig.add_axes([0, 0, 1, 1])
        ax.imshow(img)
        ax.axis("off")
        for name, p, tx, ty, ha in (("Bánh chủ động trái", b2("wheel_l"), 0.04, 0.18, "left"),
                                    ("Bánh chủ động phải", b2("wheel_r"), 0.04, 0.82, "left"),
                                    ("Bi đỡ trước", g2("caster_f"), 0.97, 0.35, "right"),
                                    ("Bi đỡ sau", g2("caster_b"), 0.04, 0.5, "left"),
                                    ("Camera QR trên giá, nhìn qua lỗ sàn đỡ", [0, 0, 0.04], 0.97, 0.65, "right")):
            u, v = project(r2, p)
            _label(ax, name, u, v, tx, ty, ha)
        ax.text(0.5 * W, 0.05 * H, "Gầm xe (nhìn từ dưới lên)", ha="center", fontsize=17, weight="bold", color="#2A2A2E")
        fig.savefig(OUT / "gam.png")
        plt.close(fig)
    export_sensors()
    print(f"Ảnh: {OUT}/ (cau_tao, truoc, canh, tren, gam, toan_canh, cam_bien_*, bo_tri_cam_bien)")


def _labelled(r, img, labels, title, out):
    fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.imshow(img)
    ax.axis("off")
    pts = [(name, *project(r, p)) for name, p in labels]
    u_mid = float(np.median([u for _, u, _ in pts]))
    for side, ha, x_txt in (("L", "left", 0.03), ("R", "right", 0.97)):
        group = sorted([q for q in pts if (q[1] < u_mid) == (side == "L")], key=lambda q: q[2])
        ys = np.linspace(0.14, 0.88, len(group)) if len(group) > 1 else [0.5]
        for (name, u, v), ty in zip(group, ys):
            _label(ax, name, u, v, x_txt, ty, ha)
    ax.text(0.5 * W, 0.05 * H, title, ha="center", fontsize=17, weight="bold", color="#2A2A2E")
    fig.savefig(OUT / out)
    plt.close(fig)


def export_sensors():
    """Ảnh vị trí cảm biến: 2 góc nhìn trên (trước, sau), 1 góc nhìn gầm; thân trong suốt."""
    m, d = build(xray=True)
    settle(m, d, 0.0)
    s = lambda name: d.site_xpos[m.site(name).id].copy()
    g = lambda name: d.geom_xpos[m.geom(name).id].copy()
    opt = mujoco.MjvOption()
    opt.flags[mujoco.mjtVisFlag.mjVIS_RANGEFINDER] = 0          # ẩn tia đo của rangefinder
    reed = [i for i in range(m.ngeom) if m.geom_bodyid[i] == m.body("cyl_barrel").id and m.geom_size[i][0] < 0.005]
    with mujoco.Renderer(m, H, W) as r:
        r.update_scene(d, camera([0.02, 0.0, 0.17], 1.25, 150, -28), scene_option=opt)
        _labelled(r, r.render(), [
            ("ToF 8×8 vùng phía trước (VL53L5CX)", s("tof_f")),
            ("2 tiếp điểm sạc", [0.268, -0.08, 0.043]),
            ("2 cảm biến có kiện trên gờ trái khay", s("parcel_f")),
            ("Công tắc khay hạ hết", [0.0, 0.18, 0.27]),
            ("2 công tắc từ trên xi lanh (rút hết / đẩy hết)", d.geom_xpos[reed[1]].copy()),
            ("Cảm biến áp suất bình khí", [-0.04, 0.12, 0.10]),
            ("IMU trên trục quay, trên giá camera", s("imu")),
            ("Cản va có công tắc hành trình", [0.258, 0.12, 0.085]),
            ("Encoder trong động cơ bánh", d.xpos[m.body("wheel_r").id].copy()),
        ], "Bố trí cảm biến – nhìn từ phía trước bên phải (cảm biến màu xanh dương)", "cam_bien_truoc.png")
        r.update_scene(d, camera([-0.02, 0.0, 0.15], 1.25, -20, -18), scene_option=opt)
        _labelled(r, r.render(), [
            ("ToF 8×8 vùng phía sau (chạy lùi)", s("tof_b")),
            ("Nút dừng khẩn", [-0.28, -0.14, 0.165]),
            ("Cản va sau có công tắc hành trình", [-0.258, 0.12, 0.085]),
            ("Bình khí 0.5 l + cảm biến áp", [-0.13, 0.12, 0.10]),
            ("Dải đèn báo trạng thái", [0.0, 0.222, 0.18]),
        ], "Bố trí cảm biến – nhìn từ phía sau", "cam_bien_sau.png")
        plane = [i for i in range(m.ngeom) if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_PLANE][0]
        m.geom_rgba[plane][3] = 0.0
        r.update_scene(d, camera([0, 0, 0.05], 1.15, 90, 80), scene_option=opt)
        _labelled(r, r.render(), [
            ("Hụt sàn trước trái", s("cliff_fl")), ("Hụt sàn trước phải", s("cliff_fr")),
            ("Hụt sàn sau trái", s("cliff_bl")), ("Hụt sàn sau phải", s("cliff_br")),
            ("Camera QR + đèn LED vòng (trên giá, cao 115 mm)", [0, 0, 0.04]),
        ], "Gầm xe: 4 cảm biến hụt sàn ở 4 góc, camera QR ở tâm", "cam_bien_gam.png")
    drawing()


def drawing():
    """Bản vẽ 2D (hình chiếu bằng + hình chiếu cạnh) với vùng nhìn của từng cảm biến, kích thước mm."""
    import yaml
    from matplotlib.patches import Circle, Polygon, Rectangle, Wedge
    cfg = yaml.safe_load((ROOT / "config/robot.yaml").read_text(encoding="utf-8"))
    ch, se, tr = cfg["chassis"], cfg["sensors"], cfg["tray"]
    L, Wd = ch["length"], ch["width"]
    BLUE, RED_, GREY = "#1F73D9", "#9E1218", "#555"
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(17, 8.5), dpi=100, gridspec_kw={"width_ratios": [1.15, 1]})
    # --- hình chiếu bằng: ô lưới 0.8 m, thân, bánh, cảm biến, vùng nhìn ---
    a1.add_patch(Rectangle((-0.4, -0.4), 0.8, 0.8, fc="#F4F4F5", ec="#BBB", ls="--"))
    a1.text(-0.39, 0.37, "ô lưới 800 × 800", fontsize=10, color=GREY)
    a1.add_patch(Wedge((L / 2 + 0.017, 0), 0.75, -22.5, 22.5, fc=BLUE, alpha=0.10, ec=BLUE))
    a1.add_patch(Wedge((-L / 2 - 0.017, 0), 0.75, 157.5, 202.5, fc=BLUE, alpha=0.10, ec=BLUE))
    a1.add_patch(Rectangle((-L / 2, -Wd / 2), L, Wd, fc="#D9D9DC", ec="#2A2A2E", lw=1.5))
    a1.add_patch(Rectangle((-tr["size"] / 2, -tr["size"] / 2), tr["size"], tr["size"], fc="none", ec=GREY, ls=":", lw=1.2))
    for sy in (1, -1):
        a1.add_patch(Rectangle((-0.075, sy * 0.18 - 0.0175), 0.15, 0.035, fc="#222"))
    a1.plot([-0.26, 0.26], [-0.24, -0.24], color=RED_, lw=3)
    a1.text(0, -0.265, "bản lề khay – phía đổ hàng (phải)", ha="center", va="top", fontsize=10, color=RED_)
    for sx in (1, -1):
        a1.add_patch(Rectangle((sx * (L / 2 + 0.008) - 0.008, -0.03), 0.016, 0.06, fc=BLUE))
        for sy in (1, -1):
            a1.add_patch(Rectangle((sx * se["cliff_x"] - 0.012, sy * se["cliff_y"] - 0.01), 0.024, 0.02, fc=BLUE))
        a1.add_patch(Rectangle((sx * se["parcel_x"] - 0.012, 0.236), 0.024, 0.008, fc=BLUE))
    a1.add_patch(Circle((0, 0), 0.022, fc=BLUE))
    qv = se["qr_cam_z"] * math.tan(math.radians(se["qr_fov_deg"] / 2))              # nửa vùng camera nhìn trên sàn
    a1.add_patch(Rectangle((-qv, -qv), 2 * qv, 2 * qv, fc=BLUE, alpha=0.10, ec=BLUE, ls="--"))   # vùng camera nhìn
    a1.add_patch(Rectangle((-se["qr_well"] / 2, -se["qr_well"] / 2), se["qr_well"], se["qr_well"], fc="none",
                           ec="#2A2A2E", lw=1))                                          # hốc camera
    a1.add_patch(Rectangle((-0.04, -0.04), 0.08, 0.08, fc="none", ec="#2A2A2E", ls=":", lw=1))   # mã QR 80 mm
    for xy, t, ha in (((0.42, 0.2), "ToF trước\n45° × 45°, đến 1.2 m", "left"),
                      ((-0.42, 0.2), "ToF sau\n(lùi ra khỏi máng, dock)", "right"),
                      ((-0.2, 0.1), f"Camera QR trên giá ở tâm:\nthấy {2 * qv * 1000:.0f} × {2 * qv * 1000:.0f} trên sàn", "left"),
                      ((0.27, -0.2), "Hụt sàn ×4\n(215, ±190)", "left"),
                      ((0.0, 0.30), "Có kiện ×2 trên gờ trái, chiếu sang phải", "center")):
        a1.text(*xy, t, ha=ha, fontsize=10.5, color=BLUE, weight="bold")
    a1.annotate("", (-L / 2, -0.33), (L / 2, -0.33), arrowprops=dict(arrowstyle="<->", color=GREY))
    a1.text(0, -0.345, "500", ha="center", va="top", color=GREY)
    a1.annotate("", (-0.30, -Wd / 2), (-0.30, Wd / 2), arrowprops=dict(arrowstyle="<->", color=GREY))
    a1.text(-0.305, -0.06, "440", ha="right", va="center", color=GREY)
    a1.arrow(-0.05, -0.12, 0.1, 0, width=0.004, color="#2A2A2E")
    a1.text(0.0, -0.105, "chiều tiến (x)", ha="center", fontsize=9)
    a1.set_xlim(-0.8, 0.8)
    a1.set_ylim(-0.45, 0.45)
    a1.set_aspect("equal")
    a1.set_title("Hình chiếu bằng", fontsize=15, weight="bold")
    a1.axis("off")
    # --- hình chiếu cạnh (nhìn từ bên phải): độ cao lắp, tia ToF chúc 5°, tia hụt sàn ---
    a2.axhline(0, color="#888", lw=2)
    a2.add_patch(Rectangle((0.4, -0.05), 0.4, 0.05, fc="white", ec="#888", hatch="//"))
    a2.text(0.6, -0.07, "lỗ thả / mép sàn", ha="center", va="top", fontsize=10, color=GREY)
    a2.add_patch(Rectangle((-L / 2, ch["bottom"]), L, ch["top"] - ch["bottom"], fc="#D9D9DC", ec="#2A2A2E", lw=1.5))
    a2.add_patch(Rectangle((-tr["size"] / 2, 0.293), tr["size"], 0.015, fc="white", ec="#2A2A2E"))
    a2.add_patch(Circle((0, 0.075), 0.075, fc="#222"))
    for sx in (1, -1):
        a2.add_patch(Rectangle((sx * (L / 2 + 0.008) - 0.012, 0.05), 0.024, 0.07, fc=RED_))
        x0 = sx * (L / 2 + 0.017)
        a2.add_patch(Rectangle((x0 - 0.008, se["tof_z"] - 0.012), 0.016, 0.024, fc=BLUE))
        a2.add_patch(Polygon([(x0, se["tof_z"]), (x0 + sx * 0.55, se["tof_z"] + 0.55 * math.tan(math.radians(17.5))),
                              (x0 + sx * se["tof_z"] / math.tan(math.radians(27.5)), 0)], fc=BLUE, alpha=0.12, ec=BLUE))
        a2.plot([sx * se["cliff_x"]] * 2, [ch["bottom"], 0], color=BLUE, lw=2)
        a2.add_patch(Rectangle((sx * se["cliff_x"] - 0.012, ch["bottom"] - 0.008), 0.024, 0.008, fc=BLUE))
    # camera QR trên giá ở tâm, nhìn xuống: hình nón nhìn chạm sàn rộng 2 * qv
    zq, hw = se["qr_cam_z"], se["qr_well"] / 2
    # (bánh che tâm thân khi nhìn ngang: hốc vẽ nét đứt như đường khuất)
    a2.add_patch(Rectangle((-hw, ch["bottom"]), 2 * hw, zq + 0.02 - ch["bottom"], fc="none", ec="#2A2A2E", lw=1,
                           ls="--", zorder=5))
    a2.add_patch(Polygon([(0, zq), (qv, 0), (-qv, 0)], fc=BLUE, alpha=0.25, ec=BLUE, zorder=5))
    a2.add_patch(Rectangle((-0.014, zq), 0.028, 0.016, fc=BLUE, zorder=6))
    a2.annotate("", (-qv, -0.012), (qv, -0.012), arrowprops=dict(arrowstyle="<->", color=BLUE))
    a2.text(0.0, -0.075, f"camera QR trên giá, cao {zq * 1000:.0f}: thấy {2 * qv * 1000:.0f} mm trên sàn",
            fontsize=10, color=BLUE, weight="bold", ha="center", va="top")
    a2.annotate("", (0.62, 0), (0.62, se["tof_z"]), arrowprops=dict(arrowstyle="<->", color=GREY))
    a2.text(0.63, se["tof_z"] / 2, f"{se['tof_z'] * 1000:.0f}", va="center", color=GREY)
    a2.annotate("", (-0.62, 0), (-0.62, 0.308), arrowprops=dict(arrowstyle="<->", color=GREY))
    a2.text(-0.63, 0.15, "308", ha="right", va="center", color=GREY)
    a2.text(0.27, 0.27, "ToF chúc xuống 5°:\nthấy cả kiện rơi trên sàn", fontsize=10.5, color=BLUE, weight="bold")
    a2.text(-0.05, -0.04, "tia hụt sàn: 26 mm khi có sàn", fontsize=10, color=BLUE, ha="center", va="top")
    a2.set_xlim(-0.8, 0.85)
    a2.set_ylim(-0.14, 0.45)
    a2.set_aspect("equal")
    a2.set_title("Hình chiếu cạnh (kích thước mm)", fontsize=15, weight="bold")
    a2.axis("off")
    fig.tight_layout()
    fig.savefig(OUT / "bo_tri_cam_bien.png", bbox_inches="tight", pad_inches=0.2)
    plt.close(fig)


def view(xray):
    m, d = build(xray)
    a = m.actuator("cyl").id
    pressure = m.actuator_ctrlrange[a][1]
    with mujoco.viewer.launch_passive(m, d) as v:
        v.cam.lookat[:], v.cam.distance, v.cam.azimuth, v.cam.elevation = [0, 0, 0.18], 1.5, 150, -18
        while v.is_running():
            t0 = time.perf_counter()
            # chu kỳ 6 s: cấp khí 2 s (khay lật sang phải) rồi xả khí (khay tự hạ)
            for k in cyl_ids(m):
                d.ctrl[k] = pressure if (d.time % 6.0) < 2.0 else 0.0
            for _ in range(10):
                mujoco.mj_step(m, d)
            v.sync()
            time.sleep(max(0.0, 10 * m.opt.timestep - (time.perf_counter() - t0)))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--view", action="store_true", help="mở cửa sổ xem trực tiếp")
    ap.add_argument("--solid", action="store_true", help="thân đặc (mặc định trong suốt khi xem)")
    args = ap.parse_args()
    view(not args.solid) if args.view else export()
