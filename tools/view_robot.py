#!/usr/bin/env python3
"""Xem riêng robot AGV và xuất ảnh cấu tạo.

Chạy:  python3 tools/view_robot.py --view          # cửa sổ: robot trên nền trơn, thân trong suốt, khay tự lật / hạ
       python3 tools/view_robot.py --view --solid  # thân đặc
       MUJOCO_GL=glfw python3 tools/view_robot.py  # xuất ảnh vào media/images/robot/
Ảnh: cau_tao.png (có chú thích bộ phận), truoc.png (khay ngang / khay lật), canh.png, tren.png, gam.png, toan_canh.png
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
            if m.geom_bodyid[g] == body and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX and m.geom_size[g][0] > 0.2:
                m.geom_rgba[g][3] = 0.22
        m.geom_rgba[m.geom("tray").id][3] = 0.45                # khay mờ để thấy xi lanh khi nhìn từ trên
    return m, mujoco.MjData(m)


def settle(m, d, cyl, steps=1500):
    d.ctrl[m.actuator("cyl").id] = cyl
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
            ("Xi lanh khí nén Ø25, 6 bar, hành trình 108 mm", barrel + (rod - barrel) * 0.3, (0.04, 0.34), "left"),
            ("Cần piston, đầu cần nối dưới khay", barrel + (rod - barrel) * 0.8, (0.04, 0.22), "left"),
            ("Bánh chủ động Ø150 (vi sai, 2 bánh)", b(wheel), (0.97, 0.50), "right"),
            ("Dải đèn trạng thái", led_p, (0.04, 0.48), "left"),
            ("Cản va trước / sau", [0.258, -0.12, 0.085], (0.04, 0.70), "left"),
            ("Cảm biến khoảng cách ToF", s("tof") + [-0.01, 0, 0], (0.97, 0.66), "right"),
            ("Bi đỡ Ø40 trước / sau", g("caster_f"), (0.97, 0.86), "right"),
            ("Thân 0.50 × 0.44 m: pin, mạch, động cơ", g("chassis") + [0.12, 0.08, -0.03], (0.04, 0.86), "left"),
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
        ax.text(0.5 * W, 0.965 * H, "Thân vẽ trong suốt để thấy cơ cấu bên trong. Camera đọc QR nằm dưới gầm (xem gam.png).",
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
                                    ("Camera đọc mã QR trên sàn", [0, 0, 0.03], 0.97, 0.65, "right")):
            u, v = project(r2, p)
            _label(ax, name, u, v, tx, ty, ha)
        ax.text(0.5 * W, 0.05 * H, "Gầm xe (nhìn từ dưới lên)", ha="center", fontsize=17, weight="bold", color="#2A2A2E")
        fig.savefig(OUT / "gam.png")
        plt.close(fig)
    print(f"Ảnh: {OUT}/ (cau_tao, truoc, canh, tren, gam, toan_canh)")


def view(xray):
    m, d = build(xray)
    a = m.actuator("cyl").id
    pressure = m.actuator_ctrlrange[a][1]
    with mujoco.viewer.launch_passive(m, d) as v:
        v.cam.lookat[:], v.cam.distance, v.cam.azimuth, v.cam.elevation = [0, 0, 0.18], 1.5, 150, -18
        while v.is_running():
            t0 = time.perf_counter()
            # chu kỳ 6 s: cấp khí 2 s (khay lật sang phải) rồi xả khí (khay tự hạ)
            d.ctrl[a] = pressure if (d.time % 6.0) < 2.0 else 0.0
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
