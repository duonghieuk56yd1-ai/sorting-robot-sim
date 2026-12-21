#!/usr/bin/env python3
"""Thử 1 AGV trong kho: chạy từ trục chính xuống làn, dừng cạnh lỗ, lật khay đổ kiện xuống bao, đưa khay về ngang.

Chạy:  python3 tools/test_agv.py --view                 # xem trực tiếp
       MUJOCO_GL=glfw python3 tools/test_agv.py        # chạy ngầm, xuất media/videos/agv_drop.gif + ảnh
       python3 tools/test_agv.py --hole H045           # chọn lỗ khác
"""
import argparse
import math
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
ROBOT_XML = ROOT / "models/robot/robot.xml"   # --cad: robot_cad.xml (mesh FreeCAD)
sys.path.insert(0, str(ROOT))
from controller.agv import AgvController  # noqa: E402
from sim import load_map  # noqa: E402
from sim.grid import GridMap  # noqa: E402

PREFIX = "R01/"


def build(gm, start_xy, yaw, tray_top, parcel_size=(0.15, 0.12, 0.09)):
    spec = mujoco.MjSpec.from_file(str(ROOT / "models/scene.xml"))
    robot = mujoco.MjSpec.from_file(str(ROBOT_XML))
    fz = gm["floor_z"]
    frame = spec.worldbody.add_frame(pos=[start_xy[0], start_xy[1], fz],
                                     quat=[math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])
    spec.attach(robot, prefix=PREFIX, frame=frame)
    hx, hy, hz = parcel_size
    b = spec.worldbody.add_body(name="parcel", pos=[start_xy[0], start_xy[1], fz + tray_top + hz + 0.01])
    b.add_freejoint()
    b.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[hx, hy, hz], mass=2.0, rgba=[0.75, 0.57, 0.38, 1])
    m = spec.compile()
    return m, mujoco.MjData(m)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cad", action="store_true", help="dùng mesh FreeCAD (models/robot/robot_cad.xml)")
    ap.add_argument("--view", action="store_true")
    ap.add_argument("--hole", default="H005", help="id lỗ đích (xem maps/grid_map.json)")
    args = ap.parse_args()
    if args.cad:
        global ROBOT_XML
        ROBOT_XML = ROOT / "models/robot/robot_cad.xml"

    gm = load_map()
    G = GridMap(gm)
    import yaml
    rcfg = yaml.safe_load((ROOT / "config/robot.yaml").read_text(encoding="utf-8"))
    tray_top = rcfg["tray"]["pivot_z"] + 0.03 + rcfg["tray"]["thickness"] / 2

    hole = next(h for h in gm["holes"] if h["id"] == args.hole)
    col = next(c for c in gm["columns"] if c["id"] == hole["column"])
    di, dj = hole["drop_from"]
    # xuất phát ở hàng trục chính sát cột, cùng làn với ô thả; mặt hướng vào cột
    sj = gm["trunk_rows"][0] if col["side"] == "south" else gm["trunk_rows"][1]
    start, drop = G.xy(di, sj), G.xy(di, dj)
    yaw = -math.pi / 2 if col["side"] == "south" else math.pi / 2
    hx, hy = hole["xy"]

    m, d = build(gm, start, yaw, tray_top)
    mujoco.mj_forward(m, d)
    agv = AgvController(m, d, PREFIX, rcfg)
    # khay chỉ lật sang phải: tới ô thả, quay cho lỗ nằm bên phải, lật, hạ khay, quay lại hướng làn
    agv.wait(0.5).goto(*drop).face_right_to(hx, hy).wait(0.2).tilt().wait(0.8).level().wait(0.3).face(yaw).wait(0.5)
    fz = gm["floor_z"]
    print(f"{args.hole} ({hole['column']}, phía {hole['side']}): robot chạy {abs(dj - sj)} ô từ {(di, sj)} tới {(di, dj)}, "
          f"quay cho lỗ nằm bên phải rồi lật khay")

    def step():
        agv.update(m.opt.timestep)
        mujoco.mj_step(m, d)

    cam = mujoco.MjvCamera()
    cam.lookat[:] = [(start[0] + drop[0]) / 2, (start[1] + drop[1]) / 2, fz + 0.2]
    cam.distance, cam.azimuth, cam.elevation = 4.2, 30 if col["side"] == "south" else 210, -28

    if args.view:
        with mujoco.viewer.launch_passive(m, d) as v:
            v.cam.lookat[:], v.cam.distance = cam.lookat, cam.distance
            v.cam.azimuth, v.cam.elevation = cam.azimuth, cam.elevation
            while v.is_running():
                t0 = time.perf_counter()
                if not agv.idle() or d.time < 2:
                    for _ in range(10):
                        step()
                v.sync()
                time.sleep(max(0.0, 10 * m.opt.timestep - (time.perf_counter() - t0)))
        return

    frames, stills, max_tilt = [], {}, 0.0
    out_img, out_vid = ROOT / "media/images", ROOT / "media/videos"
    out_vid.mkdir(parents=True, exist_ok=True)
    t_drive = None
    with mujoco.Renderer(m, 540, 960) as r:
        next_f = 0.0
        while not agv.idle() and d.time < 30:
            step()
            max_tilt = max(max_tilt, abs(agv.tilt_angle()))
            if t_drive is None and agv.cmd and agv.cmd[0] == "tilt":
                t_drive = d.time
            if d.time >= next_f:
                r.update_scene(d, cam)
                img = r.render()
                frames.append(Image.fromarray(img).resize((640, 360), Image.LANCZOS))
                if agv.cmd and agv.cmd[0] == "goto" and "1_dang_chay" not in stills and d.time > 2.5:
                    stills["1_dang_chay"] = img
                if abs(agv.tilt_angle()) > math.radians(30) and "2_lat_khay" not in stills:
                    stills["2_lat_khay"] = img
                next_f += 0.1
        # cận cảnh robot (ảnh dùng cho phần cơ khí)
        x, y, _ = agv.pose()
        cam2 = mujoco.MjvCamera()
        cam2.lookat[:] = [x, y, fz + 0.18]
        cam2.distance, cam2.azimuth, cam2.elevation = 1.6, 140, -22
        r.update_scene(d, cam2)
        stills["0_robot"] = r.render()

    for tag, img in stills.items():
        Image.fromarray(img).save(out_img / f"agv_{tag}.png")
    frames[0].save(out_vid / "agv_drop.gif", save_all=True, append_images=frames[1:], duration=50, loop=0, optimize=True)

    px, py, pz = d.body("parcel").xpos
    x, y, yaw_now = agv.pose()
    in_bag = pz < fz - 0.5 and abs(px - hx) < 0.35 and abs(py - hy) < 0.35
    print(f"Robot cách ô thả {math.hypot(x - drop[0], y - drop[1]) * 100:.1f} cm, lệch hướng "
          f"{abs(math.degrees(((yaw_now - yaw) + math.pi) % (2 * math.pi) - math.pi)):.1f}° sau khi quay lại; "
          f"tới nơi + quay mất {t_drive - 0.5:.1f} s")
    print(f"Khay nghiêng tối đa {math.degrees(max_tilt):.1f}°; kiện ở z = {pz - fz:+.2f} m so với sàn  ->  "
          f"{'RƠI ĐÚNG VÀO BAO ' + args.hole if in_bag else 'LỖI: kiện không vào đúng bao'}")
    print(f"GIF: {out_vid / 'agv_drop.gif'} ({len(frames)} khung)")


if __name__ == "__main__":
    main()
