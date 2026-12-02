#!/usr/bin/env python3
"""Cả đội 40 AGV trong kho + 1 vòng giao hàng trọn vẹn của R01:
dock sạc -> ô nhận hàng N01 (trạm mở cửa máng, kiện rơi vào khay) -> ô thả cạnh lỗ -> quay cho lỗ nằm bên phải
-> lật khay đổ kiện xuống bao -> về lại dock.

Chạy:  python3 tools/test_fleet.py --view                 # xem trực tiếp
       MUJOCO_GL=glfw python3 tools/test_fleet.py        # chạy ngầm, in kết quả + ảnh / GIF
       python3 tools/test_fleet.py --robot R07 --lane N05 --hole H061
"""
import argparse
import math
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from sim import load_map  # noqa: E402
from sim.conveyor import Conveyors  # noqa: E402
from sim.grid import GridMap  # noqa: E402
from sim.scene import build  # noqa: E402
from sim.station import Stations  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--view", action="store_true")
    ap.add_argument("--robot", default="R01")
    ap.add_argument("--lane", default="N01", help="dãy nhận hàng")
    ap.add_argument("--hole", default="H109", help="lỗ thả")
    args = ap.parse_args()

    gm = load_map()
    G = GridMap(gm)
    fz = gm["floor_z"]
    m, d, fleet, parcels = build(gm)
    conv, stations = Conveyors(m, gm, parcels), Stations(m, gm)
    rb = next(r for r in fleet if r.name == args.robot)
    pick = next(p for p in gm["pickups"] if p["id"] == args.lane)
    hole = next(h for h in gm["holes"] if h["id"] == args.hole)
    home = G.cell(*rb.xy)

    # nhiệm vụ: các chặng, mỗi chặng xong mới sang chặng sau
    legs = [("tới ô nhận hàng " + args.lane, lambda: rb.route_to(G, tuple(pick["cell"]))),
            ("chờ kiện rơi vào khay", None),
            ("tới lỗ " + args.hole, lambda: rb.route_to(G, tuple(hole["drop_from"]))),
            ("quay cho lỗ bên phải, lật khay", lambda: rb.ctl.face_right_to(*hole["xy"]).wait(0.2).tilt().wait(0.8).level().wait(0.3)),
            ("về dock", lambda: rb.route_to(G, home))]
    state = {"leg": -1, "t_leg": 0.0, "log": []}

    def on_tray():
        for name, _ in parcels:
            p = d.body(name).xpos
            if abs(p[0] - rb.xy[0]) < 0.3 and abs(p[1] - rb.xy[1]) < 0.3 and 0.25 < p[2] - fz < 0.6:
                return name
        return None

    def mission():
        leg = state["leg"]
        done = leg >= 0 and not rb.busy() and (legs[leg][0] != "chờ kiện rơi vào khay" or (on_tray() and d.time - state["t_leg"] > 1.0))
        if leg == -1 and d.time > 0.5 or done:
            if leg >= 0:
                state["log"].append((legs[leg][0], d.time - state["t_leg"]))
            state["leg"], state["t_leg"] = leg + 1, d.time
            if state["leg"] < len(legs) and legs[state["leg"]][1]:
                if legs[state["leg"]][0].startswith("tới lỗ"):
                    state["parcel"] = on_tray()
                legs[state["leg"]][1]()

    def tray_empty(r):
        return on_tray() is None if r is rb else True

    def step(n):
        for _ in range(n):
            if state["leg"] < len(legs):
                mission()
            waiting = conv.chute_has_parcel(d)
            opened = stations.step(d, G, fleet, waiting, tray_empty)
            conv.drive(d, waiting | opened)
            for r in fleet:
                r.update(d.time, d, fz)
            mujoco.mj_step(m, d)

    cam = mujoco.MjvCamera()
    cam.lookat[:] = [6, 0, fz]
    cam.distance, cam.azimuth, cam.elevation = 34, 225, -38
    print(f"{len(fleet)} AGV; {rb.name} ở dock {home} -> {args.lane} -> {args.hole} -> về dock")
    if args.view:
        with mujoco.viewer.launch_passive(m, d) as v:
            v.cam.lookat[:], v.cam.distance, v.cam.azimuth, v.cam.elevation = cam.lookat, cam.distance, cam.azimuth, cam.elevation
            while v.is_running():
                t0 = time.perf_counter()
                step(5)
                v.sync()
                time.sleep(max(0.0, 5 * m.opt.timestep - (time.perf_counter() - t0)))
        return

    frames = []
    out_img, out_vid = ROOT / "media/images", ROOT / "media/videos"
    t_wall = time.perf_counter()
    with mujoco.Renderer(m, 540, 960) as r:
        follow = mujoco.MjvCamera()
        next_f = 0.0
        while state["leg"] < len(legs) and d.time < 120:
            step(5)
            if d.time >= next_f:
                follow.lookat[:] = [rb.xy[0], rb.xy[1], fz + 0.3]
                follow.distance, follow.azimuth, follow.elevation = 6.5, 235, -38
                r.update_scene(d, follow)
                frames.append(Image.fromarray(r.render()).resize((640, 360), Image.LANCZOS))
                next_f += 0.25
        r.update_scene(d, cam)
        Image.fromarray(r.render()).save(out_img / "fleet_40.png")
        dock = mujoco.MjvCamera()
        x0, y0 = G.xy(gm["depot"]["cols"][0], 13)
        dock.lookat[:] = [x0 + 1.2, y0, fz]
        dock.distance, dock.azimuth, dock.elevation = 9, 200, -35
        r.update_scene(d, dock)
        Image.fromarray(r.render()).save(out_img / "fleet_depot.png")
    wall = time.perf_counter() - t_wall
    frames[0].save(out_vid / "fleet_delivery.gif", save_all=True, append_images=frames[1:], duration=60, loop=0, optimize=True)

    for name, dt in state["log"]:
        print(f"  {name:32s} {dt:5.1f} s")
    pn = state.get("parcel")
    if pn:
        px, py, pz = d.body(pn).xpos
        ok = pz < fz - 0.5 and abs(px - hole["xy"][0]) < 0.35 and abs(py - hole["xy"][1]) < 0.35
        print(f"Kiện {pn}: {'RƠI ĐÚNG VÀO BAO ' + args.hole if ok else 'LỖI: không vào đúng bao'} (z = {pz - fz:+.2f} m)")
    else:
        print("LỖI: robot không nhận được kiện")
    dist = math.hypot(*(rb.xy - G.xy(*home)))
    print(f"Robot về dock lệch {dist * 100:.1f} cm. Mô phỏng {d.time:.0f} s mất {wall:.0f} s thực "
          f"({d.time / wall:.1f}x, có quay GIF)")


if __name__ == "__main__":
    main()
