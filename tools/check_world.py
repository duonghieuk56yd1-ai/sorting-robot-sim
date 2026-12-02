#!/usr/bin/env python3
"""Kiểm tra world: thả kiện thử lên lỗ và lên làn, đo tốc độ mô phỏng, chụp ảnh vào media/images/.

Chạy:  MUJOCO_GL=glfw python3 tools/check_world.py [--no-render]
"""
import argparse
import json
import time
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def add_parcel(spec, name, xy, z, half=(0.15, 0.1, 0.08), rgba=(0.72, 0.55, 0.36, 1)):
    b = spec.worldbody.add_body(name=name, pos=[xy[0], xy[1], z])
    b.add_freejoint()
    b.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=list(half), rgba=list(rgba), mass=2.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-render", action="store_true")
    args = ap.parse_args()

    gm = json.loads((ROOT / "maps/grid_map.json").read_text(encoding="utf-8"))
    fz = gm["floor_z"]
    hole = gm["holes"][0]
    lane_xy = gm["columns"][0]["entry_xy"]

    spec = mujoco.MjSpec.from_file(str(ROOT / "models/scene.xml"))
    add_parcel(spec, "p_hole", hole["xy"], fz + 0.4)
    add_parcel(spec, "p_lane", lane_xy, fz + 0.4, rgba=(0.3, 0.5, 0.9, 1))
    belt = spec.geom(f"belt_{gm['pickups'][len(gm['pickups']) // 2]['conveyor']}")   # kiện thử đặt giữa 1 băng tải
    add_parcel(spec, "p_belt", (belt.pos[0], belt.pos[1]), fz + gm["conveyor"]["height"] + 0.3, rgba=(0.9, 0.4, 0.2, 1))
    m = spec.compile()
    d = mujoco.MjData(m)

    n = int(3.0 / m.opt.timestep)
    t0 = time.perf_counter()
    for _ in range(n):
        mujoco.mj_step(m, d)
    wall = time.perf_counter() - t0
    z_hole = d.body("p_hole").xpos[2]
    z_lane = d.body("p_lane").xpos[2]
    print(f"geom: {m.ngeom}   3 s mô phỏng mất {wall:.2f} s thực ({3.0 / wall:.0f}x thời gian thực)")
    print(f"Kiện thả trên lỗ {hole['id']}: z = {z_hole:.2f} m  ->  {'RƠI VÀO BAO' if z_hole < fz - 0.5 else 'LỖI: không rơi'}")
    print(f"Kiện thả trên làn:        z = {z_lane:.2f} m  ->  {'NẰM TRÊN SÀN' if abs(z_lane - fz - 0.08) < 0.02 else 'LỖI'}")
    z_belt = d.body("p_belt").xpos[2]
    print(f"Kiện đặt trên băng tải:   z = {z_belt:.2f} m  ->  "
          f"{'NẰM TRÊN BĂNG' if abs(z_belt - fz - gm['conveyor']['height'] - 0.08) < 0.02 else 'LỖI'}")

    if args.no_render:
        return
    out = ROOT / "media/images"
    import matplotlib.pyplot as plt
    with mujoco.Renderer(m, 1080, 1920) as r:
        opt = mujoco.MjvOption()
        for cam in ("top", "overview"):
            r.update_scene(d, camera=cam, scene_option=opt)
            plt.imsave(out / f"world_{cam}.png", r.render())
        # cận cảnh một cột: lỗ, bao hứng dưới sàn, trạm sạc
        cam = mujoco.MjvCamera()
        cam.lookat[:] = [hole["xy"][0] + 0.4, hole["xy"][1] - 1.5, fz - 0.4]
        cam.distance, cam.azimuth, cam.elevation = 7.0, 60, -28
        r.update_scene(d, camera=cam, scene_option=opt)
        plt.imsave(out / "world_column.png", r.render())
        # cận cảnh khu nhận hàng (15 băng tải) và dock trong khu sạc
        for name, item, dist, az, el in (("pickup", gm["pickups"][len(gm["pickups"]) // 2], 10, -110, -32),
                                         ("depot", gm["chargers"][0], 4.5, -135, -30)):
            cam.lookat[:] = [item["xy"][0], item["xy"][1] - (1 if name == "pickup" else 0), fz]
            cam.distance, cam.azimuth, cam.elevation = dist, az, el
            r.update_scene(d, camera=cam, scene_option=opt)
            plt.imsave(out / f"world_{name}.png", r.render())
    print(f"Ảnh: {out}/world_*.png")


if __name__ == "__main__":
    main()
