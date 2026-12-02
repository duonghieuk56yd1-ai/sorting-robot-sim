#!/usr/bin/env python3
"""Chạy cả đội 40 AGV làm việc liên tục: kiện được cấp liên tục lên 13 dãy nhận hàng, robot tự nhận việc, đi theo
luật một chiều + A* giữ chỗ ô theo thời gian, đổ vào lỗ ngẫu nhiên. In năng suất, kiểm tra va chạm.

Chạy:  python3 tools/run_fleet.py --view                     # xem trực tiếp
       MUJOCO_GL=glfw python3 tools/run_fleet.py --minutes 10 # chạy ngầm 10 phút mô phỏng, in kết quả + GIF
"""
import argparse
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
from sim.dispatch import Dispatcher  # noqa: E402
from sim.grid import GridMap  # noqa: E402
from sim.scene import build  # noqa: E402
from sim.station import Stations  # noqa: E402

CTRL_EVERY = 10             # chu kỳ điều phối = 10 bước mô phỏng (40 ms)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--view", action="store_true")
    ap.add_argument("--minutes", type=float, default=10.0)
    ap.add_argument("--gif", action="store_true", help="quay GIF toàn cảnh (chậm hơn)")
    args = ap.parse_args()

    gm = load_map()
    G = GridMap(gm)
    m, d, fleet, parcels = build(gm, parcels="pool")
    conv, stations = Conveyors(m, gm, parcels), Stations(m, gm)
    disp = Dispatcher(m, d, gm, G, fleet, conv, stations)

    def step():
        disp.step()
        for _ in range(CTRL_EVERY):
            conv.drive(d, disp.stopped)
            for r in fleet:
                r.update(d.time, d, gm["floor_z"])
            mujoco.mj_step(m, d)

    if args.view:
        with mujoco.viewer.launch_passive(m, d) as v:
            v.cam.lookat[:], v.cam.distance, v.cam.azimuth, v.cam.elevation = [4, 0, 1.5], 34, 225, -40
            while v.is_running():
                t0 = time.perf_counter()
                step()
                v.sync()
                time.sleep(max(0.0, CTRL_EVERY * m.opt.timestep - (time.perf_counter() - t0)))
        return

    T_end = args.minutes * 60
    frames = []
    cam = mujoco.MjvCamera()
    cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = [4, 0, 1.5], 34, 225, -40
    r = mujoco.Renderer(m, 360, 640) if args.gif else None
    wall0 = time.perf_counter()
    next_report, next_frame = 60.0, 0.0
    while d.time < T_end:
        step()
        if r is not None and d.time >= next_frame:
            r.update_scene(d, cam)
            frames.append(Image.fromarray(r.render()))
            next_frame += 1.0
        if d.time >= next_report:
            n = len(disp.feeder.delivered)
            print(f"t = {d.time / 60:4.1f} phút | kiện đã vào bao: {n:4d} | robot: {disp.summary()} | "
                  f"kế hoạch {disp.T.stats['plans']} (hỏng {disp.T.stats['fails']}) | "
                  f"khoảng cách nhỏ nhất 2 robot {disp.min_gap:.2f} m | {d.time / (time.perf_counter() - wall0):.1f}x", flush=True)
            next_report += 60.0
    wall = time.perf_counter() - wall0
    dl = disp.feeder.delivered
    warm = [t for t in dl if t > 120]                    # bỏ 2 phút đầu (robot đang rời dock)
    rate = len(warm) / ((T_end - 120) / 3600) if T_end > 180 else float("nan")
    print(f"\nKết quả {args.minutes:g} phút mô phỏng ({wall / 60:.1f} phút thực):")
    print(f"  kiện vào bao: {len(dl)}; năng suất ổn định (sau phút 2): {rate:.0f} kiện/giờ")
    print(f"  chuyến đổ hàng: {disp.trips}; lập kế hoạch {disp.T.stats['plans']} lần, hỏng {disp.T.stats['fails']} (tự thử lại)")
    print(f"  khoảng cách nhỏ nhất giữa 2 tâm robot: {disp.min_gap:.2f} m (thân 0.5 x 0.44 m -> < 0.45 m mới có thể chạm)")
    if frames:
        out = ROOT / "media/videos/fleet_run.gif"
        frames[0].save(out, save_all=True, append_images=frames[1:], duration=80, loop=0, optimize=True)
        print(f"  GIF: {out}")


if __name__ == "__main__":
    main()
