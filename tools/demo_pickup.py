#!/usr/bin/env python3
"""Demo khu nhận hàng.

- 15 băng tải chạy, kiện trượt xuống máng dốc và dừng ở cửa treo cuối máng.
- Ở dãy cuối (N15) có 3 robot giả xếp hàng. Khi robot đầu đứng ở ô nhận hàng, trạm làm 1 chu trình nhả kiện:
  mở cửa -> kiện trượt vào khay -> robot lùi ra -> đóng cửa (đóng sau khi robot ra để cửa không đè kiện cao). Cảm biến quang ở máng báo máng đã có kiện thì băng dừng,
  nên mỗi máng chỉ có 1 kiện chờ; máng trống thì băng chạy tiếp đưa kiện sau xuống.
- Robot đã có kiện né sang dãy bên cạnh rồi chạy về phía trục chính; robot sau tiến lên ô nhận hàng.

Robot thật chưa làm nên robot giả là khối có khay, di chuyển bằng mocap. Băng tải chưa có trong lõi mô phỏng
nên ở đây "kéo" kiện bằng cách đặt vận tốc cho kiện đang nằm trên mặt băng.

Chạy:  python3 tools/demo_pickup.py --view                 # mở cửa sổ xem trực tiếp (Esc hoặc đóng cửa sổ để thoát)
       MUJOCO_GL=glfw python3 tools/demo_pickup.py         # chạy ngầm ~15 s, xuất GIF + ảnh
Đầu ra (chế độ xuất): media/videos/pickup_demo.gif, media/images/pickup_*.png
"""
import argparse
import json
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]

SIM_TIME = 34.0          # s mô phỏng
FRAME_DT = 0.2           # s mô phỏng giữa 2 khung hình GIF (GIF phát nhanh gấp 2)
N_ROBOTS = 3             # số robot giả xếp hàng ở dãy demo
ROBOT_SPEED = 0.6        # m/s
# chu trình nhả kiện: (bước, thời gian giữ bước đó)
RELEASE = (("gate_open", 1.2), ("robot_leave", 2.0), ("gate_close", 0.8))


def smooth(a, b, s):
    s = min(max(s, 0.0), 1.0)
    s = s * s * (3 - 2 * s)
    return a + (b - a) * s


class Robot:
    """Robot giả chạy theo chuỗi điểm (x, y) bằng mocap."""

    def __init__(self, mocap_id, xy):
        self.mid, self.xy, self.path, self.t0, self.seg = mocap_id, np.array(xy, float), [], 0.0, 0

    def go(self, pts, t):
        self.path = [self.xy.copy()] + [np.array(p, float) for p in pts]
        self.seg, self.t0 = 0, t

    def busy(self):
        return self.seg < len(self.path) - 1

    def update(self, t, d, fz):
        if self.busy() and t >= self.t0:
            a, b = self.path[self.seg], self.path[self.seg + 1]
            dur = max(np.linalg.norm(b - a) / ROBOT_SPEED, 0.3)
            s = (t - self.t0) / dur
            self.xy = np.array([smooth(a[0], b[0], s), smooth(a[1], b[1], s)])
            if s >= 1:
                self.seg, self.t0, self.xy = self.seg + 1, t, b.copy()
        d.mocap_pos[self.mid] = [self.xy[0], self.xy[1], fz]


def main():
    ap = argparse.ArgumentParser(description="Demo khu nhận hàng")
    ap.add_argument("--view", action="store_true", help="mở cửa sổ MuJoCo xem trực tiếp thay vì xuất GIF")
    args = ap.parse_args()
    gm = json.loads((ROOT / "maps/grid_map.json").read_text(encoding="utf-8"))
    cv = gm["conveyor"]
    c, fz = gm["cell"], gm["floor_z"]
    E = gm["ny"] * c / 2
    bw, speed = cv["width"], cv["speed"]
    yT, zT = E + cv["chute"]["top_out"], fz + cv["height"]
    rng = np.random.default_rng(3)
    demo = gm["pickups"][-1]
    rx, ry = demo["xy"]

    spec = mujoco.MjSpec.from_file(str(ROOT / "models/scene.xml"))
    parcels = []                                        # (tên, x tim băng)
    for p in gm["pickups"]:
        n = 4 if p is demo else int(rng.integers(1, 3))
        for q in range(n):
            hx, hy, hz = rng.uniform(0.12, 0.2), rng.uniform(0.09, 0.15), rng.uniform(0.06, 0.12)
            name = f"parcel_{p['id']}_{q}"
            y = yT + 0.4 + q * 0.7 + rng.uniform(0, 0.2)
            b = spec.worldbody.add_body(name=name, pos=[p["xy"][0], y, zT + hz + 0.005])
            b.add_freejoint()
            shade = rng.uniform(0.85, 1.1)
            b.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[hx, hy, hz], mass=float(rng.uniform(0.8, 3.0)),
                       rgba=[0.72 * shade, 0.55 * shade, 0.36 * shade, 1])
            parcels.append((name, p["xy"][0]))

    # robot giả: thân + khay có gờ; xếp hàng trong dãy N15, robot đầu ở ô nhận hàng
    for r_ in range(N_ROBOTS):
        rb = spec.worldbody.add_body(name=f"robot_{r_}", pos=[rx, ry - r_ * c, fz], mocap=True)
        rb.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.25, 0.25, 0.14], pos=[0, 0, 0.16], rgba=[0.2, 0.2, 0.22, 1])
        rb.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.26, 0.26, 0.01], pos=[0, 0, 0.31], rgba=[0.92, 0.92, 0.93, 1])
        for sx, sy, hx, hy in ((0, 0.25, 0.26, 0.01), (0, -0.25, 0.26, 0.01), (0.25, 0, 0.01, 0.26), (-0.25, 0, 0.01, 0.26)):
            rb.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[hx, hy, 0.03], pos=[sx, sy, 0.35], rgba=[0.72, 0.09, 0.11, 1])

    m = spec.compile()
    d = mujoco.MjData(m)
    jadr = {n: m.jnt_dofadr[m.body(n).jntadr[0]] for n, _ in parcels}
    bid = demo["conveyor"]
    a_gate = m.actuator(f"gate_{bid}").id
    gate_open = m.actuator_ctrlrange[a_gate][0]
    yB, zB = E - cv["chute"]["overhang"], fz + cv["chute"]["bottom"]
    robots = [Robot(m.body(f"robot_{r_}").mocapid[0], (rx, ry - r_ * c)) for r_ in range(N_ROBOTS)]
    queue = list(robots)                                # robot đang xếp hàng, robot đầu ở ô nhận hàng
    step, step_t = None, 0.0                            # bước hiện tại của chu trình nhả kiện
    loaded = 0

    cam = mujoco.MjvCamera()
    cam.lookat[:] = [rx - 0.3, E - 0.3, fz + 0.45]     # nhìn ngang từ phía Đông vào dãy cuối
    cam.distance, cam.azimuth, cam.elevation = 4.2, 180, -16
    frames, stills = [], {}
    out_img, out_vid = ROOT / "media/images", ROOT / "media/videos"
    out_vid.mkdir(parents=True, exist_ok=True)
    next_frame = 0.0

    def tick():
        """1 bước mô phỏng: cảm biến, băng tải, bộ điều khiển trạm, robot giả."""
        nonlocal step, step_t, loaded
        t = d.time
        # cảm biến quang: dãy nào đã có kiện trên máng (giữa đỉnh máng và cửa) thì băng dãy đó dừng
        busy = set()
        for name, bx in parcels:
            pos = d.body(name).xpos
            if yB - 0.2 < pos[1] < yT - 0.02 and pos[2] > zB:
                busy.add(round(bx, 3))
        parcel_waiting = round(rx, 3) in busy       # cảm biến quang dãy demo: có kiện chờ ở cửa
        if step is not None:                        # đang nhả kiện: băng dãy demo đứng yên tới khi cửa đóng
            busy.add(round(rx, 3))
        # băng tải đang chạy: kiện nằm trên mặt băng bị kéo về phía Nam với vận tốc băng
        for name, bx in parcels:
            pos = d.body(name).xpos
            if round(bx, 3) not in busy and pos[1] > yT and abs(pos[0] - bx) < bw / 2 and pos[2] < zT + 0.3:
                a = jadr[name]
                d.qvel[a:a + 2] = [0.0, -speed]
        # bộ điều khiển trạm N15
        front = queue[0] if queue else None
        ready = (front is not None and not front.busy()
                 and abs(front.xy[1] - ry) < 1e-3 and abs(front.xy[0] - rx) < 1e-3)
        if step is None and ready and parcel_waiting and t > 8.0:
            step, step_t = 0, t
        if step is not None and t - step_t >= RELEASE[step][1]:
            step, step_t = step + 1, t
            if step < len(RELEASE) and RELEASE[step][0] == "robot_leave":
                loaded += 1
                # lùi 25 cm cho kiện ra khỏi gầm máng rồi mới né sang dãy bên (máng dãy bên chìa thấp);
                # mỗi robot ra theo 1 dãy riêng ở phía Tây để không đâm vào robot đã ra trước
                xo = rx - c * loaded
                front.go([(rx, ry - 0.25), (xo, ry - 0.25), (xo, ry - 5 * c)], t)
                queue.pop(0)
                # robot sau chỉ tiến lên khi robot trước đã ra khỏi ô (lùi + né sang mất ~2 s)
                for k, rb in enumerate(queue):
                    rb.go([(rx, ry - k * c)], t + 2.2 + 0.6 * k)
            if step == len(RELEASE):
                step = None
        name = RELEASE[step][0] if step is not None else "idle"
        d.ctrl[a_gate] = gate_open if name in ("gate_open", "robot_leave") else 0.0
        for rb in robots:
            rb.update(t, d, fz)
        mujoco.mj_step(m, d)

    if args.view:                                       # xem trực tiếp trong cửa sổ MuJoCo, chạy theo thời gian thực
        with mujoco.viewer.launch_passive(m, d) as v:
            v.cam.lookat[:], v.cam.distance = cam.lookat, cam.distance
            v.cam.azimuth, v.cam.elevation = cam.azimuth, cam.elevation
            while v.is_running():
                t0 = time.perf_counter()
                if d.time < SIM_TIME:
                    for _ in range(int(0.02 / m.opt.timestep)):
                        tick()
                v.sync()
                time.sleep(max(0.0, 0.02 - (time.perf_counter() - t0)))
        return

    with mujoco.Renderer(m, 540, 960) as r:
        while d.time < SIM_TIME:
            tick()
            if d.time >= next_frame:
                r.update_scene(d, cam)
                img = r.render()
                frames.append(Image.fromarray(img).resize((640, 360), Image.LANCZOS))
                for tag, ts in (("1_cho_o_cua", 7.8), ("2_mo_cua", 8.9), ("3_robot_roi_tram", 11.2)):
                    if tag not in stills and d.time >= ts:
                        stills[tag] = img
                next_frame += FRAME_DT
        cam2 = mujoco.MjvCamera()                       # ảnh tổng thể cả 15 dãy
        mid = gm["pickups"][len(gm["pickups"]) // 2]["xy"]
        cam2.lookat[:] = [mid[0], E, fz + 0.4]
        cam2.distance, cam2.azimuth, cam2.elevation = 9.5, 235, -28
        r.update_scene(d, cam2)
        stills["0_tong_the"] = r.render()

    for f_ in out_img.glob("pickup_*.png"):
        f_.unlink()
    for tag, img in stills.items():
        Image.fromarray(img).save(out_img / f"pickup_{tag}.png")
    frames[0].save(out_vid / "pickup_demo.gif", save_all=True, append_images=frames[1:],
                   duration=int(FRAME_DT * 1000 / 2), loop=0, optimize=True)

    on_robot = 0
    for name, _ in parcels:
        p = d.body(name).xpos
        if any(abs(p[0] - rb.xy[0]) < 0.26 and abs(p[1] - rb.xy[1]) < 0.26 and p[2] - fz > 0.3 for rb in robots):
            on_robot += 1
    others = [n for n, _ in parcels if not n.startswith(f"parcel_{demo['id']}")]
    waiting = [n for n in others if d.body(n).xpos[1] < yT and d.body(n).xpos[2] - fz > cv["chute"]["bottom"] - 0.05]
    fallen = [n for n, _ in parcels if d.body(n).xpos[2] - fz < 0.2]
    print(f"Chu trình nhả kiện ở {demo['id']}: {loaded}; kiện đang nằm trên khay robot: {on_robot}")
    print(f"Kiện chờ ở cửa / trên máng các dãy khác: {len(waiting)} / {len(others)}; kiện rơi xuống sàn: {len(fallen)}")
    print(f"GIF: {out_vid / 'pickup_demo.gif'} ({len(frames)} khung)")


if __name__ == "__main__":
    main()
