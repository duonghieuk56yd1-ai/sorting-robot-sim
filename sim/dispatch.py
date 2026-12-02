"""Điều phối cả đội: giao việc, cấp kiện liên tục, chạy theo kế hoạch của sim/traffic.py.

Vòng đời 1 robot:
  home (dock) -> to_slot1 (chỗ chờ sau ô nhận hàng) -> to_pick (ô nhận hàng) -> loading (trạm mở cửa, kiện rơi vào khay)
  -> to_drop (ô cạnh lỗ đích) -> dropping (quay cho lỗ bên phải, lật khay) -> nhận việc mới ngay, hết việc thì to_home.
Mỗi dãy nhận hàng có 2 chỗ: slot0 = ô nhận hàng, slot1 = ô thứ 2 phía dưới (hàng ngay dưới ô nhận hàng là hành lang
ngang để robot đã có kiện đi ra).
Giao việc: dãy còn chỗ trống -> robot rảnh gần nhất (khoảng cách theo luật giao thông).
"""
import math

import numpy as np

from .traffic import STEP, Traffic, heading_of

PLANS_PER_TICK = 3          # giới hạn số lần lập kế hoạch mỗi chu kỳ (giữ mô phỏng mượt)


class Feeder:
    """Đưa kiện dự trữ lên băng các dãy đang dùng (giữ >= 2 kiện mỗi dãy); kiện vào bao 2 s thì thu về kho dự trữ."""

    def __init__(self, m, d, gm, conv, lanes, per_lane=2, seed=7):
        self.m, self.d, self.gm, self.conv, self.lanes = m, d, gm, conv, lanes
        self.per_lane = per_lane
        cv, c = gm["conveyor"], gm["cell"]
        self.fz = gm["floor_z"]
        self.yT = gm["ny"] * c / 2 + cv["chute"]["top_out"]
        self.belt_end = self.yT + cv["length"] - 0.3
        self.zT = self.fz + cv["height"]
        self.lane_x = {p["id"]: p["xy"][0] for p in gm["pickups"]}
        self.qadr = {n: m.jnt_qposadr[m.body(n).jntadr[0]] for n in conv.lane_of}
        self.vadr = {n: m.jnt_dofadr[m.body(n).jntadr[0]] for n in conv.lane_of}
        self.half = {n: m.geom_size[m.body(n).geomadr[0]][2] for n in conv.lane_of}
        self.pool = [n for n, l in conv.lane_of.items() if l is None]
        self.in_bag = {}
        self.delivered = []                              # thời điểm từng kiện vào bao
        self.rng = np.random.default_rng(seed)
        self.last_feed = {l: -10.0 for l in lanes}

    def _place(self, name, xyz):
        a, v = self.qadr[name], self.vadr[name]
        self.d.qpos[a:a + 7] = [*xyz, 1, 0, 0, 0]
        self.d.qvel[v:v + 6] = 0

    def step(self):
        d, t = self.d, self.d.time
        for name, lane in list(self.conv.lane_of.items()):
            if lane is None:                             # kiện đang nằm ở kho dự trữ
                continue
            z = d.body(name).xpos[2]
            if z < self.fz - 0.6:                        # đã rơi xuống bao
                t0 = self.in_bag.setdefault(name, t)
                if t - t0 > 2.0:
                    del self.in_bag[name]
                    self.delivered.append(t)
                    self.conv.lane_of[name] = None
                    from .conveyor import pool_xy
                    x, y = pool_xy(self.gm, int(name[-3:]))
                    self._place(name, (x, y, self.half[name] + 0.01))
                    self.pool.append(name)
        for lane in self.lanes:
            on = [n for n, l in self.conv.lane_of.items() if l == lane and d.body(n).xpos[2] > self.fz + 0.25
                  and d.body(n).xpos[1] > self.yT - 1.0]
            if len(on) < self.per_lane and self.pool and t - self.last_feed[lane] > 2.5:
                name = self.pool.pop(0)
                self.conv.lane_of[name] = lane
                self._place(name, (self.lane_x[lane], self.belt_end, self.zT + self.half[name] + 0.01))
                self.last_feed[lane] = t


class Dispatcher:
    def __init__(self, m, d, gm, grid, fleet, conv, stations, seed=1):
        self.m, self.d, self.gm, self.G = m, d, gm, grid
        self.fleet = {r.name: r for r in fleet}
        self.conv, self.stations = conv, stations
        self.T = Traffic(gm, grid)
        self.fz = gm["floor_z"]
        self.rng = np.random.default_rng(seed)
        jI = gm["pickups"][0]["cell"][1]
        exit_cols = self.T.rules.exit_cols
        self.lanes = {p["id"]: {"slot0": tuple(p["cell"]), "slot1": (p["cell"][0], jI - 2), "r0": None, "r1": None}
                      for p in gm["pickups"] if p["cell"][0] not in exit_cols}
        self.home = {sp["robot"]: tuple(sp["cell"]) for sp in gm["spawns"]}
        self.state = {n: "home" for n in self.fleet}
        self.lane_of = {n: None for n in self.fleet}
        self.target_hole = {}
        self.t_state = {n: 0.0 for n in self.fleet}
        for n, r in self.fleet.items():
            self.T.place(n, self.home[n])
        self.feeder = Feeder(m, d, gm, conv, list(self.lanes))
        self.min_gap = 9.9
        self.trips = 0
        self.goal = {}
        self.wait_since = {}
        self.deadlocks = 0
        self.last_resolve = 0.0
        self.last_replan = {}

    # ------------------------------------------------------------ tiện ích
    def parcel_on(self, rb):
        x, y = rb.xy
        for name, lane in self.conv.lane_of.items():
            p = self.d.body(name).xpos
            if abs(p[0] - x) < 0.3 and abs(p[1] - y) < 0.3 and 0.25 < p[2] - self.fz < 0.7:
                return name
        return None

    def tray_empty(self, rb):
        return self.parcel_on(rb) is None

    def cur_cell(self, n):
        r = self.T.route[n]
        return r["cells"][r["entered"]]

    def plan_to(self, n, goal, avoid=None, max_expand=None):
        rb = self.fleet[n]
        t0 = int(self.d.time / STEP) + 1
        p = self.T.plan(n, self.cur_cell(n), heading_of(rb.yaw), goal, t0, avoid, max_expand)
        self.T.stats["plans"] += 1
        if p is None:
            self.T.stats["fails"] += 1
            return False
        self.T.commit(n, p, self.cur_cell(n))
        self.goal[n] = goal
        self.wait_since.pop(n, None)
        return True

    def set_state(self, n, s):
        self.state[n] = s
        self.t_state[n] = self.d.time

    # ------------------------------------------------------------ chạy theo các ô đã khoá
    def drive(self, n):
        rb = self.fleet[n]
        ahead = self.T.advance(n, rb.xy)
        if len(ahead) < 2:
            return
        d0 = (ahead[1][0] - ahead[0][0], ahead[1][1] - ahead[0][1])
        k = 1
        while k + 1 < len(ahead) and (ahead[k + 1][0] - ahead[k][0], ahead[k + 1][1] - ahead[k][1]) == d0:
            k += 1
        target = self.G.xy(*ahead[k])
        ctl = rb.ctl
        if ctl.cmd is not None and ctl.cmd[0] == "goto":
            tx, ty = ctl.cmd[1]
            sx, sy = ctl.seg0
            # đang chạy trên đoạn thẳng cùng hướng với đoạn sắp tới, đích mới nằm tiếp trên đường đó: kéo dài đích
            seg_dir = (np.sign(round(tx - sx, 3)), np.sign(round(ty - sy, 3)))
            same = seg_dir == (np.sign(d0[0]), np.sign(d0[1])) \
                and (np.sign(round(target[0] - tx, 3)), np.sign(round(target[1] - ty, 3))) == seg_dir \
                and abs((target[0] - tx) * d0[1] - (target[1] - ty) * d0[0]) < 1e-6
            if same:
                ctl.cmd = ("goto", target)
                ctl.cmd_last = ctl.cmd
        elif ctl.idle():
            ctl.goto(*target)

    # ------------------------------------------------------------ giao việc
    def free_slot(self, lane):
        L = self.lanes[lane]
        if L["r0"] is None and L["r1"] is None:
            return "r0"
        if L["r1"] is None:
            return "r1"
        return None

    def assign(self, n, budget):
        """Robot n rảnh: chọn dãy còn chỗ gần nhất; không có thì về dock."""
        cell = self.cur_cell(n)
        best = None
        for lane, L in self.lanes.items():
            slot = self.free_slot(lane)
            if slot is None:
                continue
            goal = L["slot0"] if slot == "r0" else L["slot1"]
            dist = self.T.h(goal).get(cell)
            if dist is None:
                dist = min((self.T.h(goal).get((cell[0] + a, cell[1] + b), 1e9) for a, b in ((1, 0), (-1, 0), (0, 1), (0, -1))))
            if best is None or dist < best[0]:
                best = (dist, lane, slot, goal)
        if best is None:
            if self.state[n] != "home" and cell != self.home[n]:
                if self.plan_to(n, self.home[n]):
                    self.set_state(n, "to_home")
                budget[0] -= 1
            return
        _, lane, slot, goal = best
        budget[0] -= 1
        if self.plan_to(n, goal):
            self.lanes[lane][slot] = n
            self.lane_of[n] = lane
            self.set_state(n, "to_pick" if slot == "r0" else "to_slot1")

    def step(self):
        """Gọi mỗi chu kỳ điều khiển (vài chục ms)."""
        d = self.d
        self.feeder.step()
        budget = [PLANS_PER_TICK]
        for n, rb in self.fleet.items():
            st = self.state[n]
            arrived = self.T.done(n) and rb.ctl.idle()
            if st == "to_slot1" and arrived:
                self.set_state(n, "at_slot1")
            elif st == "to_pick" and arrived:
                self.set_state(n, "loading")
            elif st == "loading" and self.parcel_on(rb) and d.time - self.t_state[n] > 1.0 and budget[0] > 0:
                hole = self.gm["holes"][int(self.rng.integers(len(self.gm["holes"])))]
                budget[0] -= 1
                if self.plan_to(n, tuple(hole["drop_from"])):
                    self.target_hole[n] = hole
                    lane = self.lane_of[n]
                    self.lanes[lane]["r0"] = None
                    self.lane_of[n] = None
                    self.set_state(n, "to_drop")
            elif st == "to_drop" and arrived:
                h = self.target_hole[n]
                rb.ctl.face_right_to(*h["xy"]).wait(0.15).tilt().wait(0.5).level()
                self.set_state(n, "dropping")
            elif st == "dropping" and rb.ctl.idle():
                self.trips += 1
                self.set_state(n, "free")
            elif st == "to_home" and arrived:
                self.set_state(n, "home")
        # robot ở chỗ chờ tiến lên ô nhận hàng khi ô trống
        for lane, L in self.lanes.items():
            n = L["r1"]
            if n and L["r0"] is None and self.state[n] == "at_slot1" and budget[0] > 0:
                budget[0] -= 1
                if self.plan_to(n, L["slot0"]):
                    L["r0"], L["r1"] = n, None
                    self.set_state(n, "to_pick")
        # robot rảnh nhận việc: vừa đổ hàng xong trước, rồi robot ở dock
        for st in ("free", "home"):
            for n in self.fleet:
                if budget[0] <= 0:
                    break
                if self.state[n] == st and (st == "free" or self.T.done(n)):
                    self.assign(n, budget)
        # trạm nhận hàng, băng tải
        waiting = self.conv.chute_has_parcel(d)
        opened = self.stations.step(d, self.G, list(self.fleet.values()), waiting, self.tray_empty)
        self.stopped = waiting | opened
        for n in self.fleet:
            self.drive(n)
        self.resolve(budget)
        # theo dõi khoảng cách nhỏ nhất giữa 2 robot (kiểm tra va chạm)
        pts = np.array([rb.xy for rb in self.fleet.values()])
        dd = np.linalg.norm(pts[:, None] - pts[None], axis=2) + np.eye(len(pts)) * 99
        self.min_gap = min(self.min_gap, float(dd.min()))
        if int(d.time / STEP) % 50 == 0:
            self.T.cleanup(int(d.time / STEP))

    # ------------------------------------------------------------ gỡ kẹt
    def resolve(self, budget):
        """Đồ thị ai-chờ-ai: có vòng hoặc chờ quá 8 s -> robot đó lập lại kế hoạch, né các ô đang bị giữ."""
        t = self.d.time
        if t - self.last_resolve < 0.5:                  # kiểm tra kẹt mỗi 0.5 s
            return
        self.last_resolve = t
        wf = {}
        for n in self.fleet:
            o = self.T.waits_for(n)
            if o is None or self.T.done(n):
                self.wait_since.pop(n, None)
                continue
            wf[n] = o
            self.wait_since.setdefault(n, t)
        stuck = []
        for n in wf:                                     # tìm vòng: đi theo cạnh chờ tối đa 40 bước
            seen, cur = [], n
            while cur in wf and cur not in seen and len(seen) < 40:
                seen.append(cur)
                cur = wf[cur]
            if cur == n:
                stuck.append(n)
        stuck += [n for n, t0 in self.wait_since.items() if t - t0 > 8.0 and n not in stuck]
        for n in stuck:
            if budget[0] <= 0:
                break
            if n not in self.goal or t - self.last_replan.get(n, -99) < 5.0:   # mỗi robot tối đa 1 lần / 5 s
                continue
            self.last_replan[n] = t
            budget[0] -= 1
            now = int(t / STEP)
            avoid = {c: now + 15 for c in self.T.held_by_others(n)}
            if self.plan_to(n, self.goal[n], avoid, max_expand=6000):
                self.deadlocks += 1

    def summary(self):
        from collections import Counter
        return dict(Counter(self.state.values()))
