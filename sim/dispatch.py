"""Điều phối cả đội: giao việc, cấp kiện liên tục, chạy theo kế hoạch của sim/traffic.py.

Vòng đời 1 robot:
  home (dock) -> to_slot1 (chỗ chờ sau ô nhận hàng) -> to_pick (ô nhận hàng) -> loading (trạm mở cửa, kiện rơi vào khay)
  -> to_drop (ô cạnh lỗ đích) -> dropping (quay cho lỗ bên phải, lật khay) -> nhận việc mới ngay, hết việc thì to_home.
Dãy đi lên có 2 chỗ: slot0 = ô nhận hàng, slot1 = ô thứ 2 phía dưới (hàng ngay dưới ô nhận hàng là hành lang
ngang để robot đã có kiện đi ra); dãy đi xuống chỉ có slot0.
Giao việc theo đơn: dãy có kiện mà chưa đủ robot -> robot rảnh gần nhất; dãy có đơn chờ lâu nhất được ưu tiên
(chi tiết ở Dispatcher.assign). Kiện mang sẵn địa chỉ đích, robot nhận kiện là biết ô cần tới.
"""
import math

import mujoco
import numpy as np

from .traffic import STEP, Traffic, heading_of

PLANS_PER_TICK = 3          # giới hạn số lần lập kế hoạch mỗi chu kỳ (giữ mô phỏng mượt)
PARCEL_RANGE = 0.45         # m: tia cảm biến có kiện chạm vật gần hơn bề rộng khay (0.52 m) -> có kiện
DROP_SHIFT = 0.10           # m: robot dừng lệch về phía lỗ khi đổ hàng
DROP_STAY = 8               # bước (6.4 s): quay cho lỗ bên phải + lật khay + hạ khay


class Feeder:
    """Đưa kiện lên băng theo đơn hàng (sim/orders.py): băng nào có đơn chờ và còn chỗ (< per_lane kiện) thì lấy 1 kiện
    dự trữ đặt lên đầu băng, gắn với đơn đó. Kiện vào bao 2 s thì ghi nhận đơn xong (đúng bao hay không) và thu về
    kho dự trữ."""

    def __init__(self, m, d, gm, conv, orders, per_lane=3):
        self.m, self.d, self.gm, self.conv, self.orders = m, d, gm, conv, orders
        self.lanes = orders.lanes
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
        self.order_of = {}                               # tên kiện -> đơn đang gắn
        self.picked = set()                              # kiện đã nằm trên khay robot
        self.last_feed = {l: -10.0 for l in self.lanes}

    def _place(self, name, xyz):
        a, v = self.qadr[name], self.vadr[name]
        self.d.qpos[a:a + 7] = [*xyz, 1, 0, 0, 0]
        self.d.qvel[v:v + 6] = 0

    def on_belt(self, lane):
        """Kiện của dãy này đang trên băng / máng (chưa lên robot)."""
        d = self.d
        return [n for n, l in self.conv.lane_of.items() if l == lane and n not in self.picked
                and d.body(n).xpos[2] > self.fz + 0.25 and d.body(n).xpos[1] > self.yT - 1.0]

    def step(self):
        d, t = self.d, self.d.time
        self.orders.step(t)
        for name, lane in list(self.conv.lane_of.items()):
            if lane is None:                             # kiện đang nằm ở kho dự trữ
                continue
            p = d.body(name).xpos
            if p[2] < self.fz - 0.6:                     # đã rơi xuống dưới sàn
                t0 = self.in_bag.setdefault(name, t)
                if t - t0 > 2.0:
                    del self.in_bag[name]
                    self.delivered.append(t)
                    o = self.order_of.pop(name, None)
                    if o is not None:
                        hx, hy = o["hole"]["xy"]
                        o["t_done"], o["ok"] = t, abs(p[0] - hx) < 0.45 and abs(p[1] - hy) < 0.45
                    self.picked.discard(name)
                    self.conv.lane_of[name] = None
                    from .conveyor import pool_xy
                    x, y = pool_xy(self.gm, int(name[-3:]))
                    self._place(name, (x, y, self.half[name] + 0.01))
                    self.pool.append(name)
        for lane in self.lanes:
            q = self.orders.backlog[lane]
            if q and self.pool and t - self.last_feed[lane] > 1.0 and len(self.on_belt(lane)) < self.per_lane \
                    and self.conv.infeed_clear(d, lane, self.belt_end):
                o = q.popleft()
                name = self.pool.pop(0)
                self.conv.lane_of[name] = lane
                self.order_of[name] = o
                o["t_belt"] = t
                self._place(name, (self.lane_x[lane], self.belt_end, self.zT + self.half[name] + 0.01))
                self.last_feed[lane] = t


class Dispatcher:
    def __init__(self, m, d, gm, grid, fleet, conv, stations, orders, pick_layout="alternate"):
        self.m, self.d, self.gm, self.G = m, d, gm, grid
        self.fleet = {r.name: r for r in fleet}
        self.conv, self.stations, self.orders = conv, stations, orders
        self.T = Traffic(gm, grid, pick_layout)
        self.fz = gm["floor_z"]
        jI = gm["pickups"][0]["cell"][1]
        exit_cols = self.T.rules.exit_cols
        # dãy đi lên có chỗ chờ phía sau (slot1); dãy đi xuống chỉ có ô nhận hàng, robot vào từ hành lang ngang
        self.lanes = {p["id"]: {"slot0": tuple(p["cell"]),
                                "slot1": None if p["cell"][0] in exit_cols else (p["cell"][0], jI - 2),
                                "r0": None, "r1": None, "idle_since": None}
                      for p in gm["pickups"]}
        self.home = {sp["robot"]: tuple(sp["cell"]) for sp in gm["spawns"]}
        self.state = {n: "home" for n in self.fleet}
        self.lane_of = {n: None for n in self.fleet}
        self.target_hole = {}
        self.t_state = {n: 0.0 for n in self.fleet}
        for n, r in self.fleet.items():
            self.T.place(n, self.home[n])
        self.feeder = Feeder(m, d, gm, conv, orders)
        self.min_gap = 9.9
        self.trips = 0
        self.goal = {}
        self.wait_since = {}
        self.deadlocks = 0
        self.last_resolve = 0.0
        self.last_replan = {}
        self.cool = {}                                   # robot -> lúc được thử lập đường lại (vừa lập hỏng)
        self.goal_stay = {}
        self.psens = {}                                  # robot -> (2 site cảm biến có kiện, id thân khay)                              # robot -> số bước đứng ở đích (giữ khi lập lại đường)

    # ------------------------------------------------------------ tiện ích
    def parcel_on(self, rb):
        """Kiện trên khay, đọc bằng 2 cảm biến có kiện trên gờ trái khay (ToF chiếu ngang khay, xem config/robot.yaml):
        1 trong 2 tia chạm kiện ở gần hơn bề rộng khay thì có kiện. Không đoán theo khoảng cách tâm: kiện còn nằm trên
        máng ngay phía trên robot cũng gần khay, đoán kiểu đó làm robot chạy đi đổ với khay rỗng."""
        if rb.name not in self.psens:
            m = self.m
            self.psens[rb.name] = ([m.site(f"{rb.name}/{k}").id for k in ("parcel_f", "parcel_b")], m.body(f"{rb.name}/tray").id)
        sites, tray = self.psens[rb.name]
        gid = np.zeros(1, np.int32)
        for sid in sites:
            pnt = self.d.site_xpos[sid]
            vec = self.d.site_xmat[sid].reshape(3, 3)[:, 2].copy()
            dist = mujoco.mj_ray(self.m, self.d, pnt, vec, None, 1, tray, gid)
            if 0 <= dist < PARCEL_RANGE and gid[0] >= 0:
                name = self.m.body(self.m.geom_bodyid[gid[0]]).name
                if name.startswith("parcel_"):
                    return name
        return None

    def tray_empty(self, rb):
        return self.parcel_on(rb) is None

    def cur_cell(self, n):
        r = self.T.route[n]
        return r["cells"][r["entered"]]

    def plan_to(self, n, goal, avoid=None, max_expand=None, stay=None):
        rb = self.fleet[n]
        t0 = int(self.d.time / STEP) + 1
        p = self.T.plan(n, self.cur_cell(n), heading_of(rb.yaw), goal, t0, avoid, max_expand)
        self.T.stats["plans"] += 1
        if p is None:
            self.T.stats["fails"] += 1
            return False
        self.T.commit(n, p, self.cur_cell(n), stay)
        self.goal[n] = goal
        self.goal_stay[n] = stay
        self.wait_since.pop(n, None)
        return True

    def set_state(self, n, s):
        self.state[n] = s
        self.t_state[n] = self.d.time

    def dist(self, cell, goal):
        """Số bước tới goal theo luật một chiều (BFS ngược, có cache)."""
        h = self.T.h(goal)
        v = h.get(cell)
        if v is None:
            v = min((h.get((cell[0] + a, cell[1] + b), 1e9) for a, b in ((1, 0), (-1, 0), (0, 1), (0, -1)))) + 1
        return v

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

    # ------------------------------------------------------------ giao việc theo đơn
    def demand(self, lane):
        """Số kiện của dãy chưa có robot nhận: trên băng / máng + đang chờ lên băng."""
        return len(self.feeder.on_belt(lane)) + len(self.orders.backlog[lane])

    def oldest(self, lane):
        """Thời điểm đến của đơn cũ nhất còn chờ ở dãy (None nếu dãy không có đơn)."""
        ts = [self.feeder.order_of[n]["t_arr"] for n in self.feeder.on_belt(lane) if n in self.feeder.order_of]
        if self.orders.backlog[lane]:
            ts.append(self.orders.backlog[lane][0]["t_arr"])
        return min(ts) if ts else None

    def assign(self, budget):
        """Mỗi chu kỳ: dãy nào có đơn mà chưa đủ robot thì gọi robot rảnh gần nhất.
        - Chỉ gọi robot tới dãy CÓ kiện: dãy không có đơn thì không ai tới đứng chờ.
        - Số robot mỗi dãy <= số kiện của dãy và <= số chỗ (2 với dãy đi lên, 1 với dãy đi xuống): không dồn vào 1 dãy.
        - Dãy có đơn chờ lâu nhất được phục vụ trước; với mỗi dãy chọn robot gần nhất (theo luật một chiều)."""
        t = self.d.time
        # robot đang về dock chỉ được gọi lại khi đang đứng yên ở tâm ô: đổi kế hoạch lúc đang chạy thì robot vẫn
        # lao tới ô cũ đã nhả khoá -> nguy cơ va chạm
        free = [n for n in self.fleet if (self.state[n] == "free" or (self.state[n] == "to_home" and self.fleet[n].ctl.idle())
                                          or (self.state[n] == "home" and self.T.done(n)))
                and t >= self.cool.get(n, 0.0)]
        need = []
        for lane, L in self.lanes.items():
            have = (L["r0"] is not None) + (L["r1"] is not None)
            cap = 1 if L["slot1"] is None else 2
            if min(self.demand(lane), cap) > have:
                need.append((self.oldest(lane), lane))
        for _, lane in sorted(need):
            if budget[0] <= 0 or not free:
                break
            L = self.lanes[lane]
            if L["r0"] is None and L["r1"] is None:
                slot = "r0"
            elif L["r1"] is None and L["slot1"] is not None:
                slot = "r1"
            else:                                        # chỗ chờ đã có robot, nó sẽ tự tiến lên ô nhận hàng
                continue
            goal = L["slot0"] if slot == "r0" else L["slot1"]
            here = [r for r in free if self.cur_cell(r) == goal and self.T.done(r)]
            if here:                                     # robot rảnh đang đứng sẵn ở đúng chỗ: nhận luôn, khỏi lập đường
                n = here[0]
                free.remove(n)
                L[slot] = n
                self.lane_of[n] = lane
                self.set_state(n, "loading" if slot == "r0" else "at_slot1")
                continue
            n = min(free, key=lambda r: self.dist(self.cur_cell(r), goal))
            budget[0] -= 1
            free.remove(n)
            if self.plan_to(n, goal):
                L[slot] = n
                self.lane_of[n] = lane
                self.set_state(n, "to_pick" if slot == "r0" else "to_slot1")
            else:                                        # robot đang bị chắn (vd. lối ra dock): để robot khác thử trước
                self.cool[n] = t + 2.0
        # robot rảnh không dãy nào cần: về dock (vẫn có thể được gọi lại). Có lượt lập đường riêng, không bị việc gọi
        # robot tới dãy chiếm hết: robot rảnh đứng lì ở ô cạnh lỗ / ô nhận hàng sẽ chắn robot khác
        home_budget = 1
        for n in free:
            if self.state[n] == "free" and home_budget > 0:
                home_budget -= 1
                # đường về dock dài: cho A* tìm rộng hơn, robot không được đứng lì ở ô cạnh lỗ (chắn robot khác đổ hàng)
                if self.cur_cell(n) == self.home[n] or self.plan_to(n, self.home[n], max_expand=150000):
                    self.set_state(n, "to_home")
                else:
                    self.cool[n] = t + 2.0

    def release(self, n):
        """Bỏ chỗ của robot ở dãy (dãy hết đơn): robot thành rảnh."""
        lane = self.lane_of[n]
        if lane is not None:
            L = self.lanes[lane]
            for k in ("r0", "r1"):
                if L[k] == n:
                    L[k] = None
        self.lane_of[n] = None
        self.set_state(n, "free")

    def step(self):
        """Gọi mỗi chu kỳ điều khiển (vài chục ms)."""
        d, t = self.d, self.d.time
        self.feeder.step()
        budget = [PLANS_PER_TICK]
        for n, rb in self.fleet.items():
            st = self.state[n]
            arrived = self.T.done(n) and rb.ctl.idle()
            if st == "to_slot1" and arrived:
                self.set_state(n, "at_slot1")
            elif st == "to_pick" and arrived:
                self.set_state(n, "loading")
            elif st == "loading" and budget[0] > 0 and t >= self.cool.get(n, 0.0):
                name = self.parcel_on(rb)
                if name and d.time - self.t_state[n] > 1.0:
                    o = self.feeder.order_of.get(name)
                    self.feeder.picked.add(name)
                    if o is not None and o["t_pick"] is None:
                        o["t_pick"] = t
                    hole = o["hole"] if o is not None else self.gm["holes"][0]
                    budget[0] -= 1
                    # robot biết ô đích ngay khi nhận kiện. Ô cạnh lỗ chỉ giữ trong lúc đổ (DROP_STAY bước): 2 kiện cùng
                    # về 1 lỗ thì robot sau vẫn lập được đường, rời ô nhận hàng ngay thay vì đứng chắn cả dãy
                    if self.plan_to(n, tuple(hole["drop_from"]), stay=DROP_STAY):
                        self.target_hole[n] = hole
                        lane = self.lane_of[n]
                        self.lanes[lane]["r0"] = None
                        self.lane_of[n] = None
                        self.set_state(n, "to_drop")
                    else:                                  # ô cạnh lỗ đang bận: thử lại sau 1 s
                        self.cool[n] = t + 1.0
                elif not name and self.demand(self.lane_of[n]) == 0 and t - self.t_state[n] > 5.0:
                    self.release(n)                        # dãy hết đơn: không đứng chờ vô ích
            elif st == "at_slot1" and self.demand(self.lane_of[n]) <= (self.lanes[self.lane_of[n]]["r0"] is not None) \
                    and t - self.t_state[n] > 5.0:
                self.release(n)
            elif st == "to_drop" and arrived:
                h = self.target_hole[n]
                # tiến thêm DROP_SHIFT về phía lỗ (robot vẫn gọn trong ô) rồi quay cho lỗ bên phải và lật khay:
                # mép khay gần mép lỗ hơn, kiện nhẹ trượt chậm không rơi hụt lên viền lỗ
                cx, cy = self.G.xy(*h["drop_from"])
                ux, uy = h["xy"][0] - cx, h["xy"][1] - cy
                k = DROP_SHIFT / math.hypot(ux, uy)
                rb.ctl.goto(cx + ux * k, cy + uy * k).face_right_to(*h["xy"]).wait(0.15).tilt().wait(0.5).level()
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
        self.assign(budget)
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
            if self.plan_to(n, self.goal[n], avoid, max_expand=6000, stay=self.goal_stay.get(n)):
                self.deadlocks += 1

    def summary(self):
        from collections import Counter
        return dict(Counter(self.state.values()))
