"""Giao thông cho đội AGV trên lưới ô: luật một chiều + A* không gian - thời gian có giữ chỗ + thực thi an toàn.

Tầng 1  Rules      luật một chiều: ô nào được đi sang ô nào
Tầng 2  plan()     A* trên trạng thái (ô, hướng, thời điểm): chạy 1 ô, quay 90°, lùi 1 ô, đứng chờ;
                   chi phí = thời gian, tránh các (ô, thời điểm) robot khác đã giữ trong WINDOW bước tới
                   (Windowed Cooperative A* - WHCA*); ô robot khác đang đỗ thì luôn tránh
Tầng 3  Traffic    bảng giữ chỗ (cho A*) + khoá ô khi chạy: robot chỉ vào ô đã khoá được (ai tới trước khoá trước,
                   khoá trước tối đa LOOKAHEAD ô) nên không va chạm dù chạy nhanh / chậm hơn kế hoạch.
                   Phát hiện kẹt: đồ thị "ai chờ ai" có vòng, hoặc chờ quá lâu -> 1 robot lập lại kế hoạch, né các ô
                   đang bị giữ (Dispatcher gọi waits_for() và plan(avoid=...)).

Hướng: 0 = Đông (+i), 1 = Bắc (+j), 2 = Tây (-i), 3 = Nam (-j).
"""
import heapq
import math
from collections import defaultdict, deque

DIRS = [(1, 0), (0, 1), (-1, 0), (0, -1)]
STEP = 0.8          # s: 1 bước thời gian = chạy qua 1 ô
ROT = 2             # bước cho 1 lần quay 90° tại chỗ
REV = 3             # bước cho lùi 1 ô (ra khỏi gầm máng / dock)
LOOKAHEAD = 3       # số ô được khoá trước khi đang chạy
CLEAR = 0.66        # m: tâm robot cách tâm ô cũ bao xa thì coi như đã ra khỏi ô (0.4 + nửa thân 0.25 + dư)
MAX_EXPAND = 40000
WINDOW = 15          # bước (~12 s): chỉ tránh chỗ đã giữ của robot khác trong cửa sổ này (Windowed Cooperative A*);
                     # xa hơn chỉ theo luật một chiều, va chạm do khoá ô xử lý khi chạy, chờ lâu thì lập lại
WAIT_PRUNE = 30      # bỏ trạng thái tới cùng ô + hướng muộn hơn lần sớm nhất quá 30 bước (giới hạn thời gian chờ)


def heading_of(yaw):
    return int(round(yaw / (math.pi / 2))) % 4


class Rules:
    """Luật một chiều. Ô nhận hàng (I) chỉ được vào nếu là đích và chỉ ra bằng cách lùi về hàng ngay dưới."""

    def __init__(self, gm, grid, pick_layout="alternate"):
        self.G = grid
        t0, t1 = gm["trunk_rows"][0], gm["trunk_rows"][1] + 1
        self.t0, self.t1 = t0, t1
        self.mid = t0 + (t1 - t0) // 2                 # hàng >= mid chạy sang Đông, < mid sang Tây
        self.role = {}
        for col in gm["columns"]:
            away = 3 if col["side"] == "south" else 1
            lo, hi = sorted((col["entry_row"], col["end_row"]))
            for k, i in enumerate(col["lanes"]):
                r = ("drop", "in", "out", "drop")[k]
                for j in range(lo, hi + 1):
                    self.role[(i, j)] = ("col", r, away)
        xs = sorted(p["cell"][0] for p in gm["pickups"])
        self.jI = gm["pickups"][0]["cell"][1]
        # khu nhận hàng: dãy "queue" chỉ đi lên, dãy "exit" chỉ đi xuống trục chính.
        #   alternate: lên / xuống xen kẽ (8 lên, 7 xuống) -> robot có kiện lùi ra rồi chỉ đi ngang 1 ô là có lối xuống
        #   edges:     cách cũ, chỉ 2 dãy ngoài cùng là lối xuống -> mọi robot có kiện dồn về 2 mép
        self.exit_cols = set(xs[1::2]) if pick_layout == "alternate" else {xs[0], xs[-1]}
        for i in xs:
            for j in range(t1, self.jI):
                self.role[(i, j)] = ("pick", "exit" if i in self.exit_cols else "queue", 1)
        e0, e3 = gm["depot"]["cols"]
        for j in range(grid.ny):
            for i in range(e0, e3 + 1):
                if grid.kind(i, j) in "LC":
                    r = {e0 + 1: "away", e0 + 2: "toward"}.get(i, "charge")
                    self.role[(i, j)] = ("depot", r, 1 if j >= t1 else 3)

    def allowed(self, a, b):
        (i, j), (k, l) = a, b
        if not self.G.drivable(k, l) or not self.G.drivable(i, j):
            return False
        ka, kb = self.G.kind(i, j), self.G.kind(k, l)
        if j == l:                                      # đi ngang
            if "I" in (ka, kb):
                return False
            if ka == "T" and kb == "T":
                return (k - i) == (1 if j >= self.mid else -1)
            return True
        d = 1 if l > j else 3                           # đi dọc
        if ka == "I" or kb == "I":                      # vào ô nhận hàng từ hàng dưới / lùi ra
            return True
        for c in (a, b):
            r = self.role.get(c)
            if r is None:
                continue
            zone, role, away = r
            if zone == "col" and (role == "drop" or (role == "in" and d != away) or (role == "out" and d == away)):
                return False
            if zone == "pick" and ((role == "exit" and d != 3) or (role == "queue" and d != 1)):
                return False
            if zone == "depot" and (role == "charge" or (role == "away" and d != away) or (role == "toward" and d == away)):
                return False
        return True


class Traffic:
    def __init__(self, gm, grid, pick_layout="alternate"):
        self.G = grid
        self.rules = Rules(gm, grid, pick_layout)
        self.res = {}                                   # (i, j, t) -> robot
        self.park = {}                                  # ô -> (robot, t_bắt_đầu, t_kết_thúc hoặc None = tới khi có kế hoạch mới)
        self.maxt = defaultdict(dict)                   # ô -> {robot: t lớn nhất đã giữ}
        self.keys = defaultdict(list)                   # robot -> các khoá (i, j, t) đã giữ
        self.queue = defaultdict(list)                  # ô -> [(t dự kiến, vid, robot)] chưa đi qua
        self.owner = {}                                 # ô -> robot đang khoá
        self.route = {}                                 # robot -> {"cells": [...], "vids": [...], "entered": k, "granted": k}
        self.hcache = {}
        self.vid = 0
        self.avoid = {}
        self.t_window = 0
        self.stats = {"plans": 0, "fails": 0, "expand": 0}

    # ------------------------------------------------------------ heuristic: khoảng cách (số bước) tới đích theo luật
    def h(self, goal):
        if goal in self.hcache:
            return self.hcache[goal]
        dist = {goal: 0}
        q = deque([goal])
        while q:
            c = q.popleft()
            for di, dj in DIRS:
                p = (c[0] - di, c[1] - dj)
                if p not in dist and self.G.kind(*p) != "I" and self.rules.allowed(p, c):
                    dist[p] = dist[c] + 1
                    q.append(p)
        self.hcache[goal] = dist
        return dist

    def blocked(self, c, t, me):
        if self.avoid and t <= self.avoid.get(c, -1):
            return True
        if t <= self.t_window:
            r = self.res.get((c[0], c[1], t))
            if r is not None and r != me:
                return True
        p = self.park.get(c)
        return p is not None and p[0] != me and t >= p[1] and (p[2] is None or t <= p[2])

    def goal_ok(self, c, t, me):
        p = self.park.get(c)
        if p is not None and p[0] != me and (p[2] is None or t <= p[2]):
            return False
        return all(tt < t or tt > self.t_window for r, tt in self.maxt[c].items() if r != me)

    # ------------------------------------------------------------ tầng 2: A* không gian - thời gian
    def plan(self, me, start, heading, goal, t0, avoid=None, max_expand=None):
        """avoid: {ô: t_tới} coi như bị chặn tới thời điểm đó (dùng khi gỡ kẹt)."""
        pk = self.park.get(goal)
        if pk is not None and pk[0] != me and pk[2] is None:   # đích có robot khác đỗ không thời hạn: khỏi tìm vô ích
            return None
        self.avoid = avoid or {}
        self.t_window = t0 + WINDOW
        hmap = self.h(goal)
        h_start = hmap.get(start)
        if h_start is None and start != goal:
            # đứng ở ô nhận hàng / dock: lùi ra 1 ô rồi tính tiếp
            h_start = min((hmap.get((start[0] + di, start[1] + dj), 1e9) for di, dj in DIRS), default=1e9) + REV
            if h_start >= 1e9:
                return None
        horizon = t0 + 4 * int(h_start) + 120
        tw = self.t_window

        def skey(st):                                   # sau cửa sổ thời gian không còn quan trọng: gộp theo (ô, hướng)
            return st if st[2] <= tw else (st[0], st[1])

        open_ = [(h_start, 0, start, heading, t0)]
        came = {(start, heading, t0): None}
        seen = {skey((start, heading, t0))}
        best = {}
        n = 0
        limit = max_expand or MAX_EXPAND
        while open_ and n < limit:
            f, ng, c, hd, t = heapq.heappop(open_)
            g = -ng
            n += 1
            if c == goal and self.goal_ok(c, t, me):
                self.stats["expand"] += n
                return self._path(came, (c, hd, t))
            if t >= horizon:
                continue
            succ = [((c, hd, t + 1), [(c, t + 1)])] if t < tw else []                # chờ (chỉ có ích trong cửa sổ)
            for dh in (1, 3):                                                       # quay 90°
                succ.append(((c, (hd + dh) % 4, t + ROT), [(c, t + k) for k in range(1, ROT + 1)]))
            nc = (c[0] + DIRS[hd][0], c[1] + DIRS[hd][1])                           # tiến 1 ô
            if self.rules.allowed(c, nc) and (self.G.kind(*nc) != "I" or nc == goal):
                succ.append(((nc, hd, t + 1), [(nc, t + 1)]))
            if self.G.kind(*c) in "IC":                                             # lùi 1 ô
                bd = (hd + 2) % 4
                nc = (c[0] + DIRS[bd][0], c[1] + DIRS[bd][1])
                if self.rules.allowed(c, nc) and self.G.kind(*nc) != "I":
                    succ.append(((nc, hd, t + REV), [(x, t + k) for k in range(1, REV + 1) for x in (c, nc)]))
            for (s2, occ) in succ:
                k2 = skey(s2)
                if k2 in seen:
                    continue
                if any(self.blocked(x, tt, me) for x, tt in occ):
                    continue
                # chống đổi chỗ: robot khác đi ngược từ ô đích về ô mình trong cùng bước
                if s2[0] != c and t <= self.t_window:
                    r1 = self.res.get((s2[0][0], s2[0][1], t))
                    if r1 is not None and r1 != me and self.res.get((c[0], c[1], s2[2])) == r1:
                        continue
                hv = hmap.get(s2[0], h_start if s2[0] == start else None)   # ô xuất phát (vd ô nhận hàng) có thể chờ / quay
                if hv is None:
                    continue
                g2 = g + (s2[2] - t)
                key = (s2[0], s2[1])
                if best.get(key, 1e9) <= g2 - WAIT_PRUNE:                           # cắt tỉa: tới cùng ô/hướng muộn hơn nhiều
                    continue
                best[key] = min(best.get(key, 1e9), g2)
                seen.add(k2)
                came[s2] = ((c, hd, t), occ)
                heapq.heappush(open_, (g2 + hv, -g2, s2[0], s2[1], s2[2]))     # f bằng nhau: ưu tiên đi xa hơn
        self.stats["expand"] += n
        return None

    def _path(self, came, end):
        occ, states = [], [end]
        cur = end
        while came[cur] is not None:
            prev, o = came[cur]
            occ = o + occ
            states.append(prev)
            cur = prev
        states.reverse()
        return {"states": states, "occ": [(states[0][0], states[0][2])] + occ}

    # ------------------------------------------------------------ giữ chỗ
    def release_plan(self, me):
        for k in self.keys.pop(me, []):
            if self.res.get(k) == me:
                del self.res[k]
        for c in [c for c, p in self.park.items() if p[0] == me]:
            del self.park[c]
        for c in list(self.maxt):
            self.maxt[c].pop(me, None)

    def commit(self, me, path, current_cell, stay=None):
        """Ghi kế hoạch vào bảng giữ chỗ và hàng đợi các ô. Bỏ các ô đã khoá trước nhưng chưa vào.
        stay: số bước robot đứng ở đích rồi đi (vd. đổ hàng); None = đỗ tới khi có kế hoạch mới."""
        self.release_plan(me)
        for c, t in path["occ"]:
            k = (c[0], c[1], t)
            self.res[k] = me
            self.keys[me].append(k)
            self.maxt[c][me] = max(self.maxt[c].get(me, -1), t)
        end_c, _, end_t = path["states"][-1]
        self.park[end_c] = (me, end_t, None if stay is None else end_t + stay)
        # hàng đợi ô: bỏ các lượt đi qua cũ chưa vào (giữ ô đang đứng)
        old = self.route.get(me)
        cells, vids = [], []
        if old:
            for idx in range(old["entered"] + 1, len(old["cells"])):
                self._drop_visit(old["cells"][idx], old["vids"][idx], me)
            # các ô phía sau chưa ra hẳn: giữ nguyên lượt, nhả dần như bình thường
            for idx in range(old["entered"]):
                if old["vids"][idx] is not None:
                    cells.append(old["cells"][idx])
                    vids.append(old["vids"][idx])
            cur_vid = old["vids"][old["entered"]]
        else:
            cur_vid = self._add_visit(current_cell, path["states"][0][2], me)
        entered = len(cells)
        cells.append(current_cell)
        vids.append(cur_vid)
        for (c, _, t) in path["states"][1:]:
            if c != cells[-1]:
                cells.append(c)
                vids.append(self._add_visit(c, t, me))
        self.route[me] = {"cells": cells, "vids": vids, "entered": entered, "granted": entered}
        self.owner[current_cell] = me

    def _add_visit(self, c, t, me):
        self.vid += 1
        heapq.heappush(self.queue[c], (t, self.vid, me))
        return self.vid

    def _drop_visit(self, c, vid, me):
        q = self.queue[c]
        for k, e in enumerate(q):
            if e[1] == vid:
                q.pop(k)
                heapq.heapify(q)
                break
        if self.owner.get(c) == me:
            del self.owner[c]

    # ------------------------------------------------------------ tầng 3: thực thi (gọi mỗi chu kỳ điều khiển)
    def place(self, me, cell):
        """Robot đứng yên ở ô khi bắt đầu: giữ ô đó."""
        self.route[me] = {"cells": [cell], "vids": [self._add_visit(cell, -1, me)], "entered": 0, "granted": 0}
        self.owner[cell] = me
        self.park[cell] = (me, -1, None)

    def advance(self, me, xy):
        """Cập nhật ô đã vào, nhả ô đã ra hẳn, khoá thêm ô phía trước nếu tới lượt. Trả về các ô đã khoá phía trước."""
        r = self.route[me]
        cells, vids = r["cells"], r["vids"]
        cur = self.G.cell(*xy)
        while r["entered"] < r["granted"] and cells[r["entered"] + 1] == cur:
            r["entered"] += 1
        # nhả các ô phía sau đã ra hẳn
        for idx in range(0, r["entered"]):
            c = cells[idx]
            if vids[idx] is None:
                continue
            cx, cy = self.G.xy(*c)
            if max(abs(xy[0] - cx), abs(xy[1] - cy)) >= CLEAR and c not in cells[r["entered"]:r["granted"] + 1]:
                self._drop_visit(c, vids[idx], me)
                vids[idx] = None
        # khoá thêm phía trước: ô chưa bị robot khác khoá (ai tới trước khoá trước)
        while r["granted"] + 1 < len(cells) and r["granted"] - r["entered"] < LOOKAHEAD:
            idx = r["granted"] + 1
            c = cells[idx]
            if self.owner.get(c) not in (None, me):
                break
            # ô kế tiếp là ô cụt cuối đường (ô cạnh lỗ, ô nhận hàng, ô sạc) mà robot khác còn ở trong: không khoá ô lối
            # vào, vì đó là đường ra duy nhất của robot kia -> 2 robot chờ nhau mãi
            if idx + 1 == len(cells) - 1 and self.dead_end(cells[idx + 1]) and self.owner.get(cells[idx + 1]) not in (None, me):
                break
            self.owner[c] = me
            r["granted"] = idx
        return cells[r["entered"]:r["granted"] + 1]

    def dead_end(self, c):
        r = self.rules.role.get(c)
        return self.G.kind(*c) in "IC" or (r is not None and r[0] == "col" and r[1] == "drop")

    def waits_for(self, me):
        """Robot đang chờ ô do robot nào khoá (None nếu không chờ)."""
        r = self.route[me]
        idx = r["granted"] + 1
        if idx >= len(r["cells"]) or r["granted"] > r["entered"]:
            return None
        o = self.owner.get(r["cells"][idx])
        return o if o not in (None, me) else None

    def held_by_others(self, me):
        return {c for c, o in self.owner.items() if o != me}

    def done(self, me):
        r = self.route[me]
        return r["entered"] == len(r["cells"]) - 1

    def cleanup(self, t_now):
        """Bỏ các khoá giữ chỗ đã qua (đỡ tốn bộ nhớ)."""
        for k in [k for k in self.res if k[2] < t_now - 5]:
            del self.res[k]
