"""Dòng đơn hàng đổ về 15 băng tải nhận hàng.

Mỗi đơn = 1 kiện, có sẵn địa chỉ đích (1 trong 224 lỗ) ngay khi vào hệ thống, giống mã vạch quét ở đầu băng.
Kiện về các băng không đều:
  - mỗi băng có tỉ trọng riêng (băng đông, băng vắng);
  - mỗi băng có lúc ngừng (đầu vào hết xe, đổi ca...): ngừng 40–120 s rồi chạy lại, khoảng 20% thời gian;
  - địa chỉ đích không đều: vài xã / phường nhiều kiện hơn hẳn.
Kiện chưa lên được băng (băng đầy) nằm chờ trong backlog của băng đó.
"""
from collections import deque

import numpy as np


class Orders:
    def __init__(self, gm, rate_per_h=1800.0, seed=11, idle_frac=0.2):
        self.rng = np.random.default_rng(seed)
        self.lanes = [p["id"] for p in gm["pickups"]]
        self.holes = gm["holes"]
        w = self.rng.lognormal(0.0, 0.5, len(self.lanes))
        self.lane_rate = dict(zip(self.lanes, rate_per_h / 3600.0 * w / w.sum()))    # kiện / s mỗi băng
        hw = self.rng.lognormal(0.0, 0.8, len(self.holes))
        self.hole_p = hw / hw.sum()
        self.idle_frac = idle_frac
        self.on = {l: True for l in self.lanes}
        self.switch_at = {l: float(self.rng.uniform(20, 200)) for l in self.lanes}
        self.backlog = {l: deque() for l in self.lanes}
        self.all = []
        self.t_last = 0.0

    def step(self, t):
        dt = t - self.t_last
        if dt <= 0:
            return
        self.t_last = t
        for l in self.lanes:
            if t >= self.switch_at[l]:                    # băng chuyển giữa có kiện / ngừng
                self.on[l] = not self.on[l]
                mean_on = 80.0 * (1 - self.idle_frac) / self.idle_frac
                self.switch_at[l] = t + (float(self.rng.uniform(40, 120)) if not self.on[l]
                                         else float(self.rng.exponential(mean_on)) + 20)
            if self.on[l] and self.rng.random() < self.lane_rate[l] / (1 - self.idle_frac) * dt:
                k = int(self.rng.choice(len(self.holes), p=self.hole_p))
                o = {"id": len(self.all) + 1, "lane": l, "hole": self.holes[k], "t_arr": t,
                     "t_belt": None, "t_pick": None, "t_done": None, "ok": None}
                self.backlog[l].append(o)
                self.all.append(o)

    def summary(self, t_from=0.0):
        arr = [o for o in self.all if o["t_arr"] >= t_from]
        picked = [o for o in arr if o["t_pick"] is not None]
        done = [o for o in arr if o["t_done"] is not None]
        waits = [o["t_pick"] - o["t_arr"] for o in picked]
        return {"arrived": len(arr), "picked": len(picked), "done": len(done),
                "right_bag": sum(1 for o in done if o["ok"]),
                "wait_avg": float(np.mean(waits)) if waits else float("nan"),
                "wait_p90": float(np.percentile(waits, 90)) if waits else float("nan"),
                "wait_max": float(max(waits)) if waits else float("nan")}
