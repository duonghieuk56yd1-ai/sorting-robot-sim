"""Bộ điều khiển trạm nhận hàng (mỗi dãy 1 trạm).

Cửa máng mở khi: có kiện chờ ở cửa + có robot đứng yên ở ô nhận hàng + khay robot đang trống.
Cửa giữ mở tới khi KHÔNG còn robot nào trong ô nhận hàng (để cửa không đè lên kiện cao trên khay), rồi đóng lại.
Trong lúc cửa mở và GATE_SETTLE giây sau khi đóng, băng của dãy đó dừng để kiện sau không trượt ra theo.
"""


GATE_SETTLE = 1.5   # s


class Stations:
    def __init__(self, m, gm):
        self.pick_cell = {p["id"]: tuple(p["cell"]) for p in gm["pickups"]}
        self.act = {p["id"]: m.actuator(f"gate_{p['conveyor']}").id for p in gm["pickups"]}
        self.open_ctrl = {k: m.actuator_ctrlrange[a][0] for k, a in self.act.items()}
        self.is_open = {k: False for k in self.pick_cell}
        self.closed_at = {k: -99.0 for k in self.pick_cell}

    def step(self, d, grid, robots, waiting, tray_empty):
        """robots: list MocapRobot; waiting: tập dãy có kiện chờ; tray_empty(robot) -> bool.
        Trả về tập dãy đang mở cửa (để dừng băng)."""
        idle_at, occupied = {}, set()
        for rb in robots:
            c = grid.cell(*rb.xy)
            occupied.add(c)
            if not rb.busy():
                idle_at[c] = rb
        for lane, cell in self.pick_cell.items():
            rb = idle_at.get(cell)
            if self.is_open[lane]:
                if cell not in occupied:               # robot đã ra khỏi ô -> đóng cửa
                    self.is_open[lane] = False
                    self.closed_at[lane] = d.time
            elif rb is not None and lane in waiting and tray_empty(rb):
                self.is_open[lane] = True
            d.ctrl[self.act[lane]] = self.open_ctrl[lane] if self.is_open[lane] else 0.0
        # băng còn dừng thêm GATE_SETTLE giây sau khi đóng: cửa cần thời gian hạ xuống, chạy băng ngay thì kiện sau
        # trượt qua cửa chưa đóng kín, rơi xuống sàn
        return {k for k, v in self.is_open.items() if v or d.time - self.closed_at[k] < GATE_SETTLE}
