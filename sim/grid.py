"""Bản đồ lưới: đổi ô <-> toạ độ thế giới, tìm đường ngắn nhất (BFS 4 hướng) trên các ô robot đi được."""
from collections import deque

DRIVABLE = set("TLIC")


class GridMap:
    def __init__(self, gm):
        self.gm = gm
        self.c, self.nx, self.ny = gm["cell"], gm["nx"], gm["ny"]
        self.W, self.H = self.nx * self.c, self.ny * self.c
        self.floor_z = gm["floor_z"]
        self.rows = gm["grid"]                         # rows[j][i], j = 0 ở phía Nam

    def kind(self, i, j):
        return self.rows[j][i] if 0 <= i < self.nx and 0 <= j < self.ny else "#"

    def drivable(self, i, j):
        return self.kind(i, j) in DRIVABLE

    def xy(self, i, j):
        return ((i + 0.5) * self.c - self.W / 2, (j + 0.5) * self.c - self.H / 2)

    def cell(self, x, y):
        return (int((x + self.W / 2) // self.c), int((y + self.H / 2) // self.c))

    def path(self, start, goal):
        """Danh sách ô từ start tới goal (gồm cả 2 đầu), None nếu không tới được.
        Không đi xuyên qua ô nhận hàng (dưới gầm máng), trừ khi đó là ô xuất phát hoặc ô đích."""
        start, goal = tuple(start), tuple(goal)
        if not self.drivable(*goal):
            return None

        def ok(c):
            return self.drivable(*c) and (self.kind(*c) != "I" or c in (start, goal))
        prev = {start: None}
        q = deque([start])
        while q:
            cur = q.popleft()
            if cur == goal:
                break
            i, j = cur
            for nb in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
                if nb not in prev and ok(nb):
                    prev[nb] = cur
                    q.append(nb)
        if goal not in prev:
            return None
        out, cur = [], goal
        while cur is not None:
            out.append(cur)
            cur = prev[cur]
        return out[::-1]

    def corners(self, cells):
        """Bỏ các ô nằm giữa đoạn thẳng, chỉ giữ điểm rẽ: robot chạy liền mạch trên đoạn thẳng."""
        if len(cells) <= 2:
            return list(cells)
        out = [cells[0]]
        for a, b, c_ in zip(cells, cells[1:], cells[2:]):
            if (b[0] - a[0], b[1] - a[1]) != (c_[0] - b[0], c_[1] - b[1]):
                out.append(b)
        out.append(cells[-1])
        return out
