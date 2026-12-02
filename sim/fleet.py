"""Đội AGV thật (models/robot/robot.xml): gắn N robot vào cảnh và bọc mỗi robot bằng AgvController.

Lớp Agv có cùng giao diện với robot giả (name, xy, yaw, busy(), go(points, t), update(t, d, z)) để bộ điều khiển
trạm và cầu nối ROS 2 dùng được cho cả hai loại.
"""
import math
import sys
from pathlib import Path

import mujoco
import numpy as np
import yaml

from . import ROOT

sys.path.insert(0, str(ROOT))
from controller.agv import AgvController  # noqa: E402

ROBOT_XML = ROOT / "models/robot/robot.xml"


def attach_robots(spec, spawns, floor_z, root=ROOT):
    """Gắn 1 bản robot.xml cho mỗi vị trí xuất hiện, tên có tiền tố '<id>/' (vd R01/agv, R01/wheel_l)."""
    for sp in spawns:
        robot = mujoco.MjSpec.from_file(str(Path(root) / "models/robot/robot.xml"))
        yaw = math.radians(sp["yaw_deg"])
        frame = spec.worldbody.add_frame(pos=[sp["xy"][0], sp["xy"][1], floor_z],
                                         quat=[math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])
        spec.attach(robot, prefix=f"{sp['robot']}/", frame=frame)


class Agv:
    def __init__(self, m, d, name, robot_cfg):
        self.name = name
        self.ctl = AgvController(m, d, f"{name}/", robot_cfg)
        self.body = self.ctl.body
        self.dt = m.opt.timestep

    @property
    def xy(self):
        x, y, _ = self.ctl.pose()
        return np.array([x, y])

    @property
    def yaw(self):
        return self.ctl.pose()[2]

    def busy(self):
        return not self.ctl.idle()

    def go(self, pts, t=None):
        for p in pts:
            self.ctl.goto(*p)

    def route_to(self, grid, goal):
        """Tìm đường trên lưới và chạy tới ô goal. Đang đứng ở ô nhận hàng (dưới gầm máng) thì lùi ra 1 ô trước."""
        start = grid.cell(*self.xy)
        pts = []
        if grid.kind(*start) == "I":
            start = (start[0], start[1] - 1)          # ô nhận hàng ở mép Bắc: lùi về phía Nam
            pts.append(grid.xy(*start))
        cells = grid.path(start, goal)
        if cells is None:
            return False
        pts += [grid.xy(*c) for c in grid.corners(cells)][1:]
        self.go(pts)
        return True

    def update(self, t, d, z):
        self.ctl.update(self.dt)


def make_fleet(m, d, spawns, root=ROOT):
    rcfg = yaml.safe_load((Path(root) / "config/robot.yaml").read_text(encoding="utf-8"))
    return [Agv(m, d, sp["robot"], rcfg) for sp in spawns]
