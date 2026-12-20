"""Dựng cảnh MuJoCo: kho (models/scene.xml) + đội robot ở vị trí xuất hiện + kiện hàng trên băng.

robots: "agv" = robot thật (models/robot/robot.xml + AgvController), "placeholder" = robot giả mocap, None = không robot.
"""
from pathlib import Path

import mujoco
import numpy as np

from . import ROOT
from .conveyor import spawn_parcels, spawn_pool
from .robots import MocapRobot, add_placeholder_robot


FAST_TIMESTEP = 0.004   # bước mô phỏng khi chạy cả đội (đã thử ổn định với cửa máng, xi lanh khí nén, kiện trượt)


def build(gm, root=ROOT, robots="agv", parcels=True, seed=3, fast=True):
    """Trả về (model, data, danh sách robot, danh sách kiện (tên, id dãy)).

    fast: bước 4 ms và tắt tính cảm biến tự động (40 tia ToF quét cả kho mỗi bước tốn ~2/3 thời gian);
    cần số đo cảm biến thì gọi mujoco.mj_sensorPos(m, d) ngay lúc đọc.
    """
    spec = mujoco.MjSpec.from_file(str(Path(root) / "models/scene.xml"))
    fz = gm["floor_z"]
    spawns = gm["spawns"]
    if robots == "agv":
        from .fleet import attach_robots
        attach_robots(spec, spawns, fz, root)
    elif robots == "placeholder":
        for sp in spawns:
            add_placeholder_robot(spec, sp["robot"], sp["xy"], fz, sp["yaw_deg"])
    if parcels == "pool":                              # kiện dự trữ cho chạy liên tục (Feeder đưa lên băng)
        plist = spawn_pool(spec, gm, 100, seed)
    else:
        plist = spawn_parcels(spec, gm, np.random.default_rng(seed)) if parcels else []
    m = spec.compile()
    if fast:
        m.opt.timestep = FAST_TIMESTEP
        m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_SENSOR
    d = mujoco.MjData(m)
    if robots == "agv":
        from .fleet import make_fleet
        fleet = make_fleet(m, d, spawns, root)
    elif robots == "placeholder":
        fleet = [MocapRobot(m, sp["robot"], sp["xy"], sp["yaw_deg"]) for sp in spawns]
        for rb in fleet:
            rb.update(0.0, d, fz)
    else:
        fleet = []
    mujoco.mj_forward(m, d)
    return m, d, fleet, plist
