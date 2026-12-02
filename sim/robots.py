"""Robot giả: thân + khay có gờ, di chuyển bằng mocap theo chuỗi điểm (dùng tới khi có models/robot/robot.xml)."""
import mujoco
import numpy as np

SPEED = 0.8        # m/s trên đoạn thẳng
BODY = (0.2, 0.2, 0.22)
TRAY = (0.92, 0.92, 0.93)
RIM = (0.62, 0.07, 0.09)


def add_placeholder_robot(spec, name, xy, z, yaw_deg=0.0):
    rb = spec.worldbody.add_body(name=name, pos=[xy[0], xy[1], z], mocap=True,
                                 quat=[np.cos(np.radians(yaw_deg) / 2), 0, 0, np.sin(np.radians(yaw_deg) / 2)])
    box = mujoco.mjtGeom.mjGEOM_BOX
    rb.add_geom(type=box, size=[0.25, 0.25, 0.14], pos=[0, 0, 0.16], rgba=[*BODY, 1])
    rb.add_geom(type=box, size=[0.26, 0.26, 0.01], pos=[0, 0, 0.31], rgba=[*TRAY, 1])
    for sx, sy, hx, hy in ((0, 0.25, 0.26, 0.01), (0, -0.25, 0.26, 0.01), (0.25, 0, 0.01, 0.26), (-0.25, 0, 0.01, 0.26)):
        rb.add_geom(type=box, size=[hx, hy, 0.03], pos=[sx, sy, 0.35], rgba=[*RIM, 1])
    return rb


def _smooth(s):
    s = min(max(s, 0.0), 1.0)
    return s * s * (3 - 2 * s)


class MocapRobot:
    """Chạy lần lượt qua các điểm (x, y), mỗi đoạn tăng tốc / giảm tốc êm (smoothstep)."""

    def __init__(self, m, name, xy, yaw_deg=0.0, speed=SPEED):
        self.name = name
        self.mid = m.body(name).mocapid[0]
        self.xy = np.array(xy, float)
        self.yaw = np.radians(yaw_deg)
        self.speed = speed
        self.path, self.seg, self.t0 = [], 0, 0.0

    def go(self, pts, t):
        self.path = [self.xy.copy()] + [np.array(p, float) for p in pts]
        self.seg, self.t0 = 0, t

    def busy(self):
        return self.seg < len(self.path) - 1

    def update(self, t, d, z):
        if self.busy() and t >= self.t0:
            a, b = self.path[self.seg], self.path[self.seg + 1]
            dist = np.linalg.norm(b - a)
            if dist > 1e-6:                            # quay đầu theo hướng đoạn đang chạy (quay tại chỗ)
                self.yaw = np.arctan2(b[1] - a[1], b[0] - a[0])
            s = (t - self.t0) / max(dist / self.speed, 0.3)
            self.xy = a + (b - a) * _smooth(s)
            if s >= 1:
                self.seg, self.t0, self.xy = self.seg + 1, t, b.copy()
        d.mocap_pos[self.mid] = [self.xy[0], self.xy[1], z]
        d.mocap_quat[self.mid] = [np.cos(self.yaw / 2), 0, 0, np.sin(self.yaw / 2)]
