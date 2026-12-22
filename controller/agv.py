"""Bộ điều khiển 1 AGV: dẫn động vi sai + khay lật 1 phía (sang phải) bằng xi lanh khí nén.

Lệnh (xếp hàng đợi, làm lần lượt):
  goto(x, y)     quay tại chỗ hướng về đích rồi chạy thẳng, bám đoạn thẳng; dừng trong 2 cm.
                 Đích gần (< 1 m) ngay sau lưng thì chạy lùi, không quay (vd lùi ra khỏi gầm máng)
  face(yaw)      quay tại chỗ tới hướng yaw (rad)
  face_right_to(x, y)  quay tại chỗ để điểm (x, y) nằm bên PHẢI robot (phía khay lật)
  tilt()         2 xi lanh điện đẩy ra: khay lật sang phải tới cuối hành trình
  level()        2 xi lanh rút về: khay hạ về nằm ngang
  wait(s)        đứng yên s giây
Vị trí lấy từ thân robot trong MuJoCo (thay cho đọc mã QR + encoder ở robot thật).
"""
import math

import numpy as np
import yaml

V_MAX = 1.2          # m/s
V_BACK = 0.3         # m/s khi lùi (ra khỏi gầm máng)
W_MAX = 2.0          # rad/s quay tại chỗ
A_MAX = 0.8          # m/s² tăng / giảm tốc (giữ kiện không trượt trên khay)
POS_TOL = 0.02       # m
YAW_TOL = math.radians(2)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class AgvController:
    def __init__(self, m, d, prefix, robot_cfg):
        if isinstance(robot_cfg, str):
            robot_cfg = yaml.safe_load(open(robot_cfg, encoding="utf-8"))
        self.m, self.d, self.p = m, d, prefix
        self.r = robot_cfg["wheels"]["radius"]
        self.track = robot_cfg["wheels"]["track"]
        self.speed = robot_cfg["cylinder"]["speed"]          # m/s cần xi lanh điện
        self.max_tilt = math.radians(robot_cfg["tray"]["max_tilt_deg"]) * 0.9
        self.body = m.body(prefix + "agv").id
        self.a_l, self.a_r = m.actuator(prefix + "wheel_l").id, m.actuator(prefix + "wheel_r").id
        self.a_cyl = [m.actuator(prefix + ("cyl" if k == 0 else f"cyl{k + 1}")).id
                      for k in range(len(robot_cfg["cylinder"]["xs"]))]
        self.j_tilt = m.joint(prefix + "tilt").id
        self.queue, self.cmd, self.t_cmd = [], None, 0.0
        self.cmd_last, self.seg0 = None, (0.0, 0.0)
        self.v = 0.0                                    # vận tốc tiến đang đặt (để giới hạn gia tốc)
        self.valve = 0.0                                # tốc độ cần xi lanh điện (m/s): + lật, - hạ

    # ------------------------------------------------------------ trạng thái
    def pose(self):
        x, y = self.d.xpos[self.body][:2]
        R = self.d.xmat[self.body].reshape(3, 3)
        return x, y, math.atan2(R[1, 0], R[0, 0])

    def tilt_angle(self):
        return self.d.qpos[self.m.jnt_qposadr[self.j_tilt]]

    def idle(self):
        return self.cmd is None and not self.queue

    # ------------------------------------------------------------ lệnh
    def goto(self, x, y):
        self.queue.append(("goto", (x, y)))
        return self

    def face(self, yaw):
        self.queue.append(("face", yaw))
        return self

    def face_right_to(self, x, y):
        self.queue.append(("face_right", (x, y)))
        return self

    def tilt(self):
        self.queue.append(("tilt", None))
        return self

    def level(self):
        self.queue.append(("level", None))
        return self

    def wait(self, sec):
        self.queue.append(("wait", sec))
        return self

    # ------------------------------------------------------------ vòng lặp
    def _wheels(self, v, w):
        self.d.ctrl[self.a_l] = (v - w * self.track / 2) / self.r
        self.d.ctrl[self.a_r] = (v + w * self.track / 2) / self.r

    def update(self, dt):
        t = self.d.time
        if self.cmd is None and self.queue:
            prev = self.cmd_last
            self.cmd, self.t_cmd = self.queue.pop(0), t
            if self.cmd[0] == "goto":
                # đoạn thẳng cần bám: từ đích của lệnh goto trước (nếu nối tiếp) hoặc từ vị trí hiện tại
                self.seg0 = prev[1] if prev and prev[0] == "goto" else self.pose()[:2]
            self.cmd_last = self.cmd
        v_goal, w = 0.0, 0.0
        if self.cmd is not None:
            kind, arg = self.cmd
            if kind == "goto":
                x, y, yaw = self.pose()
                sx, sy = self.seg0
                L = math.hypot(arg[0] - sx, arg[1] - sy)
                if L < 1e-6:
                    self.cmd = None
                else:
                    ux, uy = (arg[0] - sx) / L, (arg[1] - sy) / L
                    remain = (arg[0] - x) * ux + (arg[1] - y) * uy      # còn bao xa dọc đoạn thẳng
                    cross = -(x - sx) * uy + (y - sy) * ux               # lệch ngang (dương: lệch sang trái)
                    seg_yaw = math.atan2(uy, ux)
                    err = wrap(seg_yaw - yaw)
                    back = abs(err) > math.radians(150) and L < 1.0      # đích ngay sau lưng, gần: chạy lùi
                    if back:
                        err = wrap(err + math.pi)
                    if remain < POS_TOL:
                        self.cmd = None
                    elif abs(err) > math.radians(10):                    # lệch hướng nhiều: phanh hẳn rồi quay tại chỗ
                        if abs(self.v) < 0.05:
                            w = max(-W_MAX, min(W_MAX, 3.0 * err))
                    else:                                                # chạy thẳng, bám đoạn thẳng (sửa lệch ngang)
                        v_goal = min(V_MAX, math.sqrt(2 * A_MAX * max(remain - POS_TOL / 2, 0)))
                        want = seg_yaw - math.atan(1.5 * cross)
                        if back:
                            v_goal = -min(V_BACK, v_goal)
                            want = wrap(seg_yaw + math.pi) + math.atan(1.5 * cross)
                        w = max(-W_MAX, min(W_MAX, 4.0 * wrap(want - yaw)))
            elif kind in ("face", "face_right"):
                x, y, yaw = self.pose()
                if kind == "face":
                    target = arg
                else:                                   # hướng sao cho vector tới điểm trùng vector bên phải robot
                    hx, hy = arg[0] - x, arg[1] - y
                    target = math.atan2(hx, -hy)
                err = wrap(target - yaw)
                if abs(err) < YAW_TOL:
                    self.cmd = None
                else:
                    w = max(-W_MAX, min(W_MAX, 3.0 * err))
            elif kind in ("tilt", "level"):
                self.valve = self.speed if kind == "tilt" else -self.speed
                ang = self.tilt_angle()
                done = ang > self.max_tilt if kind == "tilt" else ang < math.radians(1)
                if done or t - self.t_cmd > 3.0:
                    self.cmd = None
            elif kind == "wait" and t - self.t_cmd >= arg:
                self.cmd = None
        # giới hạn gia tốc tiến
        dv = max(-A_MAX * dt, min(A_MAX * dt, v_goal - self.v))
        self.v += dv
        self._wheels(self.v, w)
        self.d.ctrl[self.a_cyl] = self.valve
