"""Đọc mã QR dưới sàn bằng camera gầm (qr_cam) của AGV.

Mã QR trong kho là 1 ô vuông tối 80 mm (config/warehouse.yaml: grid.qr) ở tâm mỗi ô lưới 0.8 m. Bộ đọc chỉ cần tìm ra ô vuông đó trong ảnh:
  - tâm ô vuông lệch khỏi tâm ảnh bao nhiêu  -> robot lệch khỏi tâm ô bao nhiêu (x, y trong khung robot)
  - các cạnh ô vuông nghiêng bao nhiêu       -> hướng robot (theo modulo 90°, phần còn lại lấy từ IMU / encoder)
Số hiệu ô (mã thật có ghi trong QR) suy ra từ ô gần nhất theo vị trí ước lượng, vì sai số giữa 2 mã nhỏ hơn nửa ô.

Dùng:
    reader = QrReader(m, prefix="R01/")
    fix = reader.read(d)                    # None nếu không thấy trọn mã trong ảnh
    x, y, yaw = pose_from_fix(fix, cell_xy, yaw_guess)
"""
import math
from dataclasses import dataclass

import mujoco
import numpy as np


@dataclass
class QrFix:
    dx: float          # tâm mã so với tâm robot, theo hướng tiến (m)
    dy: float          # theo hướng sang trái (m)
    yaw_mod: float     # hướng robot so với trục lưới, trong [-45°, 45°) (rad)
    area: float        # diện tích mã đo được (m²), để tự kiểm tra


class QrReader:
    def __init__(self, m, prefix="", size=128, code=0.08, contrast=60):
        self.cam = m.camera(prefix + "qr_cam").id
        self.size, self.code, self.contrast = size, code, contrast
        h = m.cam_pos[self.cam][2]                     # camera cao hơn sàn (gốc thân robot nằm trên mặt sàn)
        self.scale = 2 * h * math.tan(math.radians(m.cam_fovy[self.cam]) / 2) / size   # m mỗi pixel trên sàn
        self.renderer = mujoco.Renderer(m, size, size)

    def image(self, d):
        self.renderer.update_scene(d, camera=self.cam)
        return self.renderer.render()

    def read(self, d, img=None):
        img = self.image(d) if img is None else img
        gray = img.astype(float).mean(axis=2)
        lo, hi = np.percentile(gray, 3), np.percentile(gray, 97)
        if hi - lo < self.contrast:                    # ảnh đều màu: không có mã trong khung
            return None
        dark = gray < (lo + hi) / 2
        if dark[0].any() or dark[-1].any() or dark[:, 0].any() or dark[:, -1].any():
            return None                                # mã chạm mép ảnh: chưa thấy trọn, bỏ qua
        area = dark.sum() * self.scale ** 2
        if not 0.6 < area / self.code ** 2 < 1.4:      # vết tối không cỡ một mã QR (bóng, rác...)
            return None
        v, u = np.nonzero(dark)
        c = (self.size - 1) / 2
        # ảnh: cột tăng -> robot +x (tiến); hàng tăng (xuống dưới) -> robot -y (sang phải)
        dx, dy = (u.mean() - c) * self.scale, -(v.mean() - c) * self.scale
        # hướng cạnh: góc gradient nhân 4 để 4 cạnh của ô vuông cộng dồn cùng pha
        gy, gx = np.gradient(gray)
        mag = np.hypot(gx, gy)
        phi = np.arctan2(-gy, gx)                      # đổi dấu hàng để góc tính theo trục y robot (lên trên)
        theta = 0.25 * math.atan2((mag * np.sin(4 * phi)).sum(), (mag * np.cos(4 * phi)).sum())
        # cạnh mã song song trục lưới; trong khung robot trục lưới nghiêng -yaw  =>  yaw ≡ -theta (mod 90°)
        return QrFix(dx, dy, -theta, area)

    def close(self):
        self.renderer.close()


def wrap90(a):
    return (a + math.pi / 4) % (math.pi / 2) - math.pi / 4


def pose_from_fix(fix, cell_xy, yaw_guess):
    """Vị trí robot trong kho từ 1 lần đọc mã: cell_xy = tâm ô (toạ độ kho), yaw_guess = hướng từ IMU/encoder."""
    yaw = yaw_guess + wrap90(fix.yaw_mod - yaw_guess)  # chọn hướng gần yaw_guess nhất trong 4 khả năng
    c, s = math.cos(yaw), math.sin(yaw)
    x = cell_xy[0] - (c * fix.dx - s * fix.dy)
    y = cell_xy[1] - (s * fix.dx + c * fix.dy)
    return x, y, yaw
