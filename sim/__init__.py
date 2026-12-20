"""Lõi mô phỏng dùng chung cho tools/ (demo) và ros2_ws/ (cầu nối ROS 2).

- grid.py      bản đồ lưới: đổi ô <-> toạ độ, tìm đường ngắn nhất trên ô robot đi được
- scene.py     dựng cảnh MuJoCo: kho + robot giả + kiện hàng
- conveyor.py  băng tải + cảm biến quang dừng băng khi máng đã có kiện
- fleet.py     đội AGV thật: gắn robot.xml vào cảnh, bọc AgvController, route_to(ô)
- robots.py    robot giả (mocap) chạy theo chuỗi ô
- station.py   bộ điều khiển trạm nhận hàng: mở cửa máng khi có robot trống đứng ở ô nhận hàng
- qr.py        đọc mã QR dưới sàn từ ảnh camera gầm: robot lệch tâm ô bao nhiêu, hướng bao nhiêu
"""
import json
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]


def load_map(root=ROOT):
    return json.loads((Path(root) / "maps/grid_map.json").read_text(encoding="utf-8"))


def load_config(root=ROOT):
    return yaml.safe_load((Path(root) / "config/warehouse.yaml").read_text(encoding="utf-8"))
