#!/usr/bin/env python3
"""Mở cửa sổ MuJoCo xem cảnh (mặc định models/scene.xml).

Chạy:  python3 tools/view_world.py [đường_dẫn.xml]
Trong cửa sổ: chuột trái xoay, chuột phải kéo, cuộn để zoom; Tab ẩn/hiện bảng; phím [ ] đổi camera.
"""
import sys
from pathlib import Path

import mujoco
import mujoco.viewer

ROOT = Path(__file__).resolve().parents[1]

path = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "models/scene.xml"
model = mujoco.MjModel.from_xml_path(str(path))
mujoco.viewer.launch(model)
