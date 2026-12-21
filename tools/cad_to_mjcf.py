#!/usr/bin/env python3
"""Gắn mesh xuất từ FreeCAD vào robot: models/robot/robot.xml + cad/manifest.json -> models/robot/robot_cad.xml

- Vật lý (khối lượng, va chạm, khớp, xi lanh, cảm biến) giữ nguyên từ robot.xml (sinh bởi gen_robot.py).
- Mesh CAD chỉ để nhìn (group 2, không va chạm, không khối lượng).
- Hình khối cũ: va chạm -> group 3, hình trang trí -> group 4 (ẩn mặc định; bật lại trong viewer: Group enable).
Mesh xuất ở hệ toạ độ robot (tư thế nhà), script tự đổi sang hệ toạ độ từng body.
Chạy:  python3 tools/cad_to_mjcf.py            # sau khi chạy macro tools/freecad/export_links.FCMacro
"""
import json
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
RDIR = ROOT / "models/robot"


def main():
    man = json.loads((RDIR / "cad/manifest.json").read_text(encoding="utf-8"))
    scale = {"mm": 0.001, "m": 1.0}[man["unit"]]
    spec = mujoco.MjSpec.from_file(str(RDIR / "robot.xml"))
    m = spec.compile()
    d = mujoco.MjData(m)
    mujoco.mj_kinematics(m, d)                                     # tư thế qpos0 = khay ngang, cần rút

    for g in spec.geoms:                                           # cất hình khối cũ sang group ẩn
        visual = g.contype == 0 and g.conaffinity == 0
        g.group = 4 if visual else 3

    for link, parts in man["links"].items():
        body = spec.body(link)
        if body is None:
            print(f"bỏ qua {link}: robot.xml không có body này")
            continue
        p, q = d.xpos[m.body(link).id], d.xquat[m.body(link).id]
        qi = np.zeros(4)
        mujoco.mju_negQuat(qi, q)                                  # R_b^T
        pos = np.zeros(3)
        mujoco.mju_rotVecQuat(pos, -p, qi)                         # -R_b^T p_b
        for part in parts:
            name = f"cad_{Path(part['file']).stem}"
            spec.add_mesh(name=name, file="cad/meshes/" + part["file"],
                          scale=[scale] * 3, inertia=mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL)
            body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=name, pos=pos, quat=qi,
                          contype=0, conaffinity=0, group=2, density=0, rgba=part["rgba"])
    spec.compile()
    out = RDIR / "robot_cad.xml"
    out.write_text("<!-- SINH TỰ ĐỘNG bởi tools/cad_to_mjcf.py. Đừng sửa tay. -->\n" + spec.to_xml(), encoding="utf-8")
    print(f"{out}: {sum(len(v) for v in man['links'].values())} mesh / {len(man['links'])} link")


if __name__ == "__main__":
    main()
