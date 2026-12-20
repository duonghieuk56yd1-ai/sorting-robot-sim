"""Bước 8: chạy thử robot tự vẽ (agv_tu_ve.xml) trên sàn có mã QR, dùng luôn bộ điều khiển và bộ đọc QR của repo.

  python thu_robot.py              # mở cửa sổ xem
  python thu_robot.py --headless   # chỉ in số đo (máy không màn hình: thêm MUJOCO_GL=egl phía trước)
  python thu_robot.py --scene ../huong_dan_freecad/mujoco/cad_thu.xml   # robot dùng hình vẽ từ FreeCAD

Kịch bản: đọc mã QR ở ô (0, 0) -> chạy tới ô (0.8, 0) -> đọc mã -> lật khay đổ kiện sang phải -> hạ khay.
"""
import argparse
import math
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]                                  # thư mục gốc repo sorting-robot-sim
sys.path.insert(0, str(ROOT))
from controller.agv import AgvController  # noqa: E402
from sim.qr import QrReader, pose_from_fix  # noqa: E402


def show(m, d, title):
    s = lambda n: d.sensor(n).data                      # noqa: E731
    print(f"[{title}] t = {d.time:.1f} s")
    print(f"   hụt sàn  {[round(float(s(n)[0]) * 1000) for n in ('cliff_fl', 'cliff_fr', 'cliff_bl', 'cliff_br')]} mm"
          f" | ToF trước {s('tof_f')[0]:.2f} m | có kiện {s('parcel_f')[0]:.2f} / {s('parcel_b')[0]:.2f} m"
          f" | khay {math.degrees(s('tilt')[0]):.1f}° | áp {s('cyl_force')[0] / 4.9087e-4 / 1e5:.1f} bar")


def read_qr(reader, ctl, cell):
    x, y, yaw = ctl.pose()
    fix = reader.read(ctl.d)
    if fix is None:
        print("   QR: không thấy trọn mã")
        return
    qx, qy, qyaw = pose_from_fix(fix, cell, yaw)
    print(f"   QR ô {cell}: robot lệch tâm ô ({fix.dx * 1000:+.1f}, {fix.dy * 1000:+.1f}) mm -> vị trí "
          f"({qx:.3f}, {qy:.3f}), hướng {math.degrees(qyaw):.1f}°  | thật ({x:.3f}, {y:.3f}), {math.degrees(yaw):.1f}°")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--scene", default=str(HERE / "buoc_8_thu.xml"), help="file cảnh MJCF có robot + sàn QR + kiện")
    args = ap.parse_args()
    m = mujoco.MjModel.from_xml_path(args.scene)
    d = mujoco.MjData(m)
    ctl = AgvController(m, d, "", str(ROOT / "config/robot.yaml"))
    reader = QrReader(m)
    viewer = None if args.headless else mujoco.viewer.launch_passive(m, d)

    def run_until_idle(limit=30.0):
        t_end = d.time + limit
        while (not ctl.idle()) and d.time < t_end:
            ctl.update(m.opt.timestep)
            mujoco.mj_step(m, d)
            if viewer is not None:
                if not viewer.is_running():
                    sys.exit(0)
                viewer.sync()
                time.sleep(m.opt.timestep)

    ctl.wait(0.5)
    run_until_idle()
    show(m, d, "đứng ở ô (0, 0), có kiện")
    read_qr(reader, ctl, (0.0, 0.0))
    ctl.goto(0.8, 0.0)
    run_until_idle()
    show(m, d, "tới ô (0.8, 0)")
    read_qr(reader, ctl, (0.8, 0.0))
    ctl.tilt().wait(0.5)
    run_until_idle()
    show(m, d, "lật khay")
    ctl.level()
    run_until_idle()
    show(m, d, "hạ khay")
    px, py, _ = d.body("parcel").xpos
    print(f"Kiện nằm ở ({px:.2f}, {py:.2f}): {'đã đổ sang phải robot' if py < -0.3 else 'vẫn trên khay'}")
    reader.close()
    if viewer is not None:
        while viewer.is_running():
            viewer.sync()
            time.sleep(0.02)


if __name__ == "__main__":
    main()
