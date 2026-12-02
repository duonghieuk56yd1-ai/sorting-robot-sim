"""Node sim_bridge: chạy mô phỏng MuJoCo của kho và đẩy lên ROS 2 để xem trên RViz.

Phát:
  /map                      nav_msgs/OccupancyGrid   lưới ô (0 = robot đi được, 100 = không), latched
  /warehouse/markers        MarkerArray              mô hình kho tĩnh: ô sàn, lỗ, bao, băng tải, máng, dock, nhãn; latched
  /robots/markers           MarkerArray              hình robot trong khung <robot>/base_link; latched
  /sim/markers              MarkerArray              kiện hàng + cửa máng theo thời gian thực
  /tf                       map -> <robot>/base_link cho cả đội
Nhận:
  /<robot>/goal_cell        geometry_msgs/Point      x = i, y = j: robot tìm đường ngắn nhất trên lưới và chạy tới ô đó

Robot là AGV thật (models/robot/robot.xml + controller/agv.py), xuất hiện ở 40 dock sạc. Trạm nhận hàng tự mở cửa máng khi có robot
trống đứng ở ô nhận hàng, nên gửi 1 robot tới ô N.. là thấy kiện rơi vào khay.
"""
import sys
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import MarkerArray

from . import markers


def find_root(start):
    """Tìm thư mục gốc dự án (có maps/grid_map.json) đi ngược lên từ start."""
    for p in [Path(start).resolve(), *Path(start).resolve().parents]:
        if (p / "maps/grid_map.json").exists():
            return p
    return None


LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class SimBridge(Node):
    def __init__(self):
        super().__init__("sim_bridge")
        default_root = find_root(__file__) or find_root(Path.cwd())
        root = Path(self.declare_parameter("root", str(default_root or "")).value)
        if not (root / "maps/grid_map.json").exists():
            raise RuntimeError(f"Không thấy dự án ở '{root}'. Truyền tham số root:=<đường dẫn sorting-robot-sim>")
        self.rate = self.declare_parameter("rate", 50.0).value
        with_parcels = self.declare_parameter("parcels", True).value
        with_viewer = self.declare_parameter("viewer", False).value

        sys.path.insert(0, str(root))                  # dùng lõi mô phỏng chung ở <root>/sim
        import mujoco
        from sim import load_config, load_map
        from sim.conveyor import Conveyors
        from sim.grid import GridMap
        from sim.scene import build
        from sim.station import Stations

        self.mujoco = mujoco
        self.gm, self.cfg = load_map(root), load_config(root)
        self.grid = GridMap(self.gm)
        self.m, self.d, self.fleet, self.parcels = build(self.gm, root, parcels=with_parcels)
        self.conv = Conveyors(self.m, self.gm, self.parcels)
        self.stations = Stations(self.m, self.gm)
        self.fz = self.gm["floor_z"]
        self.substeps = max(1, round(1.0 / (self.rate * self.m.opt.timestep)))
        self.tick = 0

        # geom động để vẽ: kiện (màu thật) + cửa máng (đỏ) + khay từng robot (trắng, thấy được lúc lật)
        self.dyn_geoms = []
        for name, _ in self.parcels:
            g = self.m.body(name).geomadr[0]
            self.dyn_geoms.append((g, self.m.geom_rgba[g][:3]))
        for p in self.gm["pickups"]:
            self.dyn_geoms.append((self.m.body(f"gate_{p['conveyor']}").geomadr[0], markers.RED))
        for rb in self.fleet:
            self.dyn_geoms.append((self.m.geom(f"{rb.name}/tray").id, markers.WHITE))
            self.dyn_geoms.append((self.m.geom(f"{rb.name}/lip_l").id, markers.RED))

        self.tfb = TransformBroadcaster(self)
        self.pub_map = self.create_publisher(OccupancyGrid, "/map", LATCHED)
        self.pub_wh = self.create_publisher(MarkerArray, "/warehouse/markers", LATCHED)
        self.pub_rb = self.create_publisher(MarkerArray, "/robots/markers", LATCHED)
        self.pub_dyn = self.create_publisher(MarkerArray, "/sim/markers", 10)
        for rb in self.fleet:
            self.create_subscription(Point, f"/{rb.name}/goal_cell", lambda msg, rb=rb: self.on_goal(rb, msg), 10)
        self.publish_static()

        self.viewer = None
        if with_viewer:
            import mujoco.viewer
            self.viewer = mujoco.viewer.launch_passive(self.m, self.d)
        self.create_timer(1.0 / self.rate, self.step)
        self.get_logger().info(f"Kho {self.gm['nx']}x{self.gm['ny']} ô, {len(self.fleet)} robot, {len(self.parcels)} kiện; "
                               f"mô phỏng {self.rate:g} Hz x {self.substeps} bước. Gửi lệnh: "
                               f"ros2 topic pub --once /R01/goal_cell geometry_msgs/msg/Point '{{x: 21, y: 25}}'")

    # ------------------------------------------------------------ tĩnh
    def publish_static(self):
        now = self.get_clock().now().to_msg()
        g = OccupancyGrid()
        g.header.frame_id, g.header.stamp = "map", now
        g.info.resolution = float(self.grid.c)
        g.info.width, g.info.height = self.grid.nx, self.grid.ny
        g.info.origin.position.x, g.info.origin.position.y = -self.grid.W / 2, -self.grid.H / 2
        g.info.origin.position.z = self.fz - 0.03       # nằm ngay dưới mặt sàn, không che ô sàn
        g.info.origin.orientation.w = 1.0
        g.data = [0 if k in "TLIC" else 100 for row in self.gm["grid"] for k in row]
        self.pub_map.publish(g)
        self.pub_wh.publish(markers.warehouse(self.gm, self.cfg, self.grid, now))
        rb = MarkerArray()
        for k, r in enumerate(self.fleet):
            rb.markers.extend(markers.robot(r.name, 10 * k, now))
        self.pub_rb.publish(rb)

    # ------------------------------------------------------------ lệnh
    def on_goal(self, rb, msg):
        goal = (int(round(msg.x)), int(round(msg.y)))
        start = self.grid.cell(*rb.xy)
        if not rb.route_to(self.grid, goal):
            self.get_logger().warn(f"{rb.name}: không tới được ô {goal} (không phải ô robot đi được hoặc bị cô lập)")
            return
        self.get_logger().info(f"{rb.name}: {start} -> {goal}")

    # ------------------------------------------------------------ vòng lặp
    def tray_empty(self, rb):
        for name, _ in self.parcels:
            p = self.d.body(name).xpos
            if abs(p[0] - rb.xy[0]) < 0.26 and abs(p[1] - rb.xy[1]) < 0.26 and p[2] - self.fz > 0.3:
                return False
        return True

    def step(self):
        d = self.d
        waiting = self.conv.chute_has_parcel(d)
        opened = self.stations.step(d, self.grid, self.fleet, waiting, self.tray_empty)
        for _ in range(self.substeps):
            self.conv.drive(d, waiting | opened)
            for rb in self.fleet:
                rb.update(d.time, d, self.fz)
            self.mujoco.mj_step(self.m, d)

        now = self.get_clock().now().to_msg()
        tfs = []
        for rb in self.fleet:
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = now, "map", f"{rb.name}/base_link"
            p, q = d.xpos[rb.body], d.xquat[rb.body]
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, p)
            t.transform.rotation.w, t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z = map(float, q)
            tfs.append(t)
        self.tfb.sendTransform(tfs)
        self.tick += 1
        if self.tick % max(1, int(self.rate / 10)) == 0:      # vật động 10 Hz
            self.pub_dyn.publish(markers.dynamic(self.m, d, self.dyn_geoms, now))
        if self.viewer is not None and self.viewer.is_running():
            self.viewer.sync()


def main():
    rclpy.init()
    node = SimBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.viewer is not None:
            node.viewer.close()
        node.destroy_node()
        rclpy.try_shutdown()
