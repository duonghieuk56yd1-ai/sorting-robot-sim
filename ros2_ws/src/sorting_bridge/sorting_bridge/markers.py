"""Dựng MarkerArray cho RViz: mô hình kho tĩnh (khung map), robot (khung từng robot), vật động (kiện, cửa máng)."""
import math

import mujoco
import numpy as np
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

# cùng bảng màu với world MuJoCo
WHITE = (0.95, 0.95, 0.95)
LANE = (0.93, 0.66, 0.65)
RED = (0.62, 0.07, 0.09)
CHARCOAL = (0.17, 0.17, 0.19)
DARK = (0.12, 0.12, 0.13)
STEEL = (0.78, 0.79, 0.81)
TEXT = (0.15, 0.15, 0.17)


def color(rgb, a=1.0):
    return ColorRGBA(r=float(rgb[0]), g=float(rgb[1]), b=float(rgb[2]), a=float(a))


def marker(ns, mid, mtype, frame, stamp, scale, rgb, a=1.0, xyz=(0, 0, 0), quat=(1, 0, 0, 0)):
    m = Marker()
    m.header.frame_id, m.header.stamp = frame, stamp
    m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
    m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, xyz)
    m.pose.orientation.w, m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z = map(float, quat)
    m.scale.x, m.scale.y, m.scale.z = map(float, scale)
    m.color = color(rgb, a)
    return m


def text(ns, mid, frame, stamp, xyz, label, size=0.45, rgb=TEXT):
    m = marker(ns, mid, Marker.TEXT_VIEW_FACING, frame, stamp, (0, 0, size), rgb, xyz=xyz)
    m.text = label
    return m


def cube_list(ns, mid, stamp, centers, scale, rgb, a=1.0):
    m = marker(ns, mid, Marker.CUBE_LIST, "map", stamp, scale, rgb, a)
    m.points = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in centers]
    return m


def warehouse(gm, cfg, grid, stamp):
    """Mô hình kho tĩnh trong khung map (cùng toạ độ với world MuJoCo)."""
    c, fz = gm["cell"], gm["floor_z"]
    th = cfg["floor"]["thickness"]
    hs, bag_h = cfg["hole"]["size"], cfg["hole"]["bag_height"]
    out = MarkerArray()
    ids = iter(range(10_000))

    # ô sàn: trục chính / ô nhận hàng trắng, làn / ô sạc đỏ nhạt; chừa khe làm đường kẻ ô
    groups = {"T": [], "I": [], "L": [], "C": [], "H": []}
    for j, row in enumerate(gm["grid"]):
        for i, k in enumerate(row):
            if k in groups:
                x, y = grid.xy(i, j)
                groups[k].append((x, y, fz - 0.01))
    tile = (c - 0.03, c - 0.03, 0.02)
    out.markers.append(cube_list("floor", next(ids), stamp, groups["T"] + groups["I"], tile, WHITE))
    out.markers.append(cube_list("floor", next(ids), stamp, groups["L"] + groups["C"], tile, LANE))
    # lỗ thả: viền đỏ + miệng lỗ tối + bao hứng bên dưới
    out.markers.append(cube_list("holes", next(ids), stamp, groups["H"], (c, c, 0.02), RED))
    out.markers.append(cube_list("holes", next(ids), stamp, [(x, y, fz - 0.005) for x, y, _ in groups["H"]],
                                 (hs, hs, 0.022), DARK))
    bag_top = fz - th - 0.02
    out.markers.append(cube_list("bags", next(ids), stamp, [(x, y, bag_top - bag_h / 2) for x, y, _ in groups["H"]],
                                 (hs + 0.04, hs + 0.04, bag_h), CHARCOAL, 0.9))
    # mã QR ở tâm ô robot đi
    qr = [(x, y, fz + 0.002) for k in "TILC" for x, y, _ in groups[k]]
    out.markers.append(cube_list("qr", next(ids), stamp, qr, (cfg["grid"]["qr"], cfg["grid"]["qr"], 0.004), DARK))

    # 15 dãy nhận hàng: băng tải + máng dốc + cửa treo
    cv = gm["conveyor"]
    ch, gt = cv["chute"], cv["gate"]
    E = grid.H / 2
    yT, zT = E + ch["top_out"], fz + cv["height"]
    yB, zB = E - ch["overhang"], fz + ch["bottom"]
    dy, dz = yT - yB, zT - zB
    Lc, ang = math.hypot(dy, dz), math.atan2(dz, dy)
    qx = (math.cos(ang / 2), math.sin(ang / 2), 0, 0)
    bw, bl = cv["width"], cv["length"]
    for p in gm["pickups"]:
        x = p["xy"][0]
        out.markers.append(marker("conveyor", next(ids), Marker.CUBE, "map", stamp, (bw, bl, 0.06), DARK,
                                  xyz=(x, yT + bl / 2, zT - 0.03)))
        out.markers.append(marker("conveyor", next(ids), Marker.CUBE, "map", stamp, (bw + 0.05, bl, zT - 0.06), CHARCOAL, 0.35,
                                  xyz=(x, yT + bl / 2, (zT - 0.06) / 2)))
        out.markers.append(marker("chute", next(ids), Marker.CUBE, "map", stamp, (bw, Lc, 0.02), STEEL,
                                  xyz=(x, (yT + yB) / 2, (zT + zB) / 2 - 0.01), quat=qx))
        for dx in (-(bw / 2 + 0.012), bw / 2 + 0.012):
            out.markers.append(marker("chute", next(ids), Marker.CUBE, "map", stamp, (0.024, Lc, 0.08), RED,
                                      xyz=(x + dx, (yT + yB) / 2, (zT + zB) / 2 + 0.03), quat=qx))
        out.markers.append(text("labels", next(ids), "map", stamp, (x, yT + bl + 0.4, zT), p["id"], 0.3))

    # dock sạc kiểu TurtleBot ở cạnh ngoài mỗi ô sạc
    dk = cfg["charging"]["dock"]
    docks = []
    for k in gm["chargers"]:
        x, y = k["xy"]
        sgn = 1 if k["dock_faces"] == "E" else -1
        docks.append((x - sgn * (c / 2 - dk["depth"] / 2 - 0.02), y, fz + dk["height"] / 2))
    out.markers.append(cube_list("docks", next(ids), stamp, docks, (dk["depth"], dk["width"], dk["height"]), CHARCOAL))

    # nhãn
    for col in gm["columns"]:
        x, y = col["entry_xy"]
        out.markers.append(text("labels", next(ids), "map", stamp, (x, y, fz + 0.4), col["id"], 0.45))
    i0, i1 = gm["depot"]["cols"]
    xd = (grid.xy(i0, 0)[0] + grid.xy(i1, 0)[0]) / 2
    out.markers.append(text("labels", next(ids), "map", stamp, (xd, E + 0.8, fz + 0.6), "KHU SẠC", 0.6, RED))
    xs = [p["xy"][0] for p in gm["pickups"]]
    out.markers.append(text("labels", next(ids), "map", stamp, (sum(xs) / len(xs), yT + bl + 1.2, zT + 0.3),
                            "KHU NHẬN HÀNG", 0.6, RED))
    return out


def robot(name, mid0, stamp):
    """Thân AGV trong khung <name>/base_link: thân, 2 bánh, cản va, mũi tên hướng đi, nhãn.
    Khay vẽ riêng ở /sim/markers theo đúng góc lật."""
    f = f"{name}/base_link"
    out = [
        marker("robots", mid0, Marker.CUBE, f, stamp, (0.5, 0.44, 0.175), CHARCOAL, xyz=(0, 0, 0.1225)),
        marker("robots", mid0 + 1, Marker.CUBE, f, stamp, (0.024, 0.42, 0.07), RED, xyz=(0.258, 0, 0.085)),
        marker("robots", mid0 + 2, Marker.CUBE, f, stamp, (0.024, 0.42, 0.07), RED, xyz=(-0.258, 0, 0.085)),
        marker("robots", mid0 + 3, Marker.ARROW, f, stamp, (0.25, 0.05, 0.05), RED, xyz=(0.0, 0, 0.42)),
        text("robot_labels", mid0, f, stamp, (0, 0, 0.75), name, 0.3),
    ]
    for k, y in enumerate((0.18, -0.18)):
        w = marker("robots", mid0 + 4 + k, Marker.CYLINDER, f, stamp, (0.15, 0.15, 0.035), DARK, xyz=(0, y, 0.075),
                   quat=(0.7071, 0.7071, 0, 0))
        out.append(w)
    return out


def dynamic(m, d, geoms, stamp):
    """Kiện hàng và cửa máng: mỗi geom hộp thành 1 CUBE theo đúng vị trí / hướng trong MuJoCo."""
    out = MarkerArray()
    q = np.zeros(4)
    for k, (gid, rgb) in enumerate(geoms):
        mujoco.mju_mat2Quat(q, d.geom_xmat[gid])
        out.markers.append(marker("dynamic", k, Marker.CUBE, "map", stamp, 2 * m.geom_size[gid], rgb,
                                  xyz=d.geom_xpos[gid], quat=q))
    return out
