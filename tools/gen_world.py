#!/usr/bin/env python3
"""Sinh kho phân loại từ config/warehouse.yaml.

Đầu ra:
  models/world/warehouse.xml   world MuJoCo (sàn nâng có lỗ, bao hứng, 15 băng tải, khu sạc có dock)
  maps/grid_map.json           bản đồ lưới cho bộ điều phối (ô, lỗ, ô nhận hàng, ô sạc)
  maps/grid_map.txt            bản đồ dạng chữ để đọc nhanh

Chạy:  python3 tools/gen_world.py
"""
import argparse
import json
import math
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]

# Loại ô trong bản đồ lưới
BLOCK = "#"   # không có sàn (chỗ không có chức năng)
TRUNK = "T"   # trục chính
LANE = "L"    # làn (trong cột, khu nhận hàng, khu sạc)
HOLE = "H"    # lỗ thả hàng
INDUCT = "I"  # ô robot đứng nhận hàng sát băng tải
CHARGE = "C"  # ô sạc
VOID = "V"    # khe hở không có sàn (lối người lấy bao bên dưới)
DRIVABLE = {TRUNK, LANE, INDUCT, CHARGE}


# ---------------------------------------------------------------- bố cục lưới
def build_layout(cfg):
    g, col, ind = cfg["grid"], cfg["columns"], cfg["induction"]
    b, lw = g["border"], col["lane_width"]
    pitch = lw + 3                                    # lỗ | làn x lw | lỗ | khe hở
    ln = col["lane"]
    lane_len = ln["entry"] + ln["holes"]
    e0 = b + col["bottom"] * pitch                    # cột ô đầu tiên của khu sạc
    nx = e0 + 4 + b
    ny = b + lane_len + cfg["trunk"]["rows"] + lane_len + b
    grid = [[BLOCK] * nx for _ in range(ny)]          # grid[j][i], j = 0 ở phía Nam

    t0 = b + lane_len                                 # hàng đầu của trục chính
    t1 = t0 + cfg["trunk"]["rows"]                    # hàng ngay trên trục chính
    for j in range(t0, t1):
        for i in range(b, nx - b):
            grid[j][i] = TRUNK

    # Cột lỗ thả: làn rộng lw ô, lỗ hai bên
    columns, holes = [], []

    def add_column(slot, side):
        x0 = b + slot * pitch
        lanes = list(range(x0 + 1, x0 + 1 + lw))
        step = -1 if side == "south" else 1
        j_entry = t0 - 1 if side == "south" else t1
        cid = f"C{len(columns) + 1:02d}"
        for t in range(lane_len):
            j = j_entry + step * t
            for i in lanes:
                grid[j][i] = LANE
            if t >= ln["entry"]:
                for hi, hside, li in ((x0, "W", lanes[0]), (x0 + lw + 1, "E", lanes[-1])):
                    grid[j][hi] = HOLE
                    holes.append({"id": f"H{len(holes) + 1:03d}", "column": cid,
                                  "side": hside, "cell": [hi, j], "drop_from": [li, j]})
        columns.append({"id": cid, "side": side, "lanes": lanes, "entry_row": j_entry,
                        "end_row": j_entry + step * (lane_len - 1), "label": [lanes[lw // 2], j_entry]})

    for s in range(col["bottom"]):
        add_column(s, "south")
    for s in col["top_slots"]:
        add_column(s, "north")

    # Khu nhận hàng: chỗ trống phía Bắc tới tận mép sàn. Mỗi dãy ô (theo chiều Bắc-Nam) có 1 băng tải riêng
    # nằm ngoài mép sàn; ô ngoài cùng là ô robot đứng nhận hàng, các ô phía sau để xếp hàng chờ.
    # Được lấn thêm 1 ô khe hở của cột bên Tây nếu số dãy nhiều hơn chỗ trống.
    g0 = b + min(ind["slots"]) * pitch
    gw = len(ind["slots"]) * pitch
    L = ind["count"]
    assert L <= gw + 1, f"{L} dãy nhưng chỗ trống chỉ {gw + 1} ô"
    p0 = g0 - 1 + (gw + 1 - L) // 2
    pickups = []
    for i in range(p0, p0 + L):
        for j in range(t1, ny - 1):
            grid[j][i] = LANE
        grid[ny - 1][i] = INDUCT
        n_ = len(pickups) + 1
        pickups.append({"id": f"N{n_:02d}", "cell": [i, ny - 1], "conveyor": f"B{n_:02d}"})
    conveyor = {"side": "N", "flow": "S", **ind["conveyor"], "chute": ind["chute"], "gate": ind["gate"]}

    # Khu sạc riêng ở đầu Đông, 4 hàng:  sạc | lối vào | lối vào | sạc ; trục chính xuyên qua giữa.
    # Dock nằm ở cạnh ngoài ô sạc, quay mặt vào lối giữa; robot từ lối vào đi ngang vào dock.
    edge = 0 if cfg["charging"].get("to_edge") else b    # ra sát mép sàn hay chừa viền
    rows = sorted(list(range(t1, ny - edge)) + list(range(edge, t0)),
                  key=lambda j: min(abs(j - t0), abs(j - (t1 - 1))))      # đánh số từ gần trục chính ra xa
    chargers = []
    for j in rows:
        grid[j][e0 + 1] = grid[j][e0 + 2] = LANE
        for i, face in ((e0, "E"), (e0 + 3, "W")):
            grid[j][i] = CHARGE
            chargers.append({"id": f"K{len(chargers) + 1:02d}", "cell": [i, j], "dock_faces": face})

    # Khe giữa 2 dãy lỗ của 2 cột cạnh nhau: bỏ sàn, chừa lối cho người bên dưới vào lấy bao
    for j in range(ny):
        for i in range(1, nx - 1):
            if grid[j][i] == BLOCK and grid[j][i - 1] == HOLE and grid[j][i + 1] == HOLE:
                grid[j][i] = VOID

    # Vị trí xuất hiện của đội robot: dock sạc trước (quay mặt vào dock), dư thì đứng ở hàng 2 các dãy
    # nhận hàng (quay về phía Bắc), ngay sau ô nhận hàng để bộ điều khiển trạm tự gọi robot vào ô.
    n_rob = cfg["fleet"]["robots"]
    assert n_rob <= len(chargers) + len(pickups), "không đủ chỗ xuất hiện cho cả đội"
    spawns = []
    for k_ in chargers[:n_rob]:
        spawns.append({"robot": f"R{len(spawns) + 1:02d}", "cell": k_["cell"], "at": k_["id"],
                       "yaw_deg": 180 if k_["dock_faces"] == "E" else 0})
    for p in pickups[:n_rob - len(spawns)]:
        spawns.append({"robot": f"R{len(spawns) + 1:02d}", "cell": [p["cell"][0], p["cell"][1] - 1],
                       "at": p["id"], "yaw_deg": 90})

    return {"nx": nx, "ny": ny, "grid": grid, "trunk_rows": [t0, t1 - 1], "spawns": spawns,
            "columns": columns, "holes": holes, "pickups": pickups, "conveyor": conveyor,
            "depot": {"cols": [e0, e0 + 3]}, "chargers": chargers}


# ---------------------------------------------------------------- hình học
class Geo:
    """Đổi chỉ số ô (i, j) sang toạ độ thế giới; gốc ở tâm sàn."""

    def __init__(self, cfg, lay):
        self.c = cfg["grid"]["cell"]
        self.W = lay["nx"] * self.c
        self.H = lay["ny"] * self.c
        self.z = cfg["floor"]["height"]
        self.th = cfg["floor"]["thickness"]

    def xy(self, i, j):
        return ((i + 0.5) * self.c - self.W / 2, (j + 0.5) * self.c - self.H / 2)


def merge_rects(mask):
    """Gộp các ô True thành ít hình chữ nhật nhất có thể (tham lam). Trả về (i, j, w, h)."""
    ny, nx = len(mask), len(mask[0])
    used = [[False] * nx for _ in range(ny)]
    rects = []
    for j in range(ny):
        for i in range(nx):
            if not mask[j][i] or used[j][i]:
                continue
            w = 1
            while i + w < nx and mask[j][i + w] and not used[j][i + w]:
                w += 1
            h = 1
            while j + h < ny and all(mask[j + h][i + k] and not used[j + h][i + k] for k in range(w)):
                h += 1
            for jj in range(j, j + h):
                for ii in range(i, i + w):
                    used[jj][ii] = True
            rects.append((i, j, w, h))
    return rects


def f(*v):
    return " ".join(f"{x:.4g}" for x in v)


def box(name, pos, half, mat=None, rgba=None, visual=False, extra=""):
    a = f'<geom name="{name}" type="box" pos="{f(*pos)}" size="{f(*half)}"'
    a += f' material="{mat}"' if mat else ""
    a += f' rgba="{f(*rgba)}"' if rgba else ""
    a += ' contype="0" conaffinity="0" group="1"' if visual else ""
    return a + f"{extra}/>"


# ---------------------------------------------------------------- world XML
def build_xml(cfg, lay):
    G = Geo(cfg, lay)
    c, z, th = G.c, G.z, G.th
    W, H = G.W, G.H
    grid, nx, ny = lay["grid"], lay["nx"], lay["ny"]
    hs = cfg["hole"]["size"]
    rim = (c - hs) / 2
    out = []

    # Sàn chỉ có ở ô robot đi (ô lỗ có viền riêng), chỗ không có chức năng để trống. Gộp ô thành tấm lớn
    # để ít geom; tấm lát từng ô phía trên chừa khe để lộ nền thành đường kẻ ô.
    # Màu ô: trục chính và ô nhận hàng trắng, làn / ô sạc đỏ nhạt.
    tile_mat = {TRUNK: "m_trunk", INDUCT: "m_trunk", LANE: "m_lane", CHARGE: "m_lane"}
    floor_mat = {t: "m_grid" for t in tile_mat}
    for mat in ("m_grid",):
        mask = [[floor_mat.get(grid[j][i]) == mat for i in range(nx)] for j in range(ny)]
        for k, (i, j, w, h) in enumerate(merge_rects(mask)):
            x0, y0 = G.xy(i, j)
            out.append(box(f"floor_{mat[2:]}_{k}", (x0 + (w - 1) * c / 2, y0 + (h - 1) * c / 2, z - th / 2),
                           (w * c / 2, h * c / 2, th / 2), mat))

    # Lỗ thả: mỗi dãy lỗ liền nhau dọc một cột = 2 viền dài + các thanh ngang giữa các lỗ
    runs = {}
    for hole in lay["holes"]:
        runs.setdefault((hole["column"], hole["side"]), []).append(hole["cell"])
    bag_h = cfg["hole"]["bag_height"]
    bag_top = z - th - 0.02
    wall = 0.02
    for (cid, side), cells in runs.items():
        i = cells[0][0]
        js = sorted(cl[1] for cl in cells)
        n = len(js)
        x, ya = G.xy(i, js[0])
        _, yb = G.xy(i, js[-1])
        ymid, ylen = (ya + yb) / 2, n * c
        tag = f"{cid}{side}"
        for s, dx in (("w", -(c - rim) / 2), ("e", (c - rim) / 2)):
            out.append(box(f"rim_{tag}_{s}", (x + dx, ymid, z - th / 2), (rim / 2, ylen / 2, th / 2), "m_rim"))
        y_lo = ya - c / 2
        for k in range(n + 1):                         # thanh ngang: đầu mút dày rim, giữa dày 2*rim
            yk = y_lo + k * c
            if k == 0:
                yc, hw = yk + rim / 2, rim / 2
            elif k == n:
                yc, hw = yk - rim / 2, rim / 2
            else:
                yc, hw = yk, rim
            out.append(box(f"rim_{tag}_x{k}", (x, yc, z - th / 2), (hs / 2, hw, th / 2), "m_rim"))
        # Bao hứng dưới sàn: 2 vách dài + vách ngăn giữa các lỗ (có va chạm để kiện nằm lại)
        bz = bag_top - bag_h / 2
        for s, dx in (("w", -hs / 2 - wall / 2), ("e", hs / 2 + wall / 2)):
            out.append(box(f"bag_{tag}_{s}", (x + dx, ymid, bz), (wall / 2, ylen / 2, bag_h / 2), "m_bag"))
        for k in range(n + 1):
            out.append(box(f"bag_{tag}_x{k}", (x, y_lo + k * c, bz), (hs / 2, max(rim, wall / 2), bag_h / 2), "m_bag"))
        out.append(box(f"bag_{tag}_floor", (x, ymid, bag_top - bag_h - 0.01), (hs / 2 + wall, ylen / 2, 0.01), "m_bag"))

    # Ô robot đi: tấm lát từng ô (chỉ để nhìn) + mã QR ở tâm
    for j in range(ny):
        for i in range(nx):
            if grid[j][i] in tile_mat:
                x, y = G.xy(i, j)
                out.append(box(f"tile_{i}_{j}", (x, y, z + 0.0005), (c / 2 - 0.015, c / 2 - 0.015, 0.0005),
                               tile_mat[grid[j][i]], visual=True))
                out.append(box(f"qr_{i}_{j}", (x, y, z + 0.0015), (cfg["grid"]["qr"] / 2, cfg["grid"]["qr"] / 2, 0.0005), "m_qr", visual=True))

    # Ô sạc: dock kiểu TurtleBot ở cạnh ngoài ô, quay mặt vào lối giữa. Thân dock thấp có va chạm,
    # mặt trước có cửa sổ hồng ngoại để robot dò hướng, 2 tiếp điểm lò xo sát sàn, đèn báo trên nóc.
    dk = cfg["charging"]["dock"]
    dw, dd, dh = dk["width"], dk["depth"], dk["height"]
    for k_ in lay["chargers"]:
        x, y = G.xy(*k_["cell"])
        sgn = 1 if k_["dock_faces"] == "E" else -1          # +1: dock ở cạnh Tây ô, mặt quay sang Đông
        xb = x - sgn * (c / 2 - dd / 2 - 0.02)               # tâm thân dock
        xf = xb + sgn * dd / 2                               # mặt trước
        kid = k_["id"]
        out.append(box(f"dock_{kid}", (xb, y, z + dh / 2), (dd / 2, dw / 2, dh / 2), "m_dock"))
        out.append(f'<geom name="dock_{kid}_top" type="ellipsoid" pos="{f(xb, y, z + dh)}" size="{f(dd / 2, dw / 2, 0.04)}" '
                   f'material="m_dock" contype="0" conaffinity="0" group="1"/>')
        out.append(box(f"dock_{kid}_ir", (xf + sgn * 0.002, y, z + dh * 0.62), (0.003, dw * 0.3, 0.025), "m_ir", visual=True))
        for s, dy in (("a", -0.07), ("b", 0.07)):
            out.append(box(f"dock_{kid}_pin{s}", (xf + sgn * 0.02, y + dy, z + 0.035), (0.02, 0.012, 0.01), "m_contact", visual=True))
        out.append(box(f"dock_{kid}_plate", (xf + sgn * 0.14, y, z + 0.003), (0.14, dw / 2, 0.002), "m_pad", visual=True))
        out.append(box(f"dock_{kid}_led", (xb, y + dw * 0.3, z + dh + 0.02), (0.012, 0.012, 0.008), "m_led", visual=True))

    # Mỗi dãy nhận hàng: băng tải nằm ngang ngoài mép sàn phía Bắc (cao) -> máng dốc chìa vào trên ô nhận hàng
    # -> cửa chặn cuối máng. Kiện chạy trên băng, trượt xuống máng, dừng ở cửa; robot vào ô, cửa mở, kiện rơi vào khay.
    cv = lay["conveyor"]
    ch, gt = cv["chute"], cv["gate"]
    bw, bl = cv["width"], cv["length"]
    E = H / 2                                           # mép sàn phía Bắc
    yT, zT = E + ch["top_out"], z + cv["height"]        # đỉnh máng = đầu ra băng
    yB, zB = E - ch["overhang"], z + ch["bottom"]       # đáy máng, trên ô nhận hàng
    dy, dz = yT - yB, zT - zB
    Lc = math.hypot(dy, dz)
    ang = math.degrees(math.atan2(dz, dy))
    sn, cs = dz / Lc, dy / Lc
    nrm = (0, -sn, cs)                                  # pháp tuyến mặt máng
    ym_c, zm_c = (yT + yB) / 2, (zT + zB) / 2
    gp = gt["pivot"]
    arm_open = math.radians(gt["open_deg"])
    gate_bodies, gate_acts = [], []
    for p in lay["pickups"]:
        x, _ = G.xy(*p["cell"])
        bid = p["conveyor"]
        # băng tải ngang
        ymb = yT + bl / 2
        out.append(box(f"belt_{bid}", (x, ymb, zT - 0.03), (bw / 2, bl / 2, 0.03), "m_belt"))
        for s_, dx in (("w", -(bw / 2 + 0.015)), ("e", bw / 2 + 0.015)):
            out.append(box(f"belt_{bid}_rail{s_}", (x + dx, ymb, zT + 0.03), (0.015, bl / 2, 0.06), "m_steel"))
        for s_, ye in (("s", yT), ("n", yT + bl)):
            out.append(f'<geom name="belt_{bid}_roller{s_}" type="cylinder" fromto="{f(x - bw / 2, ye, zT - 0.04, x + bw / 2, ye, zT - 0.04)}" '
                       f'size="0.04" material="m_dark" contype="0" conaffinity="0" group="1"/>')
        for k, yl in enumerate((yT + 0.15, yT + bl / 2, yT + bl - 0.15)):
            for s_, dx in (("w", -bw / 2 + 0.04), ("e", bw / 2 - 0.04)):
                out.append(box(f"belt_{bid}_leg{k}{s_}", (x + dx, yl, (zT - 0.06) / 2), (0.025, 0.025, (zT - 0.06) / 2),
                               "m_steel", visual=True))
        # máng dốc: mặt trơn (priority để dùng ma sát của máng) + 2 thành chắn
        cy, cz = ym_c - nrm[1] * 0.01, zm_c - nrm[2] * 0.01
        out.append(f'<geom name="chute_{bid}" type="box" pos="{f(x, cy, cz)}" size="{f(bw / 2, Lc / 2, 0.01)}" euler="{ang:.4g} 0 0" '
                   f'material="m_chute" priority="1" friction="{ch["friction"]} 0.005 0.0001"/>')
        for s_, dx in (("w", -(bw / 2 + 0.012)), ("e", bw / 2 + 0.012)):
            gy, gz = ym_c + nrm[1] * 0.03, zm_c + nrm[2] * 0.03
            out.append(f'<geom name="chute_{bid}_guard{s_}" type="box" pos="{f(x + dx, gy, gz)}" size="{f(0.012, Lc / 2, 0.04)}" '
                       f'euler="{ang:.4g} 0 0" material="m_hazard"/>')
        # cảm biến quang ở 2 thành máng: báo máng đã có kiện để băng tải dừng (mỗi lần chỉ 1 kiện trên máng)
        for s_, dx in (("w", -(bw / 2 + 0.035)), ("e", bw / 2 + 0.035)):
            out.append(box(f"chute_{bid}_eye{s_}", (x + dx, yB + 0.12, zB + 0.12), (0.012, 0.02, 0.02), "m_eye", visual=True))
            out.append(box(f"chute_{bid}_hanger{s_}", (x + dx, yB - 0.012, zB + gp / 2 + 0.01), (0.012, 0.012, gp / 2 + 0.02), "m_steel", visual=True))
            yh = E + 0.04                               # cột đỡ máng đứng từ nền nhà, sát mép sàn phía ngoài
            zh = zB + (yh - yB) / dy * dz - 0.02
            out.append(box(f"chute_{bid}_post{s_}", (x + dx, yh, zh / 2), (0.02, 0.02, zh / 2), "m_steel", visual=True))
        # cột đèn báo (đỏ / vàng / xanh) cạnh đầu băng
        lx, ly = x + bw / 2 + 0.06, yT + 0.25
        out.append(f'<geom name="lamp_{bid}_pole" type="cylinder" fromto="{f(lx, ly, zT, lx, ly, zT + 0.35)}" size="0.012" '
                   f'material="m_steel" contype="0" conaffinity="0" group="1"/>')
        for k, mat in enumerate(("m_lamp_g", "m_lamp_y", "m_lamp_r")):
            out.append(f'<geom name="lamp_{bid}_{k}" type="cylinder" pos="{f(lx, ly, zT + 0.38 + 0.06 * k)}" size="0.03 0.028" '
                       f'material="{mat}" contype="0" conaffinity="0" group="1"/>')
        out.append(box(f"belt_{bid}_sign", (x, E - 0.03, z + 0.003), (c / 2 - 0.08, 0.025, 0.002), "m_hazard", visual=True))
        # cửa treo: bản lề ngang phía trên đầu dưới máng; buông xuống chặn kiện, lật lên về phía robot để nhả kiện
        out.append(box(f"chute_{bid}_bar", (x, yB - 0.012, zB + gp + 0.02), (bw / 2 + 0.035, 0.015, 0.015), "m_steel", visual=True))
        gate_bodies.append(f"""<body name="gate_{bid}" pos="{f(x, yB - 0.012, zB + gp)}">
      <joint name="gate_{bid}" type="hinge" axis="1 0 0" range="{-gt['open_deg']} 0" damping="0.5" armature="0.02"/>
      <geom type="box" pos="0 0 {-(gp - 0.01) / 2:.4g}" size="{f(bw / 2, 0.008, (gp - 0.01) / 2)}" material="m_gate" mass="0.6"/>
    </body>""")
        gate_acts.append(f'<position name="gate_{bid}" joint="gate_{bid}" kp="60" kv="2" ctrlrange="{-arm_open:.4g} 0"/>')

    # Cột đỡ sàn: dưới ô robot đi, cứ 4 ô một cột theo cả 2 chiều (tránh ô lỗ vì có bao hứng bên dưới)
    k = 0
    for j in range(1, ny, 4):
        for i in range(1, nx, 4):
            if grid[j][i] in DRIVABLE:
                x, y = G.xy(i, j)
                out.append(box(f"pillar_{k}", (x, y, (z - th) / 2), (0.06, 0.06, (z - th) / 2), "m_steel", visual=True))
                k += 1

    body = "\n    ".join(out + gate_bodies)
    acts = "\n    ".join(gate_acts)
    excl = "\n    ".join(f'<exclude body1="world" body2="gate_{p["conveyor"]}"/>' for p in lay["pickups"])
    span = max(W, H)
    return f"""<!-- SINH TỰ ĐỘNG bởi tools/gen_world.py từ config/warehouse.yaml. Đừng sửa tay. -->
<mujoco model="sorting_warehouse">
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast"/>
  <visual>
    <global offwidth="1920" offheight="1080" azimuth="120" elevation="-35"/>
    <quality shadowsize="8192"/>
    <map znear="0.01" zfar="200"/>
    <headlight ambient="0.28 0.28 0.28" diffuse="0.32 0.32 0.32" specular="0.05 0.05 0.05"/>
  </visual>
  <statistic center="0 0 {z:.3g}" extent="{span * 0.6:.3g}"/>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.86 0.86 0.88" rgb2="0.55 0.56 0.59" width="512" height="512"/>
    <texture name="t_ground" type="2d" builtin="flat" rgb1="0.50 0.50 0.50" mark="random" random="0.05" markrgb="0.45 0.45 0.45" width="512" height="512"/>
    <material name="m_ground" texture="t_ground" texrepeat="30 30"/>
    <!-- bảng màu: trắng / đỏ nhạt cho ô robot đi, đỏ đậm làm điểm nhấn, xám than cho thép và băng tải -->
    <material name="m_grid" rgba="0.62 0.58 0.58 1"/>
    <material name="m_trunk" rgba="0.95 0.95 0.95 1" specular="0.1"/>
    <material name="m_lane" rgba="0.93 0.66 0.65 1" specular="0.1"/>
    <material name="m_rim" rgba="0.62 0.07 0.09 1" specular="0.3"/>
    <material name="m_bag" rgba="0.22 0.22 0.24 1"/>
    <material name="m_qr" rgba="0.12 0.12 0.13 1"/>
    <material name="m_pad" rgba="0.82 0.82 0.83 1"/>
    <material name="m_dock" rgba="0.17 0.17 0.19 1" specular="0.3"/>
    <material name="m_ir" rgba="0.45 0.05 0.08 1" specular="0.8"/>
    <material name="m_contact" rgba="0.85 0.75 0.45 1" specular="0.8"/>
    <material name="m_led" rgba="0.2 1 0.3 1" emission="1"/>
    <material name="m_chute" rgba="0.78 0.79 0.81 1" specular="0.6" shininess="0.6"/>
    <material name="m_gate" rgba="0.62 0.07 0.09 1" specular="0.3"/>
    <material name="m_eye" rgba="0.9 0.1 0.1 1" emission="0.6"/>
    <material name="m_lamp_g" rgba="0.15 0.8 0.25 1" emission="0.8"/>
    <material name="m_lamp_y" rgba="0.9 0.75 0.1 1" emission="0.2"/>
    <material name="m_lamp_r" rgba="0.85 0.15 0.1 1" emission="0.2"/>
    <material name="m_belt" rgba="0.13 0.13 0.14 1"/>
    <material name="m_dark" rgba="0.15 0.15 0.17 1"/>
    <material name="m_hazard" rgba="0.70 0.08 0.10 1" specular="0.3"/>
    <material name="m_steel" rgba="0.33 0.34 0.37 1" specular="0.4"/>
  </asset>
  <worldbody>
    <light name="sun" directional="true" pos="0 0 30" dir="0.3 0.4 -1" diffuse="0.5 0.5 0.5" castshadow="true"/>
    <light name="fill" directional="true" pos="0 0 30" dir="-0.4 -0.2 -1" diffuse="0.25 0.25 0.25" castshadow="false"/>
    <geom name="ground" type="plane" size="{W:.3g} {H:.3g} 0.1" material="m_ground"/>
    <camera name="top" pos="0 0 {z + span * 1.05:.3g}" xyaxes="1 0 0 0 1 0" fovy="50"/>
    <camera name="overview" pos="{span * 0.5:.3g} {-span * 0.68:.3g} {z + span * 0.5:.3g}" xyaxes="0.8 0.6 0 -0.3 0.4 0.87" fovy="55"/>
    {body}
  </worldbody>
  <contact>
    <!-- cửa chặn chỉ cần chạm kiện, bỏ va chạm với máng và khung cố định -->
    {excl}
  </contact>
  <actuator>
    {acts}
  </actuator>
</mujoco>
"""


# ---------------------------------------------------------------- bản đồ
def build_map(cfg, lay):
    G = Geo(cfg, lay)
    r3 = lambda v: [round(v[0], 3), round(v[1], 3)]
    for item in lay["holes"] + lay["pickups"] + lay["chargers"] + lay["spawns"]:
        item["xy"] = r3(G.xy(*item["cell"]))
    for cl in lay["columns"]:
        cl["entry_xy"] = r3(G.xy(*cl["label"]))
    return {
        "note": "Sinh tự động bởi tools/gen_world.py. grid[j][i]: j = 0 ở phía Nam, i = 0 ở phía Tây.",
        "cell": G.c, "nx": lay["nx"], "ny": lay["ny"], "floor_z": G.z,
        "origin": "tâm sàn; tâm ô (i, j) = ((i + 0.5) * cell - nx * cell / 2, (j + 0.5) * cell - ny * cell / 2)",
        "legend": {BLOCK: "không có sàn", TRUNK: "trục chính", LANE: "làn", HOLE: "lỗ thả",
                   INDUCT: "ô nhận hàng ở đầu băng tải", CHARGE: "ô sạc có dock", VOID: "khe hở không sàn"},
        "fleet": cfg["fleet"],
        "trunk_rows": lay["trunk_rows"],
        "grid": ["".join(row) for row in lay["grid"]],
        "conveyor": lay["conveyor"], "pickups": lay["pickups"],
        "depot": lay["depot"], "chargers": lay["chargers"], "spawns": lay["spawns"],
        "columns": lay["columns"], "holes": lay["holes"],
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=ROOT / "config/warehouse.yaml", type=Path)
    args = ap.parse_args()
    cfg = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    lay = build_layout(cfg)

    (ROOT / "models/world/warehouse.xml").write_text(build_xml(cfg, lay), encoding="utf-8")
    m = build_map(cfg, lay)
    (ROOT / "maps/grid_map.json").write_text(json.dumps(m, ensure_ascii=False, indent=1), encoding="utf-8")
    (ROOT / "maps/grid_map.txt").write_text("\n".join(reversed(m["grid"])) + "\n", encoding="utf-8")   # Bắc ở trên

    c = cfg["grid"]["cell"]
    print(f"Lưới {lay['nx']} x {lay['ny']} ô = {lay['nx'] * c:.1f} x {lay['ny'] * c:.1f} m")
    print(f"{len(lay['columns'])} cột, {len(lay['holes'])} lỗ thả, {len(lay['pickups'])} băng tải / dãy nhận hàng, "
          f"khu sạc {len(lay['chargers'])} ô sạc có dock")
    n_dock = sum(1 for sp in lay["spawns"] if sp["at"].startswith("K"))
    print(f"Đội {cfg['fleet']['robots']} robot xuất hiện: {n_dock} ở dock sạc, "
          f"{len(lay['spawns']) - n_dock} ở hàng 2 các dãy nhận hàng")


if __name__ == "__main__":
    main()
