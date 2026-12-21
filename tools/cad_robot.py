"""Dựng mô hình CAD robot AGV trong FreeCAD từ config/robot.yaml (đơn vị mm).

Gồm: khung ống hộp, tấm đáy, cụm dẫn động (2 động cơ liền bánh ZLTECH thò ngoài khung, gá kẹp trục, bi đỡ), cơ cấu khay lật (gối bản lề, trục, khay nhôm 4 mm + gân, gờ, 2 xi lanh điện đầu / đuôi),
hộp pin cell 21700 7S4P trên chân đệm (rãnh luồn dây bên dưới), vỏ che, nắp trên, cản va.
Phần điện (mạch, cảm biến, dây) nằm ở tools/cad_dien.py, được gọi ở cuối file này. Hệ toạ độ giống mô phỏng: x tiến, y sang trái, z lên, gốc tâm robot trên sàn.

Chạy trong FreeCAD (console Python hoặc MCP execute_code):
    exec(open("tools/cad_robot.py").read())
Đổi TILT_DEG để xem khay ở góc lật khác (0 .. max_tilt_deg).
"""
import math
import pathlib

import FreeCAD as App
import Part
import yaml

ROOT = pathlib.Path(globals().get("ROOT", "/home/duong-12a/thiet_ke_robot/sorting-robot-sim"))
TILT_DEG = globals().get("TILT_DEG", 0.0)
V = App.Vector

cfg = yaml.safe_load((ROOT / "config/robot.yaml").read_text(encoding="utf-8"))
ch, wh, cs, tr, cy, se, bt = (cfg[k] for k in ("chassis", "wheels", "casters", "tray", "cylinder", "sensors", "battery"))
mm = 1000.0

# ---- kích thước chính (mm) ----
L, W = ch["length"] * mm, ch["width"] * mm
Z_BOT, Z_TOP = ch["bottom"] * mm, ch["top"] * mm
PLATE_T = 5.0                       # tấm đáy nhôm 5052 dày 5 mm: đỡ động cơ, pin, mạch
TUBE, WALL = 20.0, 1.5              # ống hộp thép 20x20x1.5
ZF0 = Z_BOT + PLATE_T               # đáy khung (nằm trên tấm đáy)
SKIN = 1.5                          # tôn vỏ che
R_WHEEL, W_WHEEL, TRACK = wh["radius"] * mm, wh["width"] * mm, wh["track"] * mm
HUB_W = wh["hub_width"] * mm
SHAFT_D, SHAFT_L = wh["shaft"][0] * mm, wh["shaft"][1] * mm
S, T = tr["size"] * mm, tr["thickness"] * mm
TRAY_SHEET = 4.0                    # tấm khay nhôm 4 mm, phần còn lại của T là gân
PZ = tr["pivot_z"] * mm
YH = -S / 2 + tr["hinge_inset"] * mm            # trục bản lề (mép phải)
PLATE_Z = 30.0                                  # tâm "tấm khay" (bao gồm gân) cao hơn trục bản lề
LIP, LIP_T = tr["lip"] * mm, 4.0                # gờ tôn nhôm 4 mm
SHAFT_R = 12.0
BRK_X = S / 2 - 50.0                            # gối đỡ bản lề trước / sau
BRK_T = 12.0
BOSS_R = 21.0                                   # đỉnh gối tròn R21 quanh trục: mặt dưới khay (cách trục 22.5) không quệt khi lật
KNUCKLE_X = 160.0                               # tai bản lề hàn dưới khay

# ---- hình học xi lanh điện: 2 cái ở x = xs, cùng mặt cắt (y, z) với tools/gen_robot.py ----
ACT_X = [x * mm for x in cy["xs"]]
P0 = V(0, cy["base"][1] * mm, cy["base"][2] * mm)
ANCHOR_LOCAL = (cy["anchor_from_hinge"] * mm, PLATE_Z - T / 2 - 15.0)   # (y, z) so với trục bản lề, trong khung khay


def anchor_world(theta):
    y_, z_ = ANCHOR_LOCAL
    return V(0, YH + y_ * math.cos(theta) - z_ * math.sin(theta), PZ + y_ * math.sin(theta) + z_ * math.cos(theta))


LEN0 = (anchor_world(0) - P0).Length            # khoảng cách 2 chốt khi rút hết
STROKE = (anchor_world(math.radians(tr["max_tilt_deg"])) - P0).Length - LEN0
ROD_LEN = STROKE + 20.0
BARREL = LEN0 - 30.0
TUBE_R, ROD_R = 16.0, 8.0                       # ống ngoài Ø32, cần Ø16 (xi lanh 500 N)
ACT_MOTOR_LEN = 90.0                            # động cơ xi lanh nằm song song, lệch ra phía ngoài đầu / đuôi

# ---- bố trí dẫn động: trục động cơ liền bánh kẹp vào tấm gá thép 8 mm bắt giữa 2 cột x = ±R_WHEEL ----
CLAMP_T, NUT_T = 8.0, 8.0
Y_CLAMP = W / 2 - TUBE - CLAMP_T                # mặt trong tấm gá (tấm áp vào mặt trong dầm dọc)
Y_WHEEL_IN = Y_CLAMP - NUT_T - 2 + SHAFT_L      # mặt trong thân động cơ: trục xuyên tấm gá + đai ốc, thò 2 mm
Y_WHEEL = Y_WHEEL_IN + HUB_W / 2
assert abs(2 * Y_WHEEL - TRACK) < 1.0, f"track trong yaml phải = {2 * Y_WHEEL / mm:.4f} m"
BATT_PAD = 12.0                                 # chân đệm hộp pin: rãnh luồn dây / cáp FFC dưới hộp


# ---- tiện ích ----
def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def tube_x(x0, x1, yc, zc, a=TUBE, t=WALL):
    return box(x0, x1, yc - a / 2, yc + a / 2, zc - a / 2, zc + a / 2).cut(
        box(x0 - 1, x1 + 1, yc - a / 2 + t, yc + a / 2 - t, zc - a / 2 + t, zc + a / 2 - t))


def tube_y(y0, y1, xc, zc, a=TUBE, t=WALL):
    return box(xc - a / 2, xc + a / 2, y0, y1, zc - a / 2, zc + a / 2).cut(
        box(xc - a / 2 + t, xc + a / 2 - t, y0 - 1, y1 + 1, zc - a / 2 + t, zc + a / 2 - t))


def tube_z(z0, z1, xc, yc, a=TUBE, t=WALL):
    return box(xc - a / 2, xc + a / 2, yc - a / 2, yc + a / 2, z0, z1).cut(
        box(xc - a / 2 + t, xc + a / 2 - t, yc - a / 2 + t, yc + a / 2 - t, z0 - 1, z1 + 1))


def cyl_x(r, x0, x1, y, z):
    return Part.makeCylinder(r, x1 - x0, V(x0, y, z), V(1, 0, 0))


def cyl_y(r, y0, y1, x, z):
    return Part.makeCylinder(r, y1 - y0, V(x, y0, z), V(0, 1, 0))


def cyl_z(r, z0, z1, x, y):
    return Part.makeCylinder(r, z1 - z0, V(x, y, z0), V(0, 0, 1))


def fuse(shapes):
    return shapes[0].multiFuse(shapes[1:]).removeSplitter() if len(shapes) > 1 else shapes[0]


STEEL = (0.55, 0.57, 0.60)
ALU = (0.80, 0.82, 0.85)
RED = (0.80, 0.10, 0.10)
WHITE = (0.93, 0.93, 0.90)
DARK = (0.18, 0.18, 0.20)
BLUE = (0.15, 0.35, 0.75)
COPPER = (0.85, 0.50, 0.20)

# ---- tài liệu ----
DOC = "AGV"
if DOC in App.listDocuments():
    App.closeDocument(DOC)
doc = App.newDocument(DOC)


def add(name, shape, color, group, label=None, transparency=0):
    o = doc.addObject("Part::Feature", name)
    o.Shape = shape
    o.Label = label or name
    if App.GuiUp:
        o.ViewObject.ShapeColor = color
        o.ViewObject.Transparency = transparency
    group.addObject(o)
    return o


def grp(name, label):
    g = doc.addObject("App::DocumentObjectGroup", name)
    g.Label = label
    return g


g_frame = grp("Khung", "Khung")
g_plate = grp("TamDay", "Tấm đáy")
g_drive = grp("DanDong", "Dẫn động")
g_tray = grp("CoCauKhayLat", "Cơ cấu khay lật")
g_elec = grp("DienTu", "Pin, mạch, cảm biến")
g_shell = grp("Vo", "Vỏ, nắp, cản va")

# ================= KHUNG =================
# hộp chữ nhật ống 20x20: 2 vành (dưới / trên) + cột góc + cột 2 bên trục bánh; giằng ngang trên ở x = ±120.
# Tấm đáy 5 mm chịu tải nên vành dưới không có giằng ngang (chừa chỗ pin, mạch).
zb, zt = ZF0 + TUBE / 2, Z_TOP - TUBE / 2
xe, ye = L / 2 - TUBE / 2, W / 2 - TUBE / 2
frame = []
for zc in (zb, zt):
    frame += [tube_x(-L / 2, L / 2, +ye, zc), tube_x(-L / 2, L / 2, -ye, zc),
              tube_y(-W / 2 + TUBE, W / 2 - TUBE, +xe, zc), tube_y(-W / 2 + TUBE, W / 2 - TUBE, -xe, zc)]
frame += [tube_y(-W / 2 + TUBE, W / 2 - TUBE, xc, zt) for xc in (120.0, -120.0)]     # né xi lanh ở x=0
for xc in (+xe, -xe, R_WHEEL, -R_WHEEL):
    for yc in (+ye, -ye):
        frame.append(tube_z(ZF0 + TUBE, Z_TOP - TUBE, xc, yc))
add("Khung_ong_hop", fuse(frame), STEEL, g_frame, "Khung ống hộp 20x20x1.5")

# ================= TẤM ĐÁY =================
plate = box(-L / 2, L / 2, -W / 2, W / 2, Z_BOT, ZF0)
holes = []
for xc in (cs["x"] * mm, -cs["x"] * mm):                                  # bi đỡ: lỗ giữa + 4 lỗ M5
    holes.append(cyl_z(cs["radius"] * mm + 3, Z_BOT - 1, ZF0 + 1, xc, 0))
    holes += [cyl_z(2.75, Z_BOT - 1, ZF0 + 1, xc + dx, dy) for dx, dy in ((22, 22), (22, -22), (-22, 22), (-22, -22))]
holes.append(cyl_z(25, Z_BOT - 1, ZF0 + 1, 0, 0))                          # camera QR + đèn LED
for sx in (1, -1):                                                        # 4 cảm biến hụt sàn
    for sy in (1, -1):
        holes.append(box(sx * se["cliff_x"] * mm - 13, sx * se["cliff_x"] * mm + 13,
                         sy * se["cliff_y"] * mm - 11, sy * se["cliff_y"] * mm + 11, Z_BOT - 1, ZF0 + 1))
for xc in (-200, -100, 0, 100, 200):                                      # M5 bắt tấm vào vành dưới
    holes += [cyl_z(2.75, Z_BOT - 1, ZF0 + 1, xc, yc) for yc in (+ye, -ye)]
for yc in (-150, -50, 50, 150):
    holes += [cyl_z(2.75, Z_BOT - 1, ZF0 + 1, xc, yc) for xc in (+xe, -xe)]
add("Tam_day", plate.cut(fuse(holes)), ALU, g_plate, "Tấm đáy nhôm 5 mm")

# ================= DẪN ĐỘNG =================
# động cơ liền bánh trục đơn M14x1.5 (2 mặt vát 9.9): trục xuyên ống đệm + tấm gá, siết đai ốc phía trong.
# Tấm gá thép 8 mm bắt vào 2 cột x = ±R_WHEEL, dầm dọc trên / dưới và chân xuống tấm đáy.
def hexagon_y(af, y0, y1, z, x=0.0):
    r = af / math.sqrt(3)
    pts = [V(x + r * math.cos(math.radians(60 * i)), y0, z + r * math.sin(math.radians(60 * i))) for i in range(7)]
    return Part.Face(Part.makePolygon(pts)).extrude(V(0, y1 - y0, 0))


for side, sy in (("trai", 1), ("phai", -1)):
    yi, yo = sy * Y_WHEEL_IN, sy * (Y_WHEEL_IN + HUB_W)
    yw = sy * Y_WHEEL
    tire = cyl_y(R_WHEEL, yw - W_WHEEL / 2, yw + W_WHEEL / 2, 0, R_WHEEL).cut(
        cyl_y(R_WHEEL - 22, yw - W_WHEEL, yw + W_WHEEL, 0, R_WHEEL))
    hub = cyl_y(R_WHEEL - 22, min(yi, yo), max(yi, yo), 0, R_WHEEL).fuse(
        cyl_y(30, min(yi, yi - sy * 3), max(yi, yi - sy * 3), 0, R_WHEEL))           # gờ ổ bi phía trục
    add(f"Banh_{side}", tire, DARK, g_drive, f"Lốp cao su Ø{2 * R_WHEEL:.0f}x{W_WHEEL:.0f} ({side})")
    add(f"Dong_co_banh_{side}", hub, (0.15, 0.30, 0.65), g_drive, f"Động cơ liền bánh ZLLG65ASM250 ({side})")

    y_end = yi - sy * SHAFT_L                                                   # đầu trục (dây ra ở đây)
    shaft = cyl_y(SHAFT_D / 2, min(y_end, yi - sy * 3), max(y_end, yi - sy * 3), 0, R_WHEEL).common(
        box(-9.9 / 2, 9.9 / 2, -W, W, R_WHEEL - 8, R_WHEEL + 8))                  # 2 mặt vát 9.9
    y_cl = sy * Y_CLAMP
    spacer = cyl_y(11, min(yi - sy * 3, y_cl + sy * CLAMP_T), max(yi - sy * 3, y_cl + sy * CLAMP_T), 0, R_WHEEL).cut(
        cyl_y(7.2, -W, W, 0, R_WHEEL))
    nut = hexagon_y(22, min(y_cl, y_cl - sy * NUT_T), max(y_cl, y_cl - sy * NUT_T), R_WHEEL).cut(cyl_y(7, -W, W, 0, R_WHEEL))
    add(f"Truc_banh_{side}", shaft, ALU, g_drive, f"Trục M14x1.5 ({side})")
    add(f"Ong_dem_dai_oc_{side}", spacer.fuse(nut), STEEL, g_drive, f"Ống đệm Ø22 + đai ốc M14 ({side})")

    y0c, y1c = min(y_cl, y_cl + sy * CLAMP_T), max(y_cl, y_cl + sy * CLAMP_T)
    clamp = box(-R_WHEEL + 10, R_WHEEL - 10, y0c, y1c, ZF0, Z_TOP - TUBE)
    clamp = clamp.cut(box(-9.9 / 2 - 0.2, 9.9 / 2 + 0.2, y0c - 1, y1c + 1, R_WHEEL - 7.2, Z_TOP))   # rãnh chữ U nhận mặt vát
    clamp = clamp.cut(fuse([cyl_y(3.3, y0c - 1, y1c + 1, dx, dz) for dx in (-60, 60) for dz in (ZF0 + 30, Z_TOP - TUBE - 20)]))
    foot = box(-R_WHEEL + 10, R_WHEEL - 10, min(y0c, y0c - sy * 25), max(y1c, y1c - sy * 25), ZF0, ZF0 + 6)
    add(f"Ga_truc_{side}", clamp.fuse(foot), STEEL, g_drive, f"Tấm gá kẹp trục thép 8 mm ({side})")

# bi đỡ cầu tự lựa dưới tấm đáy
casters = []
for xc in (cs["x"] * mm, -cs["x"] * mm):
    rb = cs["radius"] * mm
    casters += [cyl_z(32, Z_BOT - 4, Z_BOT, xc, 0), cyl_z(rb + 5, rb - 6, Z_BOT - 4, xc, 0)]
    casters.append(Part.makeSphere(rb, V(xc, 0, rb)))
add("Bi_do", fuse(casters), STEEL, g_drive, f"Bi đỡ cầu Ø{2 * cs['radius'] * mm:.0f} (x2)")

# ================= CƠ CẤU KHAY LẬT =================
brackets = []
for xc in (BRK_X, -BRK_X):
    web = box(xc - BRK_T / 2, xc + BRK_T / 2, YH - BOSS_R, YH + BOSS_R, Z_TOP + 2, PZ).fuse(
        cyl_x(BOSS_R, xc - BRK_T / 2, xc + BRK_T / 2, YH, PZ))
    foot = box(xc - 25, xc + 25, YH - BOSS_R, -W / 2 + TUBE, Z_TOP + 2, Z_TOP + 8)     # trên nắp 2 mm, bắt xuyên vào dầm phải
    gusset = box(xc - 3, xc + 3, -W / 2, -W / 2 + TUBE, Z_TOP + 2, Z_TOP + 30)
    brackets.append(fuse([web, foot, gusset]).cut(cyl_x(SHAFT_R + 0.5, xc - 20, xc + 20, YH, PZ)))
add("Goi_ban_le", fuse(brackets), STEEL, g_tray, "Gối đỡ bản lề (x2)")

# --- phần quay theo khay: dựng ở tư thế nằm ngang rồi xoay quanh trục bản lề ---
theta = math.radians(TILT_DEG)
rot = App.Placement(V(0, 0, 0), App.Rotation(V(1, 0, 0), TILT_DEG), V(0, YH, PZ))

yc_tray = YH + S / 2 - tr["hinge_inset"] * mm      # = 0: khay nằm giữa thân
zp = PZ + PLATE_Z
z_top = zp + T / 2                                 # mặt trên khay
z_sheet = z_top - TRAY_SHEET                       # mặt dưới tấm 4 mm
z_rib = zp - T / 2                                 # mặt dưới gân
y0t, y1t = yc_tray - S / 2, yc_tray + S / 2
tray_sheet = box(-S / 2, S / 2, y0t, y1t, z_sheet, z_top)
# gân nhôm 5x11: viền 4 cạnh + 2 gân dọc + 2 gân ngang (né tai bản lề x=±160 và 2 giá chốt xi lanh)
ribs = [box(-S / 2, S / 2, y0t, y0t + 5, z_rib, z_sheet), box(-S / 2, S / 2, y1t - 5, y1t, z_rib, z_sheet),
        box(-S / 2, -S / 2 + 5, y0t, y1t, z_rib, z_sheet), box(S / 2 - 5, S / 2, y0t, y1t, z_rib, z_sheet)]
ribs += [box(-S / 2, S / 2, yr - 2.5, yr + 2.5, z_rib, z_sheet) for yr in (-150.0, 110.0)]
ribs += [box(xr - 2.5, xr + 2.5, y0t, y1t, z_rib, z_sheet) for xr in (-100.0, 100.0)]
lips = [box(S / 2 - LIP_T, S / 2, y0t, y1t, z_top, z_top + LIP),         # gờ trước
        box(-S / 2, -S / 2 + LIP_T, y0t, y1t, z_top, z_top + LIP),       # gờ sau
        box(-S / 2, S / 2, y1t - LIP_T, y1t, z_top, z_top + LIP)]        # gờ trái
knuckles = [box(xc - 20, xc + 20, YH - 20, YH + 20, PZ, z_sheet).fuse(cyl_x(20, xc - 20, xc + 20, YH, PZ))
            .cut(cyl_x(SHAFT_R, xc - 21, xc + 21, YH, PZ)) for xc in (KNUCKLE_X, -KNUCKLE_X)]
ay, az = YH + ANCHOR_LOCAL[0], PZ + ANCHOR_LOCAL[1]
clevis = fuse([fuse([box(xa - 20, xa + 20, ay - 20, ay + 20, az + 8, z_sheet)] +
                     [box(xa + sx * 9 - 4, xa + sx * 9 + 4, ay - 14, ay + 14, az, az + 8)
                      .fuse(cyl_x(14, xa + sx * 9 - 4, xa + sx * 9 + 4, ay, az)) for sx in (1, -1)]
                     ).cut(cyl_x(5.1, xa - 20, xa + 20, ay, az)) for xa in ACT_X])

tray_parts = {}
for name, shp, col, label in (("Khay", tray_sheet, WHITE, "Tấm khay nhôm 520x520x4"),
                              ("Gan_khay", fuse(ribs), ALU, "Gân khay nhôm 5x11"),
                              ("Go_chan", fuse(lips), RED, "Gờ chắn trước / sau / trái, tôn 4 mm"),
                              ("Tai_ban_le", fuse(knuckles), STEEL, "Tai bản lề hàn dưới khay (x2)"),
                              ("Gia_chot_can", clevis, STEEL, "Giá chốt đầu cần xi lanh (x2)")):
    shp.Placement = rot.multiply(shp.Placement)
    tray_parts[name] = add(name, shp, col, g_tray, label)

add("Truc_ban_le", cyl_x(SHAFT_R, -S / 2 + 30, S / 2 - 30, YH, PZ), ALU, g_tray, "Trục bản lề Ø24")

# --- 2 xi lanh điện: dựng theo trục z cục bộ (gốc ở chốt đáy) rồi xoay về hướng chốt đầu cần ---
A = anchor_world(theta)
axis = (A - P0).normalize()
ext = (A - P0).Length - LEN0
bodies, rods, base_clevis = [], [], []
for xa in ACT_X:
    so = 1 if xa > 0 else -1                        # động cơ lệch ra ngoài (đầu: +x, đuôi: -x)
    place = App.Placement(P0 + V(xa, 0, 0), App.Rotation(V(0, 0, 1), axis))
    body = fuse([Part.makeCylinder(TUBE_R, BARREL - 30, V(0, 0, 30)),                          # ống ngoài nhôm
                 box(min(-12 * so, 56 * so), max(-12 * so, 56 * so), -19, 19, 14, 64),          # hộp bánh răng + hall
                 Part.makeCylinder(18, ACT_MOTOR_LEN, V(38 * so, 0, 45)),                         # động cơ DC 24V song song
                 box(-7.5, 7.5, -10, 10, 0, 20), cyl_x(10, -7.5, 7.5, 0, 0)]).cut(cyl_x(5, -8, 8, 0, 0))   # mắt chốt đuôi
    rod = Part.makeCylinder(ROD_R, ROD_LEN - 10, V(0, 0, LEN0 - ROD_LEN + ext))
    rod = rod.fuse(Part.makeCylinder(8, 10, V(0, 0, LEN0 + ext - 10))).fuse(
        cyl_x(8, -4, 4, 0, LEN0 + ext)).cut(cyl_x(5, -5, 5, 0, LEN0 + ext))
    body.Placement, rod.Placement = place, place
    bodies.append(body)
    rods.append(rod)
    ears = [box(xa + sx * 12 - 4, xa + sx * 12 + 4, P0.y - 10, P0.y + 10, ZF0, P0.z)
            .fuse(cyl_x(10, xa + sx * 12 - 4, xa + sx * 12 + 4, P0.y, P0.z)) for sx in (1, -1)]
    base_clevis.append(fuse([box(xa - 20, xa + 20, P0.y - 25, P0.y + 25, ZF0, ZF0 + 5)] + ears)
                       .cut(cyl_x(5.1, xa - 20, xa + 20, P0.y, P0.z)))
add("Xi_lanh_than", fuse(bodies), ALU, g_tray, f"Xi lanh điện 24V {cy['force']} N có hall (x2), hành trình {STROKE:.0f} mm")
add("Xi_lanh_can", fuse(rods), (0.88, 0.89, 0.90), g_tray, "Cần xi lanh Ø16 (x2)")
add("Gia_chot_day", fuse(base_clevis), STEEL, g_tray, "Giá chốt đáy xi lanh (x2)")

# ================= HỘP PIN =================
# 7 nhóm 4P cell 21700 nằm ngang (trục cell theo y), xếp 3 hàng x 3 ô nhóm; ô 8-9 đặt mạch BMS.
CELL_R, CELL_L, CELL_P = 10.65, 70.0, 22.0       # bán kính, dài, bước cell trong khung giữ
ROW_P, GRP_W = 74.0, 4 * CELL_P                  # bước hàng (theo y), bề rộng 1 nhóm 4P (theo x)
assert bt["series"] <= 9 and bt["parallel"] == 4, "bố trí 3x3 ô nhóm chỉ dùng cho 4P, tối đa 9S"
WALL_B = 2.0
bx, by = 3 * GRP_W / 2 + 6, 3 * ROW_P / 2 + 4    # nửa kích thước lòng hộp
ZB0 = ZF0 + BATT_PAD                            # đáy hộp pin
zc_cell = ZB0 + WALL_B + 2 + CELL_R
cells = []
for i in range(bt["series"]):
    row, col = divmod(i, 3)
    gx, gy = (col - 1) * GRP_W, (row - 1) * ROW_P
    for k in range(bt["parallel"]):
        cells.append(cyl_y(CELL_R, gy - CELL_L / 2, gy + CELL_L / 2, gx + (k - 1.5) * CELL_P, zc_cell))
z_box = zc_cell + CELL_R + 6                     # mặt trong nắp: chừa 6 mm cho kẽm hàn + dây
add("Cell_pin", fuse(cells), (0.20, 0.55, 0.30), g_elec,
    f"Cell 21700 x{len(cells)} ({bt['series']}S{bt['parallel']}P, {3.7 * bt['series']:.1f} V {5 * bt['parallel']} Ah)")
add("BMS", box(-GRP_W / 2 + 4, 3 * GRP_W / 2 - 4, ROW_P / 2 + 6, 3 * ROW_P / 2 - 2, ZB0 + WALL_B, ZB0 + WALL_B + 12),
    (0.10, 0.40, 0.20), g_elec, f"Mạch BMS {bt['series']}S 40 A")
shell = box(-bx - WALL_B, bx + WALL_B, -by - WALL_B, by + WALL_B, ZB0, z_box).cut(box(-bx, bx, -by, by, ZB0 + WALL_B, z_box + 1))
lid = box(-bx - WALL_B, bx + WALL_B, -by - WALL_B, by + WALL_B, z_box, z_box + WALL_B)
add("Hop_pin", shell, (0.30, 0.32, 0.36), g_elec, "Hộp pin nhôm 2 mm", 70)
add("Nap_hop_pin", lid, (0.30, 0.32, 0.36), g_elec, "Nắp hộp pin", 70)
# 8 chân đệm nhôm 20x20x12: chừa rãnh cao 12 mm dưới hộp (y -85..85) cho cáp động cơ phải, cáp FFC camera
pads = [box(xp - 10, xp + 10, yp - 10, yp + 10, ZF0, ZB0) for xp in (-120, -40, 40, 120) for yp in (-95, 95)]
add("Chan_dem_pin", fuse(pads), ALU, g_elec, "Chân đệm hộp pin (x8)")
Z_LID = z_box + WALL_B                           # mặt trên nắp hộp pin

# ================= VỎ, NẮP, CẢN VA =================
cover = box(-L / 2, L / 2, -W / 2, W / 2, Z_TOP, Z_TOP + 2)
slots = [box(xa - 28, xa + 28, -110, -30, Z_TOP - 1, Z_TOP + 3) for xa in ACT_X]   # rãnh cho 2 xi lanh đi qua
add("Nap_tren", cover.cut(fuse(slots)), (0.24, 0.24, 0.27), g_shell, "Nắp trên tôn 2 mm")
panels = [box(L / 2, L / 2 + SKIN, -W / 2, W / 2, ZF0, Z_TOP), box(-L / 2 - SKIN, -L / 2, -W / 2, W / 2, ZF0, Z_TOP)]
for sy in (1, -1):
    y0 = W / 2 if sy > 0 else -W / 2 - SKIN
    panels.append(box(-L / 2, L / 2, y0, y0 + SKIN, ZF0, Z_TOP).cut(cyl_y(13, -W, W, 0, R_WHEEL)))
add("Vo_che", fuse(panels), (0.85, 0.86, 0.88), g_shell, "Vỏ che 4 mặt tôn 1.5 mm", 60)
BUMP_GAP = 5.0                                   # cản va nổi 5 mm trên 2 chốt dẫn + lò xo, đè công tắc hành trình
bumpers = [box(L / 2 + SKIN + BUMP_GAP, L / 2 + SKIN + BUMP_GAP + 24, -200, 200, 50, 120),
           box(-L / 2 - SKIN - BUMP_GAP - 24, -L / 2 - SKIN - BUMP_GAP, -200, 200, 50, 120)]
add("Can_va", fuse(bumpers), RED, g_shell, "Cản va cao su trước / sau")
contacts = [box(L / 2 + SKIN, L / 2 + SKIN + 18, sy * 80 - 12, sy * 80 + 12, Z_BOT + 3, Z_BOT + 13) for sy in (1, -1)]
add("Tiep_diem_sac", fuse(contacts), COPPER, g_shell, "Tiếp điểm sạc")
estop = cyl_x(22, -L / 2 - SKIN - 10, -L / 2 - SKIN, -140, 165).fuse(cyl_x(16, -L / 2 - SKIN - 30, -L / 2 - SKIN - 10, -140, 165))
add("Dung_khan", estop, (0.95, 0.78, 0.10), g_shell, "Nút dừng khẩn")

exec((ROOT / "tools/cad_dien.py").read_text(encoding="utf-8"))

doc.recompute()
out = ROOT / "models/robot/cad"
out.mkdir(parents=True, exist_ok=True)
doc.saveAs(str(out / "agv.FCStd"))

# ---- kiểm tra nhanh: khối lượng khay, lực xi lanh, chống lật ngang khi đổ kiện ----
RHO_AL = 2.7e-6                                     # kg/mm3
m_tray = sum(tray_parts[n].Shape.Volume for n in ("Khay", "Gan_khay", "Go_chan", "Tai_ban_le")) * RHO_AL
m_load = tr["max_payload"]
g = 9.81


def arm(th):                                        # cánh tay đòn lực xi lanh quanh trục bản lề (mm)
    a = anchor_world(th)
    r, u = a - V(0, YH, PZ), (a - P0).normalize()
    return r.y * u.z - r.z * u.y


def need_force(th, y_load):                         # kiện tại y_load (mm từ trục bản lề, theo mặt khay)
    zc = z_top + 50 - PZ                            # trọng tâm kiện cao 50 mm trên mặt khay
    m_arm = lambda yl, zl: yl * math.cos(th) - zl * math.sin(th)
    return g * (m_tray * m_arm(S / 2 - tr["hinge_inset"] * mm, PLATE_Z) + m_load * m_arm(y_load, zc)) / arm(th) / len(ACT_X)


print(f"xi lanh: {LEN0:.0f} mm khi rút, hành trình {STROKE:.0f} mm, góc khay {TILT_DEG}°, cần ra {ext:.0f} mm")
print(f"khay ~{m_tray:.1f} kg; lực cần mỗi xi lanh: 0° kiện giữa khay {need_force(0, 240):.0f} N, "
      f"kiện sát gờ trái {need_force(0, 480):.0f} N; 40° kiện giữa {need_force(math.radians(40), 240):.0f} N")
# đa giác tựa: 2 bánh (0, ±Y_WHEEL), 2 bi (±x_c, 0). Mép phải nguy hiểm nhất: bánh phải -> bi trước.
xc_ = cs["x"] * mm
d_line = lambda x, y: ((y + Y_WHEEL) * xc_ - x * Y_WHEEL) / math.hypot(xc_, Y_WHEEL)   # >0: trong đa giác
m_body = ch["mass"] + 2 * wh["mass"]
for xl in (0.0, 150.0):
    yl = YH - 20                                    # kiện đang trượt qua mép phải khay
    mom = m_body * d_line(0, 0) + m_tray * d_line(0, -120) + m_load * d_line(xl, yl)
    print(f"  chống lật khi đổ kiện {m_load:.0f} kg tại x={xl:.0f}: mô-men giữ {mom / 1000:.1f} kg.m "
          f"(thân {m_body * d_line(0, 0) / 1000:.1f}, kiện {m_load * d_line(xl, yl) / 1000:.1f})")
