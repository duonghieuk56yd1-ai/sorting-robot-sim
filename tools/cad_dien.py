"""Phần điện của robot AGV: mạch, cảm biến, đi dây. Chạy từ cuối tools/cad_robot.py (dùng chung biến và hàm).

Theo docs/dien/so_do_noi_day.md. Vị trí cảm biến giữ đúng bảng cảm biến trong báo cáo (docs/bao_cao/main.tex):
  camera OV9281 + LED vòng (0, 0, 30) tâm gầm, IMU BNO085 x = y = 0 (đặt trên tấm mạch, trên hộp pin),
  VL53L5CX (±267, 0, 140) chúc 5°, VL6180X (±215, ±190, 26) nhìn xuống, VL53L0X gờ trái khay x = ±130, cao 15 mm.

Mô hình 3D: cad/parts/*.step (P4, cảm biến), cad/parts/kicad/*.step (header, cầu đấu Phoenix, JST-XH, XT60,
chip, tụ, rơ-le, đế cầu chì; thư viện KiCad). Module ghép từ các linh kiện đó trên PCB đúng cỡ (cỡ bo ước lượng).

Đi dây: máng nhựa có rãnh 25x25 quanh 2 mép tấm mạch + 1 máng ngang chia nửa nguồn / nửa tín hiệu; ngoài tấm mạch
dây gom thành bó dưới 2 giằng ngang trên khung (x = ±120). Mọi đoạn dây song song trục x / y / z, mỗi dây một làn
cố định trong máng / bó; chỉ cuộn dây thừa và vòng dây mềm ở bản lề khay là không vuông góc.
"""

PARTS = ROOT / "cad/parts"
g_mach = grp("MachDien", "Mạch điện (tấm mica trên hộp pin)")
g_cb = grp("CamBien", "Cảm biến")
g_day = grp("DayDien", "Dây điện, máng, dây rút")
g_nut = grp("NutCongTac", "Nút, công tắc")

RED_W, BLK_W, ORG_W = (0.85, 0.10, 0.10), (0.08, 0.08, 0.08), (0.95, 0.50, 0.05)
YEL_W, BLU_W, GRN_W, WHT_W, GRY_W = (0.95, 0.85, 0.10), (0.15, 0.35, 0.85), (0.10, 0.60, 0.25), (0.92, 0.92, 0.92), (0.35, 0.35, 0.38)
PUR_W, PNK_W = (0.60, 0.20, 0.70), (0.95, 0.40, 0.65)
PCB_G, PCB_R, PCB_B = (0.05, 0.40, 0.18), (0.55, 0.08, 0.08), (0.10, 0.20, 0.55)
TB_GRN, HDR_BLK, JST_WHT, DUP_BLK = (0.10, 0.55, 0.25), (0.12, 0.12, 0.12), (0.95, 0.93, 0.85), (0.05, 0.05, 0.05)
CHIP, BRASS, MICA = (0.10, 0.10, 0.10), (0.85, 0.65, 0.25), (0.90, 0.90, 0.85)
R_25, R_15, R_10, R_075, R_05 = 2.1, 1.7, 1.4, 1.2, 1.1      # bán kính dây vỏ silicone 2.5 / 1.5 / 1.0 / 0.75 / 0.5 mm²
PCB_T = 1.6


def load_step(name):
    """đọc STEP linh kiện qua bộ đệm .brep (cad/parts/_cache, không đưa lên git): lần đầu đọc STEP rồi ghi bộ đệm"""
    cache = PARTS / "_cache" / (name + ".brep")
    s = Part.Shape()
    if cache.exists():
        s.read(str(cache))
    else:
        s.read(str(PARTS / (name + ".step")))
        cache.parent.mkdir(parents=True, exist_ok=True)
        s.exportBrep(str(cache))
    return s


KC = {}


def kload(n):
    if n not in KC:
        s = Part.Shape()
        s.read(str(PARTS / "kicad" / "_cache" / (n + ".brep")))
        KC[n] = s
    return KC[n]


def place_shape(s, c0, target, rot_axis=V(0, 0, 1), rot_deg=0.0, extra=None):
    """dời điểm c0 của hình về gốc, xoay, rồi đặt tới target; extra: Placement áp thêm sau cùng (vd. theo khay)"""
    p = App.Placement(target, App.Rotation(rot_axis, rot_deg)).multiply(App.Placement(-c0, App.Rotation()))
    if extra is not None:
        p = extra.multiply(p)
    s = s.copy()
    s.Placement = p
    return s


def standoffs(pts, z0, h, r=2.5):
    return fuse([cyl_z(r, z0, z0 + h, x, y) for x, y in pts])


# ================= MODULE: PCB + linh kiện KiCad + đầu nối, toạ độ cục bộ (gốc ở góc PCB) =================
class Mod:
    def __init__(self, Lx, Ly, col=PCB_G):
        self.Lx, self.Ly, self.parts, self.pins = Lx, Ly, {}, {}
        self.holes = [(3, 3), (Lx - 3, 3), (3, Ly - 3), (Lx - 3, Ly - 3)]
        self.put(box(0, Lx, 0, Ly, 0, PCB_T).cut(fuse([cyl_z(1.6, -1, 3, x, y) for x, y in self.holes])), col)

    def put(self, shp, col):
        self.parts.setdefault(col, []).append(shp)

    def kc(self, n, x, y, rz=0.0, col=CHIP, z=PCB_T):
        s = kload(n).copy()
        s.Placement = App.Placement(V(x, y, z), App.Rotation(V(0, 0, 1), rz))
        self.put(s, col)

    def pin(self, name, p, d):
        self.pins[name] = (V(*p), V(*d))

    def phoenix(self, x, y, names):
        """cầu đấu vít Phoenix MKDS 1.5, bước 5 mm, chân theo +x, lỗ luồn dây quay về -y"""
        n = len(names)
        self.kc(f"TerminalBlock_Phoenix_MKDS-1,5-{n}_1x0{n}_P5.00mm_Horizontal", x, y, col=TB_GRN)
        for i, nm in enumerate(names):
            self.pin(nm, (x + 5 * i, y - 4.6, PCB_T + 4.0), (0, -1, 0))

    def header(self, n, x, y, name):
        """header đực 2.54 mm theo +x + vỏ giắc Dupont cái cắm sẵn; dây ra ở đỉnh vỏ"""
        self.kc(f"PinHeader_1x0{n}_P2.54mm_Vertical", x, y, 90.0, HDR_BLK)
        x0, x1 = x - 1.27, x + (n - 1) * 2.54 + 1.27
        self.put(box(x0, x1, y - 1.27, y + 1.27, PCB_T + 2.6, PCB_T + 16.6), DUP_BLK)
        self.pin(name, ((x0 + x1) / 2, y, PCB_T + 16.6), (0, 0, 1))

    def jst(self, n, x, y, name):
        """đế JST-XH 2.5 mm đứng + giắc cái cắm sẵn; dây ra ở đỉnh giắc"""
        self.kc(f"JST_XH_B{n}B-XH-A_1x0{n}_P2.50mm_Vertical", x, y, col=JST_WHT)
        self.put(box(x - 2.2, x + (n - 1) * 2.5 + 2.2, y - 2.6, y + 1.6, PCB_T + 3.5, PCB_T + 12.0), JST_WHT)
        self.pin(name, (x + (n - 1) * 1.25, y - 0.5, PCB_T + 12.0), (0, 0, 1))

    def blade(self, x, y, col):
        """đế cầu chì lưỡi mini Keystone 3568 + lưỡi cầu chì ATM màu theo dòng"""
        self.kc("Fuseholder_Blade_Mini_Keystone_3568", x, y, col=(0.15, 0.15, 0.15))
        self.put(box(x - 0.6, x + 10.3, y - 3.4, y + 0.4, PCB_T + 6.5, PCB_T + 16.0), col)


PIN = {}


def place_mod(m, name, label, x0, y0, rz, z0=None, so=5.0, group=None):
    """xoay module quanh gốc rồi dời để góc nhỏ nhất của hình xoay nằm ở (x0, y0); kê trụ nhựa cao `so`"""
    z0 = ZD if z0 is None else z0
    R = App.Rotation(V(0, 0, 1), rz)
    cs_ = [R.multVec(V(cx, cy, 0)) for cx in (0, m.Lx) for cy in (0, m.Ly)]
    pl = App.Placement(V(x0 - min(c.x for c in cs_), y0 - min(c.y for c in cs_), z0 + so), R)
    for i, (col, shapes) in enumerate(m.parts.items()):
        comp = Part.makeCompound(shapes)
        comp.Placement = pl
        add(f"{name}_{i}", comp, col, group or g_mach, label if i == 0 else f"{label} – linh kiện")
    if so > 0:
        add(f"{name}_tru", fuse([cyl_z(1.6, z0, z0 + so, *(lambda p: (p.x, p.y))(pl.multVec(V(hx, hy, 0))))
                                 for hx, hy in m.holes]), WHITE, group or g_mach, f"Trụ nhựa M3x{so:.0f} cho {label}")
    PIN[name] = {k: (pl.multVec(p), R.multVec(d)) for k, (p, d) in m.pins.items()}
    return PIN[name]


# ================= TẤM MẠCH + MÁNG ĐI DÂY =================
ZD0 = Z_LID + 10.0
ZD = ZD0 + 3.0                                     # mặt trên tấm mạch
DX, DY = bx, by
deck_holes = fuse([cyl_z(1.7, ZD0 - 1, ZD + 1, sx * (DX - 4), sy * 60) for sx in (1, -1) for sy in (1, -1)])
add("Tam_mach", box(-DX, DX, -DY, DY, ZD0, ZD).cut(deck_holes), MICA, g_mach, "Tấm mạch mica 3 mm", 30)
add("Tru_tam_mach", fuse([cyl_z(3, Z_LID, ZD0, sx * (DX - 4), sy * 60) for sx in (1, -1) for sy in (1, -1)]),
    (0.80, 0.65, 0.25), g_mach, "Trụ đồng M3x10 (x4)")

DUCT, DW = 25.0, 1.5                              # máng 25x25, thành 1.5 mm
YD = DY - DUCT / 2                                 # tâm máng mép bắc / nam (y = ±102.5)
XM = -33.0                                         # tâm máng ngang chia nửa nguồn / tín hiệu
ZC = ZD + DW + (DUCT - DW) / 2                     # cao độ tâm làn dây trong máng


def duct_x(x0, x1, yc, open_s=(), open_n=()):
    """máng chạy theo x: đáy + 2 thành có rãnh (răng lược 5 mm, rãnh 4 mm); open_*: đoạn x bỏ thành để nối máng"""
    y0, y1 = yc - DUCT / 2, yc + DUCT / 2
    body = box(x0, x1, y0, y1, ZD, ZD + DW)
    for ya, yb, opens in ((y0, y0 + DW, open_s), (y1 - DW, y1, open_n)):
        wall = box(x0, x1, ya, yb, ZD, ZD + DUCT)
        slots = [box(x, x + 4, ya - 1, yb + 1, ZD + 6, ZD + DUCT + 1) for x in [x0 + 3 + 9 * k for k in range(int((x1 - x0 - 6) / 9))]]
        slots += [box(a, b, ya - 1, yb + 1, ZD + DW, ZD + DUCT + 1) for a, b in opens]
        body = body.fuse(wall.cut(fuse(slots)))
    return body


def duct_y(y0, y1, xc):
    x0, x1 = xc - DUCT / 2, xc + DUCT / 2
    body = box(x0, x1, y0, y1, ZD, ZD + DW)
    for xa, xb in ((x0, x0 + DW), (x1 - DW, x1)):
        wall = box(xa, xb, y0, y1, ZD, ZD + DUCT)
        slots = [box(xa - 1, xb + 1, y, y + 4, ZD + 6, ZD + DUCT + 1) for y in [y0 + 3 + 9 * k for k in range(int((y1 - y0 - 6) / 9))]]
        body = body.fuse(wall.cut(fuse(slots)))
    return body


GREY_DUCT = (0.62, 0.64, 0.66)
mouth = [(XM - DUCT / 2 + DW, XM + DUCT / 2 - DW)]
add("May_mang_bac", duct_x(-DX, DX, YD, open_s=mouth), GREY_DUCT, g_day, "Máng đi dây 25x25 mép bắc")
add("May_mang_nam", duct_x(-DX, DX, -YD, open_n=mouth), GREY_DUCT, g_day, "Máng đi dây 25x25 mép nam")
add("May_mang_giua", duct_y(-YD + DUCT / 2, YD - DUCT / 2, XM), GREY_DUCT, g_day, "Máng đi dây 25x25 giữa (nguồn | tín hiệu)")
lids = [box(-DX, DX, s * YD - DUCT / 2, s * YD + DUCT / 2, ZD + DUCT, ZD + DUCT + 1.5) for s in (1, -1)]
lids.append(box(XM - DUCT / 2, XM + DUCT / 2, -YD + DUCT / 2, YD - DUCT / 2, ZD + DUCT, ZD + DUCT + 1.5))
lid_obj = add("Nap_mang", fuse(lids), GREY_DUCT, g_day, "Nắp máng (ẩn để xem dây)", 50)
if App.GuiUp:
    lid_obj.ViewObject.Visibility = False

# ================= NỬA TÍN HIỆU (x > máng giữa) =================
# --- M01 ESP32-P4-NANO (STEP hãng), trụ nhựa M2.5 cao 8 mm; 2 header 2x13 ở mép x (đo từ STEP) ---
P4_X0, P4_Y0, P4_SO = 70.0, -25.0, 8.0
P4_Z = ZD + P4_SO + PCB_T                         # mặt trên PCB của P4 (trong STEP, PCB nằm ở z -1.6..0)
p4 = place_shape(load_step("M01_esp32_p4_nano"), V(0, 0, 0), V(P4_X0, P4_Y0, P4_Z))
add("M01_ESP32_P4_NANO", p4, PCB_G, g_mach, "M01 ESP32-P4-NANO (STEP Waveshare)")
add("Tru_P4", standoffs([(P4_X0 + a, P4_Y0 + b) for a in (2.45, 47.55) for b in (2.45, 47.55)], ZD, P4_SO),
    WHITE, g_mach, "Trụ nhựa M2.5x8 cho P4 (x4)")
P4_COLS = {"W": (P4_X0 + 1.47, P4_X0 + 4.01), "E": (P4_X0 + 45.97, P4_X0 + 48.51)}
P4_ROW = lambda k: P4_Y0 + 13.37 + 2.54 * k
dup, PIN["P4"] = [], {}
for nm, side, k0, k1 in (("W1", "W", 0, 3), ("W2", "W", 4, 7), ("W3", "W", 8, 10), ("W4", "W", 11, 12),
                         ("E1", "E", 0, 1), ("E2", "E", 2, 3), ("E3", "E", 4, 5), ("E4", "E", 6, 7), ("E5", "E", 8, 9),
                         ("E6", "E", 10, 11)):
    xa, xb = P4_COLS[side]
    h = box(xa - 1.27, xb + 1.27, P4_ROW(k0) - 1.27, P4_ROW(k1) + 1.27, P4_Z + 2.6, P4_Z + 16.6)
    dup.append(h)
    PIN["P4"][nm] = (V((xa + xb) / 2, (P4_ROW(k0) + P4_ROW(k1)) / 2, P4_Z + 16.6), V(0, 0, 1))
add("P4_giac_Dupont", Part.makeCompound(dup), DUP_BLK, g_mach, "Vỏ giắc Dupont 2 hàng cắm trên header P4")
# FPC camera (đo từ STEP: 2 đầu FPC dọc y ở x cục bộ 6.4-11.5 và 13.7-18.8; lấy cái thứ hai làm CSI)
P4_CSI = V(P4_X0 + 18.8, P4_Y0 + 38.3, P4_Z + 3.0)

# --- M12 IMU BNO085 (STEP Adafruit) ở đúng tâm x = y = 0, trụ nhựa 5 mm; giắc STEMMA QT mép đông ---
imu = place_shape(load_step("M12_bno085"), V(12.7, 11.45, 0), V(0, 0, ZD + 5))
add("M12_BNO085", imu, PCB_G, g_cb, f"M12 IMU BNO085 tại (0, 0, {ZD + 5:.0f}) (STEP Adafruit)")
add("Tru_IMU", standoffs([(sx * 10.2, sy * 8.9) for sx in (1, -1) for sy in (1, -1)], ZD, 5, 1.6), WHITE, g_mach,
    "Trụ nhựa M2x5 cho IMU (x4)")
add("IMU_giac_QT", box(8.5, 13.5, -3, 3, ZD + 6.6, ZD + 10.6), DUP_BLK, g_mach, "Giắc JST-SH (STEMMA QT) của IMU")
PIN["IMU"] = {"QT": (V(11, 0, ZD + 10.6), V(0, 0, 1))}

# --- Mạch phụ (đục lỗ 76x42): chia áp V_BAT / ACT_IS, chia áp hall 5 V -> 3.3 V, kéo lên I²C, 74AHCT125, còi;
#     gom đầu nối cảm biến / LED / xi lanh về một chỗ cho gọn ---
m = Mod(76, 42, (0.15, 0.45, 0.22))
for x, nm in ((4, "CB_TRUOC"), (22, "CB_SAU"), (40, "HALL_T"), (58, "HALL_S")):
    m.jst(6, x, 5, nm)
m.jst(6, 4, 17, "KHAY")
m.jst(4, 23, 17, "LED_T")
m.jst(4, 36, 17, "LED_P")
m.jst(4, 49, 17, "PWR")
m.jst(2, 62, 17, "VBAT")
m.header(8, 4, 29, "P4_1")
m.header(8, 26, 29, "P4_2")
m.header(8, 48, 29, "TCA")
m.header(4, 67, 29, "LDO")
m.jst(2, 4, 37, "ROLE")
m.kc("SOIC-8_3.9x4.9mm_P1.27mm", 22, 37.5)
m.kc("SOIC-8_3.9x4.9mm_P1.27mm", 32, 37.5)
m.kc("CP_Radial_D8.0mm_P3.50mm", 44, 36, col=(0.10, 0.10, 0.35))
m.put(cyl_z(6, PCB_T, PCB_T + 9.5, 60, 36), CHIP)
place_mod(m, "Mach_phu", "Mạch phụ (đục lỗ 76x42): chia áp, kéo lên I²C, 74AHCT125, còi, gom đầu nối", -18, 46, 180)

# --- M18 TCA9535, M08 CAN SN65HVD230, M32 LDO 3.3 V (cỡ bo ước lượng) ---
m = Mod(32, 22, PCB_B)
m.header(4, 3, 4, "I2C")
m.header(8, 13, 4, "IO")
m.kc("TSSOP-24_4.4x7.8mm_P0.65mm", 16, 14, 90)
place_mod(m, "M18_TCA9535", "M18 mở rộng I/O TCA9535", 62, 66, 180)
m = Mod(26, 18, PCB_B)
m.header(4, 3, 4, "HDR")
m.phoenix(15, 4, ["H", "L"])
m.kc("SOIC-8_3.9x4.9mm_P1.27mm", 18, 13.5, 90)
place_mod(m, "M08_CAN", "M08 CAN SN65HVD230", 98, 70, 180)
m = Mod(22, 17, PCB_B)
m.header(4, 3, 4, "HDR")
m.kc("TO-252-2", 14, 11.5)
place_mod(m, "M32_LDO", "M32 hạ áp 5→3.3 V 1 A", 62, 45, 180)

# --- M19 opto PC817 4 kênh x2, M20 MOSFET AOD4184 (lỗ luồn dây quay về máng nam) ---
for i, x0 in enumerate((-18.0, 32.0)):
    m = Mod(46, 30)
    for k in range(4):
        m.kc("DIP-4_W7.62mm", 4 + 10 * k, 17, col=(0.95, 0.95, 0.95))
    m.phoenix(4, 4, ["IN1", "IN2", "IN3", "IN4"])
    m.phoenix(28, 4, ["P24", "N0"])
    m.header(6, 10, 26, "OUT")
    place_mod(m, f"M19_Opto_{i + 1}", f"M19 opto PC817 4 kênh #{i + 1}", x0, -88, 0)
m = Mod(36, 22, PCB_B)
m.phoenix(4, 4, ["V+", "V-"])
m.phoenix(20, 4, ["L+", "L-"])
m.kc("TO-252-2", 18, 14)
m.header(4, 8, 19.5, "HDR")
place_mod(m, "M20_MOSFET", "M20 MOSFET AOD4184 (vòng LED camera)", 82, -88, 0)

# ================= NỬA NGUỒN (x < máng giữa) =================
BLADE = {"25": (0.95, 0.95, 0.95), "20": YEL_W, "10": RED_W, "3": (0.55, 0.20, 0.70), "2": GRY_W, "1": BLK_W}
# --- bo cầu chì tổng: XT60 đực đứng (dây pin cắm giắc XT60 cái từ trên) + cầu chì 25 A + cầu đấu ra ---
m = Mod(44, 32, PCB_R)
m.kc("AMASS_XT60-M_1x02_P7.2mm_Vertical", 6, 16, col=YEL_W)
xt = kload("AMASS_XT60-F_1x02_P7.2mm_Vertical").copy()
xt.Placement = App.Placement(V(6, 16, PCB_T + 24.7), App.Rotation(V(1, 0, 0), 180))
m.put(xt, YEL_W)
m.pin("+", (6, 16, PCB_T + 29.2), (0, 0, 1))
m.pin("-", (13.2, 16, PCB_T + 29.2), (0, 0, 1))
m.blade(24, 24, BLADE["25"])
m.phoenix(22, 4, ["OUT", "G1", "G2"])
place_mod(m, "Bo_cau_chi_tong", "Bo cầu chì tổng: XT60 + cầu chì 25 A", -136, 56, 180)
# --- 2 thanh cái (đế nhựa + thanh đồng + 4 vít M4) ---
PIN["BUS24"], PIN["BUSG"] = {}, {}
for key, nm, y0, col in (("BUS24", "Thanh_cai_24V", 78.0, (0.75, 0.15, 0.10)), ("BUSG", "Thanh_cai_GND", 62.0, BLK_W)):
    add(nm + "_de", box(-90, -46, y0, y0 + 10, ZD, ZD + 6), col, g_mach, f"Đế thanh cái {'+24 V' if key == 'BUS24' else 'GND'}")
    add(nm + "_dong", box(-88, -48, y0 + 1, y0 + 9, ZD + 6, ZD + 9), BRASS, g_mach, "Thanh đồng")
    studs = []
    for i, xs in enumerate((-82.0, -73.0, -64.0, -55.0)):
        studs += [cyl_z(2, ZD + 9, ZD + 16, xs, y0 + 5), cyl_z(3.5, ZD + 9, ZD + 12, xs, y0 + 5)]
        PIN[key][f"s{i + 1}"] = (V(xs, y0 + 5, ZD + 16), V(0, 0, 1))
    add(nm + "_vit", fuse(studs), (0.75, 0.75, 0.78), g_mach, "Vít M4 + đai ốc + đầu cốt")
# --- M34 contactor 24 V 40 A: 2 cọc M5 mạch chính, 2 vít cuộn A1/A2, 2 vít tiếp điểm phụ 13/14 ---
CX0, CX1, CY0, CY1, CH = -136.0, -91.0, -5.0, 51.0, 50.0
body = box(CX0, CX1, CY0, CY1, ZD + 3, ZD + CH).fuse(box(CX0 - 4, CX1 + 4, CY0 + 10, CY0 + 20, ZD, ZD + 3)).fuse(
    box(CX0 - 4, CX1 + 4, CY1 - 20, CY1 - 10, ZD, ZD + 3))
add("M34_Contactor", body, (0.22, 0.24, 0.27), g_mach, "M34 contactor 24 V 40 A + tiếp điểm phụ NO")
PIN["CONT"], studs = {}, []
for nm, x, y, r, h in (("IN", -121, 8, 2.5, 9), ("OUT", -121, 38, 2.5, 9), ("A1", -100, 4, 1.5, 3), ("A2", -100, 14, 1.5, 3),
                       ("13", -100, 32, 1.5, 3), ("14", -100, 42, 1.5, 3)):
    studs += [cyl_z(r, ZD + CH, ZD + CH + h, x, y), cyl_z(r * 1.9, ZD + CH, ZD + CH + 2.5, x, y)]
    PIN["CONT"][nm] = (V(x, y, ZD + CH + h), V(0, 0, 1))
add("M34_Contactor_coc", fuse(studs), BRASS, g_mach, "Cọc / vít đấu contactor")
# --- hộp cầu chì A (sau contactor) và B (trước contactor): 3 cầu chì lưỡi + cầu đấu IN, F1..F3 quay vào máng giữa ---
for key, y0, ratings, label in (("FBA", 7.0, ("20", "10", "10"), "Bo cầu chì A sau contactor: 20 A ZLAC, 10 A + 10 A xi lanh"),
                                ("FBB", -40.0, ("3", "2", "1"), "Bo cầu chì B trước contactor: 3 A hạ áp, 2 A LED, 1 A dừng khẩn / opto")):
    m = Mod(44, 40, PCB_R)
    m.phoenix(6, 4, ["IN", "F1", "F2", "F3"])
    for k, rt in enumerate(ratings):
        m.blade(17, 17 + 9 * k, BLADE[rt])
    place_mod(m, key, label, -87, y0, 90)
# --- M37 rơ-le sạc (Finder 40.11) + cầu đấu COM / NO / cuộn; quay ra mép tây ---
m = Mod(44, 40, PCB_R)
m.kc("Relay_SPDT_Finder_40.11", 6, 34, col=(0.10, 0.25, 0.65))
m.phoenix(6, 4, ["COM", "NO", "C+", "C-"])
place_mod(m, "CRB", "M37 rơ-le sạc 24 V (Finder 40.11)", -136, -50, -90)
# --- M31 hạ áp 24 -> 5 V 5 A ---
m = Mod(62, 36, PCB_B)
m.phoenix(6, 4, ["IN+", "IN-", "OUT+", "OUT-"])
m.put(box(32, 46, 13, 27, PCB_T, PCB_T + 9), (0.20, 0.20, 0.22))
m.kc("CP_Radial_D8.0mm_P3.50mm", 50, 26, col=(0.10, 0.10, 0.35))
m.kc("CP_Radial_D8.0mm_P3.50mm", 50, 13, col=(0.10, 0.10, 0.35))
m.kc("TO-263-7_TabPin4", 20, 22)
m.put(box(8, 13, 28, 33, PCB_T, PCB_T + 6), (0.15, 0.35, 0.85))
place_mod(m, "BCK", "M31 hạ áp 24→5 V 5 A", -136, -88, 0)

# ================= NGOÀI TẤM MẠCH: ZLAC, BTS7960 =================
ZL = dict(x0=-84.0, x1=84.0, y0=120.0, y1=149.7, z0=ZF0 + 12, z1=ZF0 + 12 + 89)
add("M07_ZLAC8015D", box(ZL["x0"], ZL["x1"], ZL["y0"], ZL["y1"], ZL["z0"], ZL["z1"]), (0.70, 0.72, 0.75), g_mach,
    "M07 driver ZLAC8015D 168x89x29.7 (bản vẽ hãng)")
PIN["ZLAC"] = {}
term = []
for grp_x, names in ((-60.0, ("Ru", "Rv", "Rw")), (0.0, ("DC", "GND")), (60.0, ("Lu", "Lv", "Lw"))):
    n = len(names)
    xa, xb = grp_x - 5 * n - 2, grp_x + 5 * n + 2
    term.append(box(xa, xb, ZL["y1"], ZL["y1"] + 8, 80, 106))
    for i, nm in enumerate(names):
        xi = grp_x + 10 * (i - (n - 1) / 2)
        term.append(cyl_z(1.8, 106, 107.5, xi, ZL["y1"] + 4))
        PIN["ZLAC"][nm] = (V(xi, ZL["y1"] + 8, 88), V(0, 1, 0))
add("ZLAC_cau_dau", fuse(term), TB_GRN, g_mach, "ZLAC: cầu đấu U/V/W phải | DC/GND | U/V/W trái (vị trí ước lượng)")
plug = []
for nm, x in (("J6", -60.0), ("J5", -25.0), ("J4", 0.0), ("J3", 25.0), ("J2", 60.0)):
    plug.append(box(x - 9, x + 9, 126, 144, ZL["z1"], ZL["z1"] + 10))
    PIN["ZLAC"][nm] = (V(x, 135, ZL["z1"] + 10), V(0, 0, 1))
add("ZLAC_giac", fuse(plug), JST_WHT, g_mach, "ZLAC: giắc hall/encoder J6, J5, CAN J4, J3, J2 (vị trí ước lượng)")
angles = []
for sx in (1, -1):
    angles += [box(*sorted((sx * ZL["x1"], sx * (ZL["x1"] + 3))), 118, 152, ZF0, ZF0 + 100),
               box(*sorted((sx * ZL["x1"], sx * (ZL["x1"] + 30))), 118, 152, ZF0, ZF0 + 3)]
add("Ga_ZLAC", fuse(angles), STEEL, g_mach, "Ke góc nhôm 30x30x3 bắt ZLAC (x2)")

# M23 BTS7960 (IBT-2): 2 chip TO-263-7 dưới tản nhiệt, cầu đấu B+ B- M+ M-, header 8 chân
for tag, x0 in (("F", 80.0), ("R", -130.0)):
    m = Mod(50, 50, PCB_R)
    m.phoenix(12, 4, ["B+", "B-", "M+", "M-"])
    m.kc("TO-263-7_TabPin4", 18, 26, 90)
    m.kc("TO-263-7_TabPin4", 34, 26, 90)
    m.put(box(6, 44, 14, 40, PCB_T + 4.6, PCB_T + 7.6), (0.80, 0.82, 0.85))
    for k in range(10):
        m.put(box(7 + 3.9 * k, 8.5 + 3.9 * k, 14, 40, PCB_T + 7.6, PCB_T + 25.6), (0.80, 0.82, 0.85))
    m.kc("CP_Radial_D8.0mm_P3.50mm", 40, 6, col=(0.10, 0.10, 0.35))
    m.header(8, 8.11, 46, "HDR")
    place_mod(m, f"BTS_{tag}", f"M23 BTS7960 xi lanh {'trước' if tag == 'F' else 'sau'}", x0, -180, 180, z0=ZF0, so=6)

# ================= CẢM BIẾN (STEP Pololu / Adafruit, vị trí cố định) =================
TOF_X, TOF_Z = 267.0, se["tof_z"] * mm
PIN["SEN"] = {}
for tag, sx in (("truoc", 1), ("sau", -1)):
    s = place_shape(load_step("M09_vl53l5cx"), V(6.35, 8.9, 2.6), V(sx * TOF_X, 0, TOF_Z), V(0, 1, 0), sx * 95.0)
    add(f"M09_VL53L5CX_{tag}", s, PCB_G, g_cb, f"M09 ToF 8x8 VL53L5CX {tag} ({sx * TOF_X:.0f}, 0, {TOF_Z:.0f}), chúc 5°")
    xa, xb = sorted((sx * (L / 2 + SKIN), sx * (TOF_X - 3.2)))
    add(f"Gia_ToF_{tag}", box(xa, xb, -11, 11, TOF_Z - 14, TOF_Z + 12), (0.95, 0.95, 0.95), g_cb, f"Giá in 3D ToF {tag}")
    PIN["SEN"][f"TOF_{tag}"] = (V(sx * (L / 2 + SKIN), 0, TOF_Z - 6), V(-sx, 0, 0))
CLIFF_Z = 26.0
for sxn, sx in (("truoc", 1), ("sau", -1)):
    for syn, sy in (("trai", 1), ("phai", -1)):
        c = V(sx * se["cliff_x"] * mm, sy * se["cliff_y"] * mm, CLIFF_Z)
        s = place_shape(load_step("M10_vl6180x"), V(6.35, 8.9, 2.2), c, V(1, 0, 0), 180.0)
        add(f"M10_VL6180X_{sxn}_{syn}", s, PCB_G, g_cb, f"M10 hụt sàn VL6180X {sxn} {syn} ({c.x:.0f}, {c.y:.0f}, 26)")
        add(f"Gia_hut_san_{sxn}_{syn}", box(c.x - 8, c.x + 8, c.y - 10.5, c.y + 10.5, CLIFF_Z + 2.2, Z_BOT),
            (0.95, 0.95, 0.95), g_cb, "Giá in 3D cảm biến hụt sàn")
        PIN["SEN"][f"CLIFF_{sxn}_{syn}"] = (V(c.x, c.y - sy * 7, Z_BOT), V(0, 0, 1))
PARCEL_Y = y1t - LIP_T - 1.5 - 2.2
for tag, px in (("truoc", se["parcel_x"] * mm), ("sau", -se["parcel_x"] * mm)):
    s = place_shape(load_step("M11_vl53l0x"), V(6.35, 8.9, 2.2), V(px, PARCEL_Y, z_top + 15), V(1, 0, 0), 90.0, rot)
    add(f"M11_VL53L0X_{tag}", s, PCB_G, g_cb, f"M11 có kiện VL53L0X {tag}, x = {px:.0f}, cao 15 mm trên mặt khay")
    hb = box(px - 8, px + 8, PARCEL_Y + 2.2, y1t - LIP_T, z_top + 3, z_top + 26)
    hb.Placement = rot.multiply(hb.Placement)
    add(f"Gia_co_kien_{tag}", hb, (0.95, 0.95, 0.95), g_cb, "Giá in 3D cảm biến có kiện")
cam = fuse([box(-12.5, 12.5, -12, 12, 31.4, 33.0), box(-7, 7, -7, 7, 24.0, 31.4), cyl_z(7, 18.0, 28.0, 0, 0),
            standoffs([(sx * 10.5, sy * 9.5) for sx in (1, -1) for sy in (1, -1)], 33.0, 2.0, 1.2)])
add("M02_Camera_OV9281", cam, (0.10, 0.10, 0.12), g_cb, "M02 camera OV9281 + M03 ống kính M12 (bo cỡ camera Pi 25x24)")
ring = cyl_z(35, 22.0, 25.0, 0, 0).cut(cyl_z(15, 21, 26, 0, 0)).fuse(
    standoffs([(30 * math.cos(math.radians(a)), 30 * math.sin(math.radians(a))) for a in (90, 210, 330)], 25.0, Z_BOT - 25.0, 1.6))
add("M04_LED_vong", ring, (0.75, 0.15, 0.15), g_cb, "M04 LED vòng 850 nm Ø70 + 3 trụ M3")

# công tắc khay hạ hết: cột trên nắp (0, 180), cần gạt chạm miếng chặn dưới khay
SW_Y = 180.0
col_ = box(-6, 6, SW_Y - 6, SW_Y + 6, Z_TOP + 2, z_rib - 9).fuse(box(-10, 10, SW_Y - 3, SW_Y + 3, z_rib - 9, z_rib - 3))
add("M15_Cong_tac_khay", col_.fuse(box(-1, 1, SW_Y - 2, SW_Y + 8, z_rib - 3, z_rib - 0.5)), (0.15, 0.15, 0.15), g_nut,
    "M15 công tắc khay hạ hết trên cột (0, 180)")
striker = box(-10, 10, SW_Y - 10, SW_Y + 10, z_rib, z_sheet)
striker.Placement = rot.multiply(striker.Placement)
add("Mieng_chan_khay", striker, ALU, g_nut, "Miếng chặn dưới khay đè công tắc khay hạ")
PIN["SW"] = {"KHAY": (V(0, SW_Y + 3, z_rib - 6), V(0, 1, 0))}
for tag, sx in (("truoc", 1), ("sau", -1)):
    xp = sx * (L / 2 + SKIN)
    a, b = sorted((xp - sx * (SKIN + 8), xp - sx * SKIN))
    add(f"M15_Cong_tac_can_va_{tag}", box(a, b, 30, 50, 80, 90).fuse(box(*sorted((xp - sx * SKIN, xp + sx * 4.5)), 39, 41, 83, 87)),
        (0.15, 0.15, 0.15), g_nut, f"M15 công tắc cản va {tag}")
    pins = [cyl_x(3, *sorted((xp - sx * 10, xp + sx * BUMP_GAP)), yy, 85) for yy in (-150, 150)]
    springs = [cyl_x(5, *sorted((xp, xp + sx * BUMP_GAP)), yy, 85).cut(cyl_x(4, *sorted((xp - 1, xp + sx * 6)), yy, 85))
               for yy in (-150, 150)]
    add(f"Chot_can_va_{tag}", fuse(pins + springs), STEEL, g_nut, f"2 chốt dẫn + lò xo cản va {tag}")
    PIN["SW"][f"CAN_VA_{tag}"] = (V(xp - sx * (SKIN + 8), 40, 85), V(-sx, 0, 0))
XR = -L / 2 - SKIN
add("M16_Dung_khan_than", cyl_x(20, XR + 0.01, XR + 40, -140, 165), (0.25, 0.25, 0.25), g_nut, "M16 thân dừng khẩn 2 NC")
add("M17_START", cyl_x(14, XR - 10, XR, 60, 165).fuse(cyl_x(11, XR, XR + 36, 60, 165)), GRN_W, g_nut, "M17 nút START có đèn")
add("M36_Cong_tac_tong", fuse([box(XR - 3, XR, 115, 165, 135, 185), cyl_x(10, XR - 23, XR - 3, 140, 160),
                               box(XR, XR + 50, 118, 162, 138, 182)]), (0.85, 0.10, 0.10), g_nut, "M36 công tắc tổng 32 A DC")
PIN["SW"].update({"NC1a": (V(XR + 40, -148, 158), V(1, 0, 0)), "NC1b": (V(XR + 40, -132, 158), V(1, 0, 0)),
                  "NC2a": (V(XR + 40, -148, 172), V(1, 0, 0)), "NC2b": (V(XR + 40, -132, 172), V(1, 0, 0)),
                  "STa": (V(XR + 36, 55, 165), V(1, 0, 0)), "STb": (V(XR + 36, 65, 165), V(1, 0, 0)),
                  "SWa": (V(XR + 50, 128, 160), V(1, 0, 0)), "SWb": (V(XR + 50, 152, 160), V(1, 0, 0))})
for tag, sy in (("trai", 1), ("phai", -1)):
    y0 = sy * (W / 2 + SKIN)
    add(f"M27_WS2812_{tag}", box(-190, 190, *sorted((y0, y0 + sy * 2)), 178, 190), (0.95, 0.95, 0.95), g_cb,
        f"M27 dải LED WS2812 {tag}")
    PIN["SW"][f"LED_{tag}"] = (V(185, sy * (W / 2 + SKIN + 1), 184), V(0, -sy, 0))
XB = -(bx + WALL_B)                                 # vách sau hộp pin
add("Cong_sac_pin", box(XB - 8, XB, 24, 36, 62, 76), YEL_W, g_day, "XT30 cổng sạc trên vách sau hộp pin")
PIN["BAT"] = {"+": (V(XB, 72, 72), V(-1, 0, 0)), "-": (V(XB, 78, 72), V(-1, 0, 0)), "SAC": (V(XB - 8, 30, 69), V(-1, 0, 0))}
PIN["SAC"] = {sgn: (V(L / 2 + SKIN + 3, s * 80, 48), V(0, 0, 1)) for sgn, s in (("+", 1), ("-", -1))}


# ================= ĐI DÂY =================
def smooth(pts, rb):
    P = []
    for p in pts:                                   # gộp điểm trùng (chỗ nối 2 máng), nếu không góc vuông bị mất
        if not P or (V(p) - P[-1]).Length > 1e-6:
            P.append(V(p))
    out = [P[0]]
    for i in range(1, len(P) - 1):
        a, b, c = P[i - 1], P[i], P[i + 1]
        u1, u2 = b - a, c - b
        l1, l2 = u1.Length, u2.Length
        if l1 < 1e-6 or l2 < 1e-6:
            continue
        u1.normalize()
        u2.normalize()
        if u1.dot(u2) > 0.995:
            out.append(b)
            continue
        d = min(rb, l1 / 2, l2 / 2)
        p0, p2 = b - u1 * d, b + u2 * d
        out += [p0 * (1 - t) ** 2 + b * (2 * t * (1 - t)) + p2 * (t * t) for t in (k / 6 for k in range(7))]
    out.append(P[-1])
    return [q for i, q in enumerate(out) if i == 0 or (q - out[i - 1]).Length > 0.05]


def coil(c, axis, R, turns, pitch, start=0.0, n=20):
    """cuộn dây thừa: vòng xoắn bán kính R quanh trục axis đi qua tâm c"""
    a = V(axis).normalize()
    u = a.cross(V(0, 0, 1)) if abs(a.z) < 0.9 else a.cross(V(1, 0, 0))
    u.normalize()
    w = a.cross(u)
    return [c + u * (R * math.cos(start + 2 * math.pi * i / n)) + w * (R * math.sin(start + 2 * math.pi * i / n))
            + a * (pitch * i / n) for i in range(int(turns * n) + 1)]


def go(a, b, order="xyz"):
    """đường vuông góc từ a tới b: lần lượt đổi toạ độ theo thứ tự order; thành phần None của b = giữ nguyên"""
    out, p = [], V(a)
    for ax in order:
        t = getattr(b, ax) if isinstance(b, App.Vector) else b["xyz".index(ax)]
        if t is None:
            continue
        q = V(p)
        setattr(q, ax, t)
        if (q - p).Length > 1e-6:
            out.append(q)
            p = q
    return out


class Trunk:
    """đường trục của máng / bó dây (gãy khúc vuông góc); mỗi dây đi trong trục ở một làn lệch L cố định"""

    def __init__(self, name, pts, duct):
        self.name, self.pts, self.duct, self.users = name, [V(*p) for p in pts], duct, []

    def proj(self, p):
        best = None
        for i, (a, b) in enumerate(zip(self.pts, self.pts[1:])):
            d = b - a
            t = max(0.0, min(1.0, (p - a).dot(d) / d.dot(d)))
            q = a + d * t
            if best is None or (q - p).Length < best[0]:
                best = ((q - p).Length, i, q)
        return best[1], best[2]

    def traverse(self, a, b, Lv):
        ia, qa = self.proj(V(*a))
        ib, qb = self.proj(V(*b))
        if ia < ib:
            mid = self.pts[ia + 1: ib + 1]
        elif ia > ib:
            mid = self.pts[ib + 1: ia + 1][::-1]
        else:
            mid = []
        return [q + Lv for q in [qa] + mid + [qb]]



XT = 120.0                                         # 2 giằng ngang trên ở x = ±120
LM, LS = 6, 3.3                                    # 36 làn: lưới 6x6x6 (mọi hình chiếu 2D đều khác nhau)
TZ = Z_TOP - TUBE - LS * (LM - 1) / 2 - R_25 - 1.6  # mép trên bó sát mặt dưới giằng (z = 190), chừa dây rút


TR_ = {}
TR_["N"] = Trunk("N", [(-DX + 2, YD, ZC), (-XT, YD, ZC), (XM, YD, ZC), (XT, YD, ZC), (DX - 2, YD, ZC)], True)
TR_["S"] = Trunk("S", [(-DX + 2, -YD, ZC), (-XT, -YD, ZC), (XM, -YD, ZC), (XT, -YD, ZC), (DX - 2, -YD, ZC)], True)
TR_["M"] = Trunk("M", [(XM, YD, ZC), (XM, -YD, ZC)], True)
for sx, nm in ((1, "F"), (-1, "R")):
    TR_[nm] = Trunk(nm, [(sx * XT, 185, TZ), (sx * XT, YD, TZ), (sx * XT, -YD, TZ), (sx * XT, -185, TZ)], False)
    TR_[nm + "N"] = Trunk(nm + "N", [(sx * XT, YD, ZC), (sx * XT, YD, TZ)], False)
    TR_[nm + "S"] = Trunk(nm + "S", [(sx * XT, -YD, ZC), (sx * XT, -YD, TZ)], False)

def lane_vec(k):
    i, j = k % LM, (k // LM) % LM
    l = (i + j) % LM
    c = (LM - 1) / 2
    return V((i - c) * LS, (j - c) * LS, (l - c) * LS)


WIRES, NONORTHO = {}, []


def wire(name, label, r, color, legs, ties=()):
    """legs: ('s', pin, lead) | ('e', pin, lead, order) | ('g', điểm, order) | ('T', trục, a, b, order_vào) | ('raw', [điểm])"""
    trunks = [lg[1] for lg in legs if lg[0] == "T"]
    k = 0
    while trunks and any(k in t_.users for t_ in trunks):
        k += 1
    assert k < LM * LM, f"hết làn cho {name}"
    Lv = lane_vec(k) if trunks else V(0, 0, 0)
    for t_ in trunks:
        t_.users.append(k)
    pts, raw_ranges = [], []
    for lg in legs:
        kind = lg[0]
        if kind == "s":
            (p, d), lead = lg[1], lg[2]
            pts += [p, p + d * lead]
        elif kind == "e":
            (p, d), lead, order = lg[1], lg[2], lg[3]
            pts += go(pts[-1], p + d * lead, order) + [p]
        elif kind == "g":
            pts += go(pts[-1], lg[1], lg[2])
        elif kind == "T":
            tp = lg[1].traverse(lg[2], lg[3], Lv)
            pts += go(pts[-1], tp[0], lg[4]) + tp[1:]
        elif kind == "raw":
            raw_ranges.append((len(pts) - 1, len(pts) + len(lg[1])))
            pts += [V(*q) for q in lg[1]]
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        if any(i0 <= i < i1 for i0, i1 in raw_ranges):
            continue
        d = b - a
        if sum(abs(c) > 0.05 for c in (d.x, d.y, d.z)) > 1:
            NONORTHO.append((name, i, (round(a.x), round(a.y), round(a.z)), (round(b.x), round(b.y), round(b.z))))
    sp = smooth(pts, max(2.5 * r, 4.0))
    solids = []
    for a, b in zip(sp, sp[1:]):
        d = b - a
        ln = d.Length
        if ln < 1e-3:
            continue
        d.normalize()
        solids.append(Part.makeCylinder(r, ln, a, d))
    solids += [Part.makeSphere(r, p) for p in sp[1:-1]]
    length = sum((b - a).Length for a, b in zip(sp, sp[1:]))
    add(name, Part.makeCompound(solids), color, g_day, f"{label} – dài {length:.0f} mm")
    if ties:
        rings = []
        for s in ties:
            acc = 0.0
            for a, b in zip(sp, sp[1:]):
                seg = (b - a).Length
                if acc + seg >= (s if s >= 0 else length + s) and seg > 1e-6:
                    d = (b - a) * (1 / seg)
                    p = a + d * ((s if s >= 0 else length + s) - acc)
                    rings.append(Part.makeCylinder(r + 1.3, 3.6, p - d * 1.8, d).cut(Part.makeCylinder(r + 0.2, 3.6, p - d * 1.8, d)))
                    break
                acc += seg
        add(name + "_day_rut", Part.makeCompound(rings), (0.95, 0.95, 0.95), g_day, f"Dây rút cho {label}")
    WIRES[name] = dict(pts=sp, r=r, length=length, lane=k, trunks=[t_.name for t_ in trunks])
    return length


def TK(nm, a, b, order="xyz"):
    return ("T", TR_[nm], a, b, order)


P = PIN
FLY = [ZD + 28 + 3.5 * i for i in range(12)]       # cao độ dây cắm trên tấm mạch, mỗi cáp một tầng
UP = ZD + 32                                       # cao độ bay khi rời máng tới đầu nối trên tấm mạch
OVER_Z = ZL["z1"] + 22                             # cao độ vượt trên ZLAC
N, S_ = YD, -YD

# ---------- nguồn chính 2.5 mm² ----------
for pol in ("+", "-"):
    wire(f"Day_pin_{'duong' if pol == '+' else 'am'}", f"Dây pin {pol} 2.5 mm² (12 AWG) → giắc XT60 cái",
         R_25, RED_W if pol == "+" else BLK_W, [("s", P["BAT"][pol], 8), ("e", P["Bo_cau_chi_tong"][pol], 10, "zxy")])
wire("Day_cau_chi_cong_tac", "Bo cầu chì tổng OUT → công tắc tổng 2.5 mm²", R_25, RED_W,
     [("s", P["Bo_cau_chi_tong"]["OUT"], 4), TK("N", (-110, N), (-XT, N), "yxz"), TK("RN", (-XT, N, ZC), (-XT, N, TZ)),
      TK("R", (-XT, N), (-XT, 128)), ("e", P["SW"]["SWa"], 6, "xyz")])
wire("Day_cong_tac_thanh_cai", "Công tắc tổng → thanh cái +24 V 2.5 mm²", R_25, RED_W,
     [("s", P["SW"]["SWb"], 6), TK("R", (-XT, 152), (-XT, N), "zxy"), TK("RN", (-XT, N, TZ), (-XT, N, ZC)),
      TK("N", (-XT, N), (-82, N)), ("e", P["BUS24"]["s1"], 6, "zyx")])
wire("Day_XT60_GND", "Bo cầu chì tổng GND → thanh cái GND 2.5 mm²", R_25, BLK_W,
     [("s", P["Bo_cau_chi_tong"]["G1"], 4), TK("N", (-115, N), (-73, N), "yxz"), ("e", P["BUSG"]["s2"], 6, "zyx")])
wire("Day_24V_contactor", "Thanh cái +24 V → contactor IN 2.5 mm²", R_25, RED_W,
     [("s", P["BUS24"]["s2"], 6), ("e", P["CONT"]["IN"], 8, "zxy")])
wire("Day_contactor_cau_chi_A", "Contactor OUT → bo cầu chì A IN 2.5 mm² (+24 V đã qua dừng khẩn)", R_25, ORG_W,
     [("s", P["CONT"]["OUT"], 8), TK("M", (XM, 30), (XM, P["FBA"]["IN"][0].y), "xyz"), ("e", P["FBA"]["IN"], 6, "zyx")])
wire("Day_ZLAC_duong", "Cầu chì 20 A → ZLAC DC+ 2.5 mm²", R_25, ORG_W,
     [("s", P["FBA"]["F1"], 6), TK("M", (XM, P["FBA"]["F1"][0].y), (XM, N), "xyz"), TK("N", (XM, N), (-10, N)),
      ("g", (None, None, OVER_Z), "z"), ("e", P["ZLAC"]["DC"], 10, "yxz")])
wire("Day_ZLAC_am", "ZLAC GND → thanh cái GND 2.5 mm² (dây âm động cơ đi riêng về âm pin)", R_25, BLK_W,
     [("s", P["ZLAC"]["GND"], 10), ("g", (None, None, OVER_Z), "z"), TK("N", (10, N), (-64, N), "yxz"),
      ("e", P["BUSG"]["s3"], 6, "zyx")])
for i, (tag, fk) in enumerate((("F", "F2"), ("R", "F3"))):
    b = P[f"BTS_{tag}"]
    wire(f"Day_BTS_{tag}_duong", f"Cầu chì 10 A → BTS7960 {tag} B+ 1.0 mm²", R_10, ORG_W,
         [("s", P["FBA"][fk], 6), TK("M", (XM, P["FBA"][fk][0].y), (XM, S_), "xyz"), TK("S", (XM, S_), (b["B+"][0].x, S_)),
          ("e", b["B+"], 8, "yzx")])
    wire(f"Day_BTS_{tag}_am", f"BTS7960 {tag} B− → thanh cái GND 1.0 mm²", R_10, BLK_W,
         [("s", b["B-"], 8), TK("S", (b["B-"][0].x, S_), (XM, S_), "zyx"), TK("M", (XM, S_), (XM, N)), TK("N", (XM, N), (-55, N)),
          ("e", P["BUSG"]["s4"], 6, "zyx")])

# ---------- nguồn nhỏ: bo cầu chì B ----------
wire("Day_24V_cau_chi_B", "Thanh cái +24 V → bo cầu chì B IN 1.0 mm²", R_10, RED_W,
     [("s", P["BUS24"]["s3"], 6), TK("N", (-64, N), (XM, N), "yxz"), TK("M", (XM, N), (XM, P["FBB"]["IN"][0].y)),
      ("e", P["FBB"]["IN"], 6, "zyx")])
wire("Day_ha_ap_vao", "Cầu chì 3 A → hạ áp IN+ 1.0 mm²", R_10, RED_W,
     [("s", P["FBB"]["F1"], 6), TK("M", (XM, P["FBB"]["F1"][0].y), (XM, S_), "xyz"), TK("S", (XM, S_), (P["BCK"]["IN+"][0].x, S_)),
      ("e", P["BCK"]["IN+"], 6, "zyx")])
wire("Day_ha_ap_GND", "Hạ áp IN− → thanh cái GND 1.0 mm²", R_10, BLK_W,
     [("s", P["BCK"]["IN-"], 6), TK("S", (P["BCK"]["IN-"][0].x, S_), (-XT, S_), "zyx"), TK("RS", (-XT, S_, ZC), (-XT, S_, TZ)),
      TK("R", (-XT, S_), (-XT, N)), TK("RN", (-XT, N, TZ), (-XT, N, ZC)), TK("N", (-XT, N), (-82, N)),
      ("e", P["BUSG"]["s1"], 6, "zyx")])
wire("Day_LED_24V", "Cầu chì 2 A → MOSFET V+ 0.5 mm²", R_05, RED_W,
     [("s", P["FBB"]["F2"], 6), TK("M", (XM, P["FBB"]["F2"][0].y), (XM, S_), "xyz"), TK("S", (XM, S_), (P["M20_MOSFET"]["V+"][0].x, S_)),
      ("e", P["M20_MOSFET"]["V+"], 6, "zyx")])
wire("Day_LED_GND", "MOSFET V− → thanh cái GND 0.5 mm²", R_05, BLK_W,
     [("s", P["M20_MOSFET"]["V-"], 6), TK("S", (P["M20_MOSFET"]["V-"][0].x, S_), (XM, S_), "zyx"), TK("M", (XM, S_), (XM, N)),
      TK("N", (XM, N), (-64, N)), ("e", P["BUSG"]["s3"], 6, "zyx")])
for i, nm in enumerate(("M19_Opto_1", "M19_Opto_2")):
    wire(f"Day_opto_24V_{i + 1}", f"Cầu chì 1 A → opto #{i + 1} +24 V 0.5 mm²", R_05, RED_W,
         [("s", P["FBB"]["F3"], 6), TK("M", (XM, P["FBB"]["F3"][0].y), (XM, S_), "xyz"), TK("S", (XM, S_), (P[nm]["P24"][0].x, S_)),
          ("e", P[nm]["P24"], 6, "zyx")])
    wire(f"Day_opto_0V_{i + 1}", f"Opto #{i + 1} 0 V → thanh cái GND 0.5 mm²", R_05, BLK_W,
         [("s", P[nm]["N0"], 6), TK("S", (P[nm]["N0"][0].x, S_), (XM, S_), "zyx"), TK("M", (XM, S_), (XM, N)),
          TK("N", (XM, N), (-55, N)), ("e", P["BUSG"]["s4"], 6, "zyx")])

# ---------- mạch dừng khẩn (0.5 mm²): 1 A -> NC1 -> START // tiếp điểm phụ -> cuộn contactor ----------
wire("Day_dung_khan_vao", "Cầu chì 1 A → dừng khẩn NC1 0.5 mm²", R_05, RED_W,
     [("s", P["FBB"]["F3"], 6), TK("M", (XM, P["FBB"]["F3"][0].y), (XM, N), "xyz"), TK("N", (XM, N), (-XT, N)),
      TK("RN", (-XT, N, ZC), (-XT, N, TZ)), TK("R", (-XT, N), (-XT, -148)), ("e", P["SW"]["NC1a"], 6, "xyz")])
wire("Day_dung_khan_START", "Dừng khẩn NC1 → START 0.5 mm²", R_05, RED_W,
     [("s", P["SW"]["NC1b"], 6), TK("R", (-XT, -132), (-XT, 55), "zxy"), ("e", P["SW"]["STa"], 6, "xyz")])
wire("Day_START_cuon", "START → cuộn contactor A1 0.5 mm²", R_05, RED_W,
     [("s", P["SW"]["STb"], 6), TK("R", (-XT, 65), (-XT, N), "zxy"), TK("RN", (-XT, N, TZ), (-XT, N, ZC)),
      TK("N", (-XT, N), (-100, N)), ("g", (None, None, ZD + CH + 14), "z"), ("e", P["CONT"]["A1"], 6, "yxz")])
for a_, b_ in (("13", "STa"), ("14", "STb")):
    wire(f"Day_tu_giu_{a_}", f"Tiếp điểm phụ contactor {a_} → START (tự giữ) 0.5 mm²", R_05, ORG_W,
         [("s", P["CONT"][a_], 6), ("g", (None, None, ZD + CH + 14), "z"), TK("N", (-100, N), (-XT, N), "yxz"),
          TK("RN", (-XT, N, ZC), (-XT, N, TZ)), TK("R", (-XT, N), (-XT, P["SW"][b_][0].y)), ("e", P["SW"][b_], 6, "xyz")])
wire("Day_cuon_GND", "Cuộn contactor A2 → thanh cái GND 0.5 mm²", R_05, BLK_W,
     [("s", P["CONT"]["A2"], 6), ("g", (None, None, ZD + CH + 14), "z"), TK("N", (-100, N), (-82, N), "yxz"),
      ("e", P["BUSG"]["s1"], 6, "zyx")])

# ---------- sạc: tiếp điểm trước -> rơ-le sạc -> cổng sạc pin (1.5 mm²) ----------
wire("Day_sac_duong", "Tiếp điểm sạc + → rơ-le sạc COM 1.5 mm²", R_15, RED_W,
     [("s", P["SAC"]["+"], 18), ("g", (L / 2 - 10, None, None), "x"), TK("F", (XT, 80), (XT, N), "zxy"),
      TK("FN", (XT, N, TZ), (XT, N, ZC)), TK("N", (XT, N), (-DX + 2, N)), ("g", (-DX - 5, None, None), "x"),
      ("e", P["CRB"]["COM"], 6, "yzx")])
wire("Day_sac_am", "Tiếp điểm sạc − → thanh cái GND 1.5 mm²", R_15, BLK_W,
     [("s", P["SAC"]["-"], 18), ("g", (L / 2 - 10, None, None), "x"), ("g", (None, -110, None), "y"),
      TK("F", (XT, -110), (XT, S_), "zxy"),
      TK("FS", (XT, S_, TZ), (XT, S_, ZC)), TK("S", (XT, S_), (XM, S_)), TK("M", (XM, S_), (XM, N)), TK("N", (XM, N), (-73, N)),
      ("e", P["BUSG"]["s2"], 6, "zyx")])
wire("Day_role_sac_pin", "Rơ-le sạc NO → cổng sạc hộp pin 1.5 mm²", R_15, RED_W,
     [("s", P["CRB"]["NO"], 6), ("g", (-DX - 18, None, None), "x"), ("e", P["BAT"]["SAC"], 6, "yzx")], ties=(30,))

# ---------- hạ áp 5 V -> mạch phụ, các cáp giắc trên tấm mạch ----------
wire("Day_5V", "Hạ áp OUT+/OUT− → mạch phụ PWR (cáp 2 x 0.75 mm²)", 1.6, RED_W,
     [("s", P["BCK"]["OUT+"], 6), TK("S", (P["BCK"]["OUT+"][0].x, S_), (XM, S_), "zyx"), TK("M", (XM, S_), (XM, N)),
      TK("N", (XM, N), (P["Mach_phu"]["PWR"][0].x, N)), ("g", (None, None, UP), "z"), ("e", P["Mach_phu"]["PWR"], 6, "yxz")])
wire("Day_VBAT", "V_BAT: thanh cái +24 V → mạch phụ (chia áp 100k/10k)", R_05, RED_W,
     [("s", P["BUS24"]["s4"], 6), TK("N", (-55, N), (P["Mach_phu"]["VBAT"][0].x, N), "yxz"), ("g", (None, None, UP), "z"),
      ("e", P["Mach_phu"]["VBAT"], 6, "yxz")])
wire("Cap_role_sac", "Mạch phụ ROLE → cuộn rơ-le sạc (2 lõi)", 1.3, WHT_W,
     [("s", P["Mach_phu"]["ROLE"], 6), ("g", (None, None, UP + 6), "z"), TK("N", (P["Mach_phu"]["ROLE"][0].x, N), (-DX + 2, N), "yxz"),
      ("g", (-DX - 2, None, None), "x"), ("e", P["CRB"]["C+"], 6, "yzx")])
jumpers = [("Cap_P4_phu_1", "P4 W1 → mạch phụ P4_1 (8 lõi)", "P4", "W1", "Mach_phu", "P4_1", 2.1, BLU_W),
           ("Cap_P4_phu_2", "P4 W2 → mạch phụ P4_2 (8 lõi)", "P4", "W2", "Mach_phu", "P4_2", 2.1, BLU_W),
           ("Cap_P4_IMU", "P4 W3 → IMU (6 lõi)", "P4", "W3", "IMU", "QT", 1.9, PNK_W),
           ("Cap_P4_MOSFET", "P4 W4 → MOSFET (LED_RING)", "P4", "W4", "M20_MOSFET", "HDR", 1.6, BLU_W),
           ("Cap_P4_CAN", "P4 E3 → CAN (4 lõi)", "P4", "E3", "M08_CAN", "HDR", 1.6, (0.95, 0.75, 0.10)),
           ("Cap_P4_TCA", "P4 E4 → TCA9535 I²C0 (4 lõi)", "P4", "E4", "M18_TCA9535", "I2C", 1.6, PNK_W),
           ("Cap_P4_opto_1", "P4 E5 → opto #1 OUT (6 lõi)", "P4", "E5", "M19_Opto_1", "OUT", 1.9, GRN_W),
           ("Cap_P4_opto_2", "P4 E6 → opto #2 OUT (6 lõi)", "P4", "E6", "M19_Opto_2", "OUT", 1.9, GRN_W),
           ("Cap_TCA_phu", "TCA9535 IO → mạch phụ (XSHUT / LPn, 8 lõi)", "M18_TCA9535", "IO", "Mach_phu", "TCA", 2.1, PUR_W),
           ("Cap_LDO_phu", "LDO → mạch phụ (5 V vào, 3.3 V ra)", "M32_LDO", "HDR", "Mach_phu", "LDO", 1.6, ORG_W)]
for i, (nm, lab, ma, pa, mb, pb, rr, col) in enumerate(jumpers):
    wire(nm, lab, rr, col, [("s", P[ma][pa], 4), ("g", (None, None, FLY[i]), "z"), ("e", P[mb][pb], 4, "xyz" if i % 2 else "yxz")])
# BTS7960 điều khiển: P4 E1 / E2 -> máng nam -> header BTS
for tag, pk in (("F", "E1"), ("R", "E2")):
    hp = P[f"BTS_{tag}"]["HDR"]
    wire(f"Cap_dk_BTS_{tag}", f"P4 {pk} → BTS7960 {tag}: RPWM, LPWM, EN, IS, 5 V, GND (8 lõi)", 2.1, BLU_W,
         [("s", P["P4"][pk], 4), ("g", (None, None, UP + 4), "z"), TK("S", (P["P4"][pk][0].x, S_), (hp[0].x, S_), "yxz"),
          ("g", (None, -DY - 8, None), "y"), ("g", (None, hp[0].y, None), "y"), ("e", hp, 6, "xyz")])
wire("Cap_CAN_ZLAC", "CAN H / L xoắn đôi + GND → ZLAC J4", 1.7, (0.95, 0.75, 0.10),
     [("s", P["M08_CAN"]["H"], 6), TK("N", (P["M08_CAN"]["H"][0].x, N), (0, N), "yxz"), ("g", (None, None, OVER_Z), "z"),
      ("e", P["ZLAC"]["J4"], 8, "yxz")])

# ---------- xi lanh: BTS M+/M- -> xi lanh (vòng dư cho chốt đáy xoay); hall -> mạch phụ ----------
for tag, xa in (("F", ACT_X[0]), ("R", ACT_X[1])):
    so = 1 if xa > 0 else -1
    place = App.Placement(P0 + V(xa, 0, 0), App.Rotation(V(0, 0, 1), axis))
    ex = place.multVec(V(so * 20, -19, 40))
    eh = place.multVec(V(so * 32, -19, 40))
    b = P[f"BTS_{tag}"]
    loop = coil(V(xa + so * 26, -118, 74), V(so, 0, 0), 12, 1.5, 4)
    for pol, key, col, off in (("duong", "M+", RED_W, 0.0), ("am", "M-", BLK_W, 3.5)):
        wire(f"Day_xi_lanh_{tag}_{pol}", f"BTS7960 {tag} {key} → xi lanh {'trước' if tag == 'F' else 'sau'} 1.0 mm²", R_10, col,
             [("s", b[key], 6), ("g", (None, None, 74 + off), "z"), ("g", (xa + so * 26 - so * 6, None, None), "x"),
              ("raw", [p + V(0, 0, off) for p in loop]), ("g", (None, ex.y - 12, None), "y"), ("g", (ex.x, None, ex.z + off), "xz"),
              ("e", (ex + V(0, 0, off), V(0, -1, 0)), 0.1, "y")], ties=(-40,))
    wire(f"Cap_hall_{tag}", f"Cáp hall A/B xi lanh {'trước' if tag == 'F' else 'sau'} (5 lõi chống nhiễu) → mạch phụ",
         2.0, GRY_W,
         [("s", (eh, V(0, -1, 0)), 8), ("g", (None, None, ZC), "z"), TK("S", (so * (DX - 2), S_), (XM, S_), "xyz"),
          TK("M", (XM, S_), (XM, N)), TK("N", (XM, N), (P["Mach_phu"][f"HALL_{'T' if tag == 'F' else 'S'}"][0].x, N)),
          ("g", (None, None, UP), "z"), ("e", P["Mach_phu"][f"HALL_{'T' if tag == 'F' else 'S'}"], 6, "yxz")])

# ---------- động cơ liền bánh: cáp pha + cáp encoder 600 mm vào ZLAC, phần thừa cuộn tròn ----------
Y_END = Y_CLAMP - NUT_T - 2
for tag, sy, key in (("trai", 1, "L"), ("phai", -1, "R")):
    tp = P["ZLAC"][f"{key}v"]
    jp = P["ZLAC"]["J2" if sy > 0 else "J6"]
    for cab, rr, col, dx, dy_ in (("pha", 3.5, BLK_W, 0.0, 0.0), ("encoder", 2.5, GRY_W, 6.0, -5.0 if sy > 0 else 7.0)):
        start = (V(dx, sy * Y_END, R_WHEEL), V(0, -sy, 0))
        if sy > 0:
            cl = coil(V(52, 167 + dy_, 116), V(0, 1, 0), 40, 1.9 if cab == "pha" else 1.65, 10.0, start=math.pi)
            legs = [("s", start, 6), ("g", (None, cl[0].y, cl[0].z), "yz"), ("g", (cl[0].x, None, None), "x"), ("raw", cl[1:])]
        else:
            cl = coil(V(-38, 166 + dy_, 118), V(0, 1, 0), 20, 0.0, 10.0, start=-math.pi / 2)   # bánh phải đi xa: không thừa
            legs = [("s", start, 6), ("g", (None, -160, None), "y"), ("g", (None, None, ZF0 + 6), "z"), ("g", (None, 162 + dy_, None), "y"),
                    ("g", (cl[0].x, None, None), "x"), ("g", (None, None, cl[0].z), "z"), ("g", (None, cl[0].y, None), "y"),
                    ("raw", cl[1:])]
        end = ("e", tp, 8, "zxy") if cab == "pha" else ("e", jp, 8, "yxz")
        if cab == "encoder" and sy < 0:                 # bánh phải: lên giữa 2 cụm cầu đấu ZLAC, né chân gá trục trái
            legs = legs[:3] + [("g", (None, 158, None), "y"), ("g", (-30, None, None), "x")]
        if cab == "encoder":
            legs += [("g", (None, None, OVER_Z), "z")]
        wire(f"Cap_{cab}_banh_{tag}", f"Cáp {'pha U/V/W (Ø7)' if cab == 'pha' else 'hall + encoder (Ø5)'} động cơ {tag}, 600 mm → ZLAC",
             rr, col, legs + [end], ties=(25,))

# ---------- cảm biến trước / sau: mạch phụ -> máng bắc -> bó dưới giằng -> cảm biến ----------
for tag, sx, key, tn in (("truoc", 1, "CB_TRUOC", "F"), ("sau", -1, "CB_SAU", "R")):
    pk = P["Mach_phu"][key]
    for dest, lab in ((f"TOF_{tag}", "ToF"), (f"CLIFF_{tag}_trai", "hụt sàn trái"), (f"CLIFF_{tag}_phai", "hụt sàn phải")):
        dp = P["SEN"][dest]
        legs = [("s", pk, 4), ("g", (None, None, UP), "z"), TK("N", (pk[0].x, N), (sx * XT, N), "yxz"),
                TK(tn + "N", (sx * XT, N, ZC), (sx * XT, N, TZ)), TK(tn, (sx * XT, N), (sx * XT, dp[0].y if abs(dp[0].y) < 185 else 185 * (1 if dp[0].y > 0 else -1)))]
        if dest.startswith("TOF"):
            legs += [("g", (sx * (L / 2 - 14), None, None), "x"), ("e", dp, 6, "yzx")]
        else:
            legs += [("e", dp, 10, "xyz")]
        wire(f"Cap_{dest}", f"Mạch phụ {key} → {lab} {tag} (6 lõi: SDA, SCL, 3.3 V, GND, INT, XSHUT)", 1.5,
             (0.60, 0.20, 0.70), legs)
# đèn WS2812
for tag, sy, key in (("trai", 1, "LED_T"), ("phai", -1, "LED_P")):
    pk, dp = P["Mach_phu"][key], P["SW"][f"LED_{tag}"]
    wire(f"Cap_WS2812_{tag}", f"Mạch phụ {key} → dải WS2812 {tag} (5 V, GND, DIN)", 1.6, WHT_W,
         [("s", pk, 4), ("g", (None, None, UP), "z"), TK("N", (pk[0].x, N), (XT, N), "yxz"), TK("FN", (XT, N, ZC), (XT, N, TZ)),
          TK("F", (XT, N), (XT, sy * 185)), ("g", (185, None, None), "x"), ("e", dp, 10, "yzx")])
# công tắc cản va, dừng khẩn NC2, khay hạ hết -> opto (24 V)
opto_in = [("Cap_can_va_truoc", "Công tắc cản va trước → opto #1 IN1", P["SW"]["CAN_VA_truoc"], "M19_Opto_1", "IN1", "F"),
           ("Cap_can_va_sau", "Công tắc cản va sau → opto #1 IN2", P["SW"]["CAN_VA_sau"], "M19_Opto_1", "IN2", "R"),
           ("Cap_dung_khan_NC2", "Dừng khẩn NC2 → opto #1 IN3 (ESTOP_SENSE)", P["SW"]["NC2a"], "M19_Opto_1", "IN3", "R")]
for nm, lab, sp_, om, oi, tn in opto_in:
    sx = 1 if tn == "F" else -1
    wire(nm, lab + " (2 lõi)", 1.3, GRN_W,
         [("s", sp_, 6), TK(tn, (sx * XT, sp_[0].y), (sx * XT, S_), "zxy"), TK(tn + "S", (sx * XT, S_, TZ), (sx * XT, S_, ZC)),
          TK("S", (sx * XT, S_), (P[om][oi][0].x, S_)), ("e", P[om][oi], 6, "zyx")])
wire("Cap_cong_tac_khay", "Công tắc khay hạ hết → opto #1 IN4 (qua lỗ nắp)", 1.3, GRN_W,
     [("s", P["SW"]["KHAY"], 5), ("g", (None, None, OVER_Z), "z"), TK("N", (0, N), (XM, N), "yxz"), TK("M", (XM, N), (XM, S_)),
      TK("S", (XM, S_), (P["M19_Opto_1"]["IN4"][0].x, S_)), ("e", P["M19_Opto_1"]["IN4"], 6, "zyx")])

# ---------- camera: cáp FFC 15 chân qua lỗ tâm tấm đáy, rãnh dưới hộp pin, hành lang trước, vào P4 ----------
FFC_Y, FFC_W = P4_CSI.y, 16.0
ffc_pts = [V(12.5, FFC_Y, 32.2), V(14, FFC_Y, 32.2), V(14, FFC_Y, ZF0 + 6), V(150, FFC_Y, ZF0 + 6), V(150, FFC_Y, ZD + 34),
           V(P4_CSI.x + 8, FFC_Y, ZD + 34), V(P4_CSI.x + 8, FFC_Y, P4_CSI.z), V(P4_CSI.x, FFC_Y, P4_CSI.z)]
segs = []
for a, b in zip(smooth(ffc_pts, 4.0), smooth(ffc_pts, 4.0)[1:]):
    d = b - a
    ln = d.Length
    if ln < 1e-3:
        continue
    d.normalize()
    zd_ = d.cross(V(0, 1, 0))
    mtx = App.Matrix(d.x, 0, zd_.x, a.x, d.y, 1, zd_.y, a.y, d.z, 0, zd_.z, a.z, 0, 0, 0, 1)
    bx_ = Part.makeBox(ln, FFC_W, 0.4, V(0, -FFC_W / 2, -0.2))
    bx_.transformShape(mtx)
    segs.append(bx_)
ffc_len = sum((b - a).Length for a, b in zip(ffc_pts, ffc_pts[1:]))
add("Cap_FFC_camera", Part.makeCompound(segs), (0.85, 0.65, 0.25), g_day, f"M05 cáp FFC camera (rộng 16 mm) – dài {ffc_len:.0f} mm")
wire("Day_LED_vong", "MOSFET L+/L− → LED vòng 24 V (cặp 0.5 mm²) qua rãnh dưới pin", R_05, RED_W,
     [("s", P["M20_MOSFET"]["L+"], 6), TK("S", (P["M20_MOSFET"]["L+"][0].x, S_), (DX - 2, S_), "zyx"), ("g", (150, None, None), "x"),
      ("g", (None, -107, None), "y"), ("g", (None, None, ZF0 + 6), "z"), ("g", (12, None, None), "x"), ("g", (None, -15, None), "y"),
      ("g", (None, None, 27), "z"), ("g", (22, None, None), "x")])

# ---------- I²C0 lên khay: máng -> lỗ nắp cạnh bản lề -> vòng dây mềm -> dưới khay -> 2 VL53L0X ----------
fix = V(-60, YH + 28, Z_TOP + 26)
on_tray = V(-60, YH + 25, z_rib - 2)
pk = P["Mach_phu"]["KHAY"]
wire("Cap_khay_co_dinh", "Mạch phụ KHAY → khay: đoạn cố định (6 lõi, qua lỗ nắp có đệm cao su)", 1.6, PNK_W,
     [("s", pk, 4), ("g", (None, None, UP), "z"), TK("N", (pk[0].x, N), (XM, N), "yxz"), TK("M", (XM, N), (XM, S_)),
      TK("S", (XM, S_), (-60, S_)), ("g", (None, -DY - 8, None), "y"), ("g", (-60, None, None), "x"), ("g", (None, -186, None), "y"), ("g", (None, None, 195), "z"), ("g", (None, YH + 45, None), "y"),
      ("g", (None, None, Z_TOP + 10), "z"), ("g", (None, fix.y, fix.z), "yz")], ties=(-60,))
mid = (fix + rot.multVec(on_tray)) * 0.5 + V(0, 14, 0)
wire("Cap_khay_mem", "Vòng dây mềm qua bản lề (dư cho khay lật 40°)", 1.6, PNK_W,
     [("s", (fix, V(0, 0, 1)), 0.01), ("raw", [mid, rot.multVec(on_tray)])])
for tag, xx in (("sau", -130.0), ("truoc", 130.0)):
    loc = [on_tray, V(-60, 230, z_rib - 2), V(xx, 230, z_rib - 2), V(xx, 236, z_rib - 2), V(xx, 236, z_top + 4)]
    wire(f"Cap_khay_{tag}", f"Nhánh dưới khay → VL53L0X {tag} (qua lỗ Ø8 sát gờ trái)", 1.3, PNK_W,
         [("s", (rot.multVec(loc[0]), V(0, 0, 1)), 0.01), ("raw", [rot.multVec(p) for p in loc[1:]])], ties=(120, 300))
khay = doc.getObject("Khay")
holes_tray = fuse([cyl_z(4, z_sheet - 1, z_top + 1, xx, 236) for xx in (-130, 130)])
holes_tray.Placement = rot.multiply(holes_tray.Placement)
khay.Shape = khay.Shape.cut(holes_tray)

# ---------- bó dây dưới 2 giằng ngang: dây rút ôm khít tiết diện bó + đế dán mỗi ~60 mm ----------
for key in ("F", "R", "FN", "FS", "RN", "RS"):
    tr_ = TR_[key]
    users = [w for w in WIRES.values() if key in w["trunks"]]
    if not users:
        continue
    rmax = max(w["r"] for w in users) + 0.3
    rings, mounts = [], []
    for a, b in zip(tr_.pts, tr_.pts[1:]):
        d = b - a
        ln = d.Length
        d.normalize()
        ax = max(range(3), key=lambda i: abs((d.x, d.y, d.z)[i]))
        lo = [min((lane_vec(w["lane"]).x, lane_vec(w["lane"]).y, lane_vec(w["lane"]).z)[i] for w in users) - rmax for i in range(3)]
        hi = [max((lane_vec(w["lane"]).x, lane_vec(w["lane"]).y, lane_vec(w["lane"]).z)[i] for w in users) + rmax for i in range(3)]
        for s_ in [20 + 60 * k for k in range(int((ln - 20) / 60) + 1)]:
            p = a + d * s_
            c = [p.x, p.y, p.z]
            o0 = [c[i] + lo[i] - 1.2 for i in range(3)]
            o1 = [c[i] + hi[i] + 1.2 for i in range(3)]
            i0 = [c[i] + lo[i] for i in range(3)]
            i1 = [c[i] + hi[i] for i in range(3)]
            o0[ax], o1[ax] = c[ax] - 2, c[ax] + 2
            i0[ax], i1[ax] = c[ax] - 3, c[ax] + 3
            rings.append(box(o0[0], o1[0], o0[1], o1[1], o0[2], o1[2]).cut(box(i0[0], i1[0], i0[1], i1[1], i0[2], i1[2])))
            if ax != 2 and Z_TOP - TUBE - o1[2] > 0.5:   # đoạn nằm ngang: đế dán dưới giằng
                mounts.append(box(p.x - 7, p.x + 7, p.y - 7, p.y + 7, o1[2], Z_TOP - TUBE))
    add(f"Bo_day_{key}_day_rut", Part.makeCompound(rings), (0.95, 0.95, 0.95), g_day, f"Dây rút bó {key}")
    if mounts:
        add(f"Bo_day_{key}_de_dan", Part.makeCompound(mounts), (0.95, 0.95, 0.95), g_day, f"Đế dán dây rút bó {key}")

# ================= LỖ ĐI DÂY TRÊN VỎ / NẮP (có đệm cao su) =================
vo = doc.getObject("Vo_che")
vo_holes = [cyl_y(5, -W, W, 185, 184), cyl_x(4, L / 2 - 2, L / 2 + 4, 80, 66), cyl_x(4, L / 2 - 2, L / 2 + 4, -80, 66),
            cyl_x(5, L / 2 - 2, L / 2 + 4, 0, TOF_Z - 6), cyl_x(5, -L / 2 - 4, -L / 2 + 2, 0, TOF_Z - 6),
            box(L / 2 - 2, L / 2 + 4, 38, 42, 82, 88), box(-L / 2 - 4, -L / 2 + 2, 38, 42, 82, 88),
            cyl_x(3.2, -L, L, -150, 85), cyl_x(3.2, -L, L, 150, 85),
            cyl_x(21, -L / 2 - 4, -L / 2 + 2, -140, 165), cyl_x(12, -L / 2 - 4, -L / 2 + 2, 60, 165),
            box(-L / 2 - 4, -L / 2 + 2, 116, 164, 136, 184)]
vo.Shape = vo.Shape.cut(fuse(vo_holes))
nap = doc.getObject("Nap_tren")
nap.Shape = nap.Shape.cut(fuse([cyl_z(5, Z_TOP - 1, Z_TOP + 3, 0, SW_Y + 8), cyl_z(6, Z_TOP - 1, Z_TOP + 3, -60, YH + 45)]))

print(f"điện: tấm mạch z = {ZD:.1f}, {len(WIRES)} dây; làn dùng nhiều nhất {max(w['lane'] for w in WIRES.values()) + 1}/{LM * LM}; "
      f"đoạn không vuông góc ngoài cuộn dây: {len(NONORTHO)}")
for n in NONORTHO[:12]:
    print("   chéo:", n)
print(f"   cáp pha bánh trái {WIRES['Cap_pha_banh_trai']['length']:.0f} mm, phải {WIRES['Cap_pha_banh_phai']['length']:.0f} mm "
      f"(hãng 600 ± 50); encoder trái {WIRES['Cap_encoder_banh_trai']['length']:.0f}, phải {WIRES['Cap_encoder_banh_phai']['length']:.0f}; "
      f"FFC {ffc_len:.0f} mm")
