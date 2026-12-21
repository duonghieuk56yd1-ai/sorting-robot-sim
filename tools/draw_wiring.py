"""Vẽ sơ đồ đấu nối điện của robot theo docs/dien/so_do_noi_day.md (bản v2).

3 tờ khổ A2 (594 x 420 mm), đơn vị toạ độ = mm:
  tờ 1  nguồn động lực, dừng khẩn, sạc
  tờ 2  bus I²C, CAN, camera
  tờ 3  vào / ra: opto, xi lanh điện, LED, analog
Ra media/images/so_do_dien/*.png và một file PDF gộp 3 tờ.

Quy ước: dây chéo nhau không có chấm = không nối. Cờ cùng tên = cùng một dây.
Số GPIO của P4 chưa chốt (mục 4 của tài liệu): chân P4 ghi theo số tín hiệu #n.
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, Polygon, Rectangle

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "media/images/so_do_dien"
W, H = 594, 420

C = dict(p24="#d62728", p24s="#8b0000", gnd="#111111", p5="#ff7f0e", p33="#d6336c",
         sda="#1f77b4", scl="#17becf", canh="#c9a400", canl="#2ca02c", din="#2e8b57",
         dout="#8e44ad", ana="#8c564b", u="#e0b400", v="#2ca02c", w="#1f5fbf", ffc="#7f7f7f",
         hall="#555555")
PIN = 3.0


class Sheet:
    def __init__(self, no, title):
        self.fig = plt.figure(figsize=(W / 25.4, H / 25.4))
        ax = self.ax = self.fig.add_axes([0, 0, 1, 1])
        ax.set_xlim(0, W)
        ax.set_ylim(0, H)
        ax.axis("off")
        ax.add_patch(Rectangle((5, 5), W - 10, H - 10, fill=False, lw=1.5, ec="#222"))
        ax.text(12, H - 12, f"TỜ {no}/3 – {title}", fontsize=15, weight="bold", va="top")
        ax.text(12, H - 20, "Robot phân loại AGV · Nhóm 02 · theo docs/dien/so_do_noi_day.md v2 · "
                "dây chéo không có chấm = không nối · cờ cùng tên = cùng một dây",
                fontsize=7.5, color="#444", va="top")
        self.no = no

    def save(self, name, pdf):
        OUT.mkdir(parents=True, exist_ok=True)
        self.fig.savefig(OUT / name, dpi=200, facecolor="white")
        pdf.savefig(self.fig, facecolor="white")
        plt.close(self.fig)


class Blk:
    def __init__(self, sh, x, y, w, h, title, sub=None, fc="#f3f5f7", ec="#333", tpos="top", fs=8):
        self.ax, self.x, self.y, self.w, self.h, self.p = sh.ax, x, y, w, h, {}
        self.ax.add_patch(Rectangle((x, y - h), w, h, fc=fc, ec=ec, lw=1.2, zorder=2))
        ty = {"top": y - 2.0, "mid": y - h / 2 + 3, "bottom": y - h + 8}[tpos]
        self.ax.text(x + w / 2, ty, title, ha="center", va="top", fontsize=fs, weight="bold", zorder=3)
        if sub:
            self.ax.text(x + w / 2, ty - 3.6, sub, ha="center", va="top", fontsize=6, color="#444",
                         zorder=3, linespacing=1.15)

    def pin(self, side, name, off, label=None, fs=6):
        x, y, w, h = self.x, self.y, self.w, self.h
        label = name if label is None else label
        if side == "L":
            a, e, t, kw = (x, y - off), (x - PIN, y - off), (x + 1.2, y - off), dict(ha="left", va="center")
        elif side == "R":
            a, e, t, kw = (x + w, y - off), (x + w + PIN, y - off), (x + w - 1.2, y - off), dict(ha="right", va="center")
        elif side == "T":
            a, e, t, kw = (x + off, y), (x + off, y + PIN), (x + off, y - 1.2), dict(ha="center", va="top", rotation=90)
        else:
            a, e, t, kw = (x + off, y - h), (x + off, y - h - PIN), (x + off, y - h + 1.2), dict(ha="center", va="bottom", rotation=90)
        self.ax.plot([a[0], e[0]], [a[1], e[1]], color="#333", lw=1, zorder=3)
        if label:
            self.ax.text(*t, label, fontsize=fs, zorder=3, **kw)
        self.p[name] = e
        return e

    def __getitem__(self, k):
        return self.p[k]


def wire(ax, pts, c, lw=1.4, ls="-", z=1):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=c, lw=lw, ls=ls, solid_capstyle="butt", zorder=z)


def hv(a, b):
    return [a, (b[0], a[1]), b]


def vh(a, b):
    return [a, (a[0], b[1]), b]


def hvh(a, b, xm):
    return [a, (xm, a[1]), (xm, b[1]), b]


def vhv(a, b, ym):
    return [a, (a[0], ym), (b[0], ym), b]


def dot(ax, p, c="#111"):
    ax.add_patch(Circle(p, 0.9, color=c, zorder=4))


def tag(ax, p, t, c="#222", rot=0, fs=5.8):
    ax.text(p[0], p[1], t, fontsize=fs, color=c, ha="center", va="center", rotation=rot, zorder=6,
            bbox=dict(fc="white", ec="none", pad=0.4))


def flag(ax, p, t, c, d="R", ln=4, fs=6):
    """Cờ tên dây ở đầu chân p, hướng d."""
    dx, dy = {"R": (ln, 0), "L": (-ln, 0), "U": (0, ln), "D": (0, -ln)}[d]
    e = (p[0] + dx, p[1] + dy)
    wire(ax, [p, e], c, lw=1.2)
    kw = {"R": dict(ha="left", va="center"), "L": dict(ha="right", va="center"),
          "U": dict(ha="center", va="bottom", rotation=90), "D": dict(ha="center", va="top", rotation=90)}[d]
    ax.text(e[0] + (0.6 if d == "R" else -0.6 if d == "L" else 0), e[1] + (0.6 if d == "U" else -0.6 if d == "D" else 0),
            t, fontsize=fs, color=c, zorder=6, bbox=dict(fc="white", ec=c, lw=0.7, pad=0.5, boxstyle="round,pad=0.25"), **kw)
    return e


def vcc(ax, p, t, c, d="U"):
    s = 1 if d == "U" else -1
    e = (p[0], p[1] + 3 * s)
    wire(ax, [p, e], c, lw=1.2)
    ax.plot([e[0] - 2, e[0] + 2], [e[1], e[1]], color=c, lw=1.6)
    ax.text(e[0], e[1] + 0.8 * s, t, fontsize=5.8, color=c, ha="center", va="bottom" if s > 0 else "top", weight="bold")


def gnd(ax, p):
    e = (p[0], p[1] - 2.2)
    wire(ax, [p, e], C["gnd"], lw=1.2)
    for i, hw in enumerate((2.2, 1.4, 0.6)):
        ax.plot([e[0] - hw, e[0] + hw], [e[1] - i * 0.8] * 2, color=C["gnd"], lw=1.2)


def res(ax, a, b, label, c="#333", fs=5.6):
    vert = abs(a[0] - b[0]) < 1e-6
    m = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
    if vert:
        s = 1 if b[1] > a[1] else -1
        wire(ax, [a, (m[0], m[1] - 3 * s)], c, lw=1.1)
        wire(ax, [(m[0], m[1] + 3 * s), b], c, lw=1.1)
        ax.add_patch(Rectangle((m[0] - 1.1, m[1] - 3), 2.2, 6, fc="white", ec=c, lw=1, zorder=3))
        ax.text(m[0] + 1.8, m[1], label, fontsize=fs, va="center", ha="left", color="#222")
    else:
        s = 1 if b[0] > a[0] else -1
        wire(ax, [a, (m[0] - 3 * s, m[1])], c, lw=1.1)
        wire(ax, [(m[0] + 3 * s, m[1]), b], c, lw=1.1)
        ax.add_patch(Rectangle((m[0] - 3, m[1] - 1.1), 6, 2.2, fc="white", ec=c, lw=1, zorder=3))
        ax.text(m[0], m[1] + 1.8, label, fontsize=fs, va="bottom", ha="center", color="#222")


def cap(ax, a, b, label, c="#333", fs=5.6):
    """Tụ nằm dọc giữa a (trên) và b (dưới)."""
    m = (a[0], (a[1] + b[1]) / 2)
    wire(ax, [a, (m[0], m[1] + 0.7)], c, lw=1.1)
    wire(ax, [(m[0], m[1] - 0.7), b], c, lw=1.1)
    for yy in (m[1] + 0.7, m[1] - 0.7):
        ax.plot([m[0] - 2, m[0] + 2], [yy, yy], color=c, lw=1.6, zorder=3)
    ax.text(m[0] + 2.6, m[1], label, fontsize=fs, va="center", ha="left")


def diode(ax, a, b, label, c="#333", fs=5.6):
    """Diode dọc, anode a, cathode b."""
    m = (a[0], (a[1] + b[1]) / 2)
    s = 1 if b[1] > a[1] else -1
    wire(ax, [a, (m[0], m[1] - 1.5 * s)], c, lw=1.1)
    wire(ax, [(m[0], m[1] + 1.5 * s), b], c, lw=1.1)
    ax.add_patch(Polygon([(m[0] - 1.6, m[1] - 1.5 * s), (m[0] + 1.6, m[1] - 1.5 * s), (m[0], m[1] + 1.5 * s)],
                         fc=c, ec=c, zorder=3))
    ax.plot([m[0] - 1.6, m[0] + 1.6], [m[1] + 1.5 * s] * 2, color=c, lw=1.4, zorder=3)
    ax.text(m[0] + 2.4, m[1], label, fontsize=fs, va="center", ha="left")


def sw(ax, a, b, label, nc=False, c="#333", fs=5.8):
    """Công tắc nằm ngang giữa a và b."""
    m = (a[0] + b[0]) / 2
    p1, p2 = (m - 4, a[1]), (m + 4, a[1])
    wire(ax, [a, p1], c, lw=1.2)
    wire(ax, [p2, b], c, lw=1.2)
    for p in (p1, p2):
        ax.add_patch(Circle(p, 0.7, fc="white", ec=c, lw=1, zorder=3))
    if nc:
        ax.plot([p1[0], p2[0] + 0.6], [a[1] - 1.0, a[1] - 1.0], color=c, lw=1.4, zorder=3)
    else:
        ax.plot([p1[0], p2[0]], [a[1], a[1] + 3.2], color=c, lw=1.4, zorder=3)
    ax.text(m, a[1] + 3.8, label, fontsize=fs, ha="center", va="bottom")


def legend(ax, x, y, items, title="Màu dây"):
    ax.text(x, y, title, fontsize=7.5, weight="bold", va="top")
    for i, (c, t, ls) in enumerate(items):
        yy = y - 6 - i * 4.4
        ax.plot([x, x + 10], [yy, yy], color=c, lw=2, ls=ls)
        ax.text(x + 12, yy, t, fontsize=6.3, va="center")


def note(ax, x, y, lines, w=150, title="Ghi chú"):
    ax.add_patch(Rectangle((x, y - 6 - 4.2 * len(lines)), w, 8 + 4.2 * len(lines), fc="#fffbea", ec="#c9a400", lw=1))
    ax.text(x + 2, y, title, fontsize=7.5, weight="bold", va="top")
    for i, t in enumerate(lines):
        ax.text(x + 2, y - 5.5 - i * 4.2, t, fontsize=6.2, va="top")


# ───────────────────────────── TỜ 1: NGUỒN ─────────────────────────────
def sheet1(pdf):
    s = Sheet(1, "NGUỒN ĐỘNG LỰC, DỪNG KHẨN, SẠC")
    ax = s.ax

    bat = Blk(s, 25, 360, 70, 95, "M30  PIN Li-ion 7S4P", "cell 21700 · 25.9 V (21–29.4 V)\n20 Ah · BMS 7S 40 A")
    bat.pin("R", "P+", 25, "P+  (XT60 xả)")
    bat.pin("L", "P-", 40, "P−  (XT60 xả)")
    bat.pin("R", "C+", 70, "C+  (XT30 sạc)")
    bat.pin("R", "C-", 82, "C−  (XT30 sạc)")

    f0 = Blk(s, 120, 348, 40, 22, "F0  cầu chì 25 A", "bo XT60 + đế ATC")
    f0.pin("L", "i", 13, "")
    f0.pin("R", "o", 13, "")
    sw0 = Blk(s, 182, 348, 42, 22, "M36  công tắc tổng", "≥ 30 A DC")
    sw0.pin("L", "i", 13, "")
    sw0.pin("R", "o", 13, "")
    wire(ax, [bat["P+"], f0["i"]], C["p24"], 2.6)
    tag(ax, (108, 335), "2.5 mm²")
    wire(ax, [f0["o"], sw0["i"]], C["p24"], 2.6)
    # thanh cái +24 V
    ax.add_patch(Rectangle((245, 120), 5, 248, fc=C["p24"], ec="none"))
    ax.text(247.5, 244, "THANH CÁI +24 V (trước contactor)", rotation=90, ha="center", va="center",
            fontsize=6.5, color="white", weight="bold")
    wire(ax, [sw0["o"], (245, 335)], C["p24"], 2.6)
    tag(ax, (236, 335), "2.5 mm²")
    # thanh cái GND
    ax.add_patch(Rectangle((12, 24), 576, 4.5, fc=C["gnd"], ec="none"))
    ax.text(300, 26.2, "THANH CÁI GND – điểm sao, nối thẳng về âm pin (P−)", ha="center", va="center",
            fontsize=6.5, color="white", weight="bold")
    wire(ax, [bat["P-"], (14, 320), (14, 28.5)], C["gnd"], 2.6)
    tag(ax, (14, 200), "2.5 mm²", rot=90)

    # contactor K1
    k1 = Blk(s, 290, 378, 72, 56, "M34  CONTACTOR K1", "cuộn 24 V · tiếp điểm chính ≥ 30 A\n+ 1 tiếp điểm phụ NO (13–14)")
    k1.pin("L", "L1", 23, "1 (vào)")
    k1.pin("R", "T1", 23, "2 (ra)")
    for n, o in (("A2", 6), ("A1", 16), ("14", 28), ("13", 56)):
        k1.pin("B", n, o)
    wire(ax, [(250, 355), k1["L1"]], C["p24"], 2.6)
    tag(ax, (268, 355), "2.5 mm²")

    fa = Blk(s, 388, 378, 48, 64, "Hộp cầu chì A", "sau contactor (ATC)")
    fa.pin("L", "i", 23, "")
    fa.pin("R", "f20", 18, "20 A")
    fa.pin("R", "f10a", 36, "10 A")
    fa.pin("R", "f10b", 51, "10 A")
    wire(ax, [k1["T1"], fa["i"]], C["p24s"], 2.6)
    tag(ax, (375, 355), "2.5 mm²")

    # ZLAC8015D + 2 động cơ
    z = Blk(s, 465, 410, 75, 100, "M07  ZLAC8015D", "driver BLDC 2 kênh (FOC)\nCANopen 500 kbps · 20–48 V", tpos="mid")
    z.pin("L", "V+", 50, "V+ (DC+)")
    z.pin("L", "V-", 62, "V− (DC−)")
    z.pin("L", "CH", 80, "CANH")
    z.pin("L", "CL", 87, "CANL")
    z.pin("L", "CG", 94, "GND CAN")
    for side, base in (("L", 14), ("R", 56)):
        for i, ph in enumerate("UVW"):
            z.pin("R", side + ph, base + 6 * i, f"{'TRÁI' if side == 'L' else 'PHẢI'} {ph}")
        z.pin("R", side + "H", base + 20, "hall + encoder")
    wire(ax, [fa["f20"], z["V+"]], C["p24s"], 2.6)
    tag(ax, (450, 360), "2.5 mm²")
    wire(ax, [z["V-"], (452, 348), (452, 28.5)], C["gnd"], 2.6)
    cap(ax, (447, 360), (447, 348), "")
    tag(ax, (447, 366), "C1 1000 µF 35 V", fs=5.2)
    flag(ax, z["CH"], "CANH → tờ 2", C["canh"], "L")
    flag(ax, z["CL"], "CANL → tờ 2", C["canl"], "L", ln=10)
    flag(ax, z["CG"], "GND CAN → tờ 2", C["gnd"], "L")
    for side, top in (("L", 402), ("R", 360)):
        mo = Blk(s, 553, top, 34, 40, f"M06 bánh {'TRÁI' if side == 'L' else 'PHẢI'}", "ZLLG65ASM250", tpos="bottom", fs=6.5)
        for i, ph in enumerate("UVW"):
            mo.pin("L", ph, 6 + 6 * i, ph)
            wire(ax, [z[side + ph], mo[ph]], C[ph.lower()], 1.8)
        mo.pin("L", "H", 26, "hall/enc")
        wire(ax, [z[side + "H"], mo["H"]], C["hall"], 1.4, ls="--")
    tag(ax, (546, 312), "cáp hãng 600 mm · vàng U / xanh lá V / xanh dương W", fs=5.2)

    # 2 BTS7960 + 2 xi lanh
    for k, top, f, xv in ((1, 300, "f10a", 445), (2, 245, "f10b", 441)):
        b = Blk(s, 465, top, 60, 42, f"M23  BTS7960 #{k}", "IBT-2 · " + ("xi lanh TRƯỚC" if k == 1 else "xi lanh SAU")
                + "\nheader 8 chân → tờ 3")
        b.pin("L", "B+", 14, "B+")
        b.pin("L", "B-", 26, "B−")
        b.pin("R", "M+", 14, "M+")
        b.pin("R", "M-", 26, "M−")
        wire(ax, [fa[f], (xv, fa[f][1]), (xv, b["B+"][1]), b["B+"]], C["p24s"], 1.8)
        wire(ax, [b["B-"], (455 + k * 3, b["B-"][1]), (455 + k * 3, 28.5)], C["gnd"], 1.8)
        a = Blk(s, 545, top, 42, 42, f"M22 xi lanh #{k}", "24 V · 500 N\nhành trình 108 mm\nhall 5 lõi → tờ 3")
        a.pin("L", "M+", 14, "M+")
        a.pin("L", "M-", 26, "M−")
        wire(ax, [b["M+"], a["M+"]], C["p24s"], 1.8)
        wire(ax, [b["M-"], a["M-"]], C["gnd"], 1.8)
    tag(ax, (536, 290), "1.0 mm²", fs=5.2)

    # hộp cầu chì B, hạ áp, LED vòng
    fb = Blk(s, 290, 190, 50, 62, "Hộp cầu chì B", "trước contactor (ATC)")
    fb.pin("L", "i", 15, "")
    fb.pin("R", "f3", 15, "3 A")
    fb.pin("R", "f2", 46, "2 A")
    fb.pin("R", "f1", 58, "1 A")
    wire(ax, [(250, 175), fb["i"]], C["p24"], 1.8)
    tag(ax, (268, 175), "1.0 mm²")

    bk = Blk(s, 380, 195, 50, 32, "M31  hạ áp 24 → 5 V", "≥ 5 A, vào ≥ 32 V")
    bk.pin("L", "I+", 20, "IN+")
    bk.pin("L", "I-", 27, "IN−")
    bk.pin("R", "O+", 20, "OUT+")
    bk.pin("R", "O-", 27, "OUT−")
    wire(ax, [fb["f3"], bk["I+"]], C["p24"], 1.6)
    cap(ax, (369, 175), (369, 168), "")
    tag(ax, (369, 182), "C2 470 µF 35 V", fs=5.2)
    wire(ax, [bk["I-"], (373, 168), (373, 28.5)], C["gnd"], 1.6)
    ldo = Blk(s, 468, 195, 48, 32, "M32  5 → 3.3 V", "≥ 1 A, riêng cho cảm biến")
    ldo.pin("L", "I", 20, "IN")
    ldo.pin("L", "G", 27, "GND")
    ldo.pin("R", "O", 20, "OUT")
    wire(ax, [bk["O+"], ldo["I"]], C["p5"], 1.6)
    tag(ax, (444, 175), "0.75 mm²", fs=5.2)
    wire(ax, [bk["O-"], (436, 168), (436, 28.5)], C["gnd"], 1.6)
    gnd(ax, ldo["G"])
    dot(ax, (444, 175), C["p5"])
    flag(ax, (444, 175), "+5V → tờ 2, 3", C["p5"], "D", ln=4, fs=5.4)
    flag(ax, ldo["O"], "+3V3 → tờ 2, 3", C["p33"], "R", ln=4)

    led = Blk(s, 380, 152, 50, 20, "M04  vòng LED 850 nm", "24 V (12 V thì qua M33)", fs=6.8)
    led.pin("L", "+", 8, "+")
    led.pin("R", "-", 8, "−")
    q1 = Blk(s, 468, 152, 48, 20, "M20  MOSFET Q1", "AOD4184", fs=6.8)
    q1.pin("L", "D", 8, "D (V−)")
    q1.pin("L", "S", 15, "S (GND)")
    q1.pin("R", "G", 8, "SIG")
    wire(ax, [fb["f2"], led["+"]], C["p24"], 1.2)
    tag(ax, (360, 144), "0.5 mm²", fs=5.2)
    wire(ax, [led["-"], q1["D"]], C["p24"], 1.2)
    gnd(ax, q1["S"])
    flag(ax, q1["G"], "#21 LED_RING (tờ 3)", C["dout"], "R")

    # mạch dừng khẩn
    st = Blk(s, 290, 292, 40, 24, "M17  START", "nút NO", fs=7)
    st.pin("R", "3", 14, "3")
    st.pin("L", "4", 14, "4")
    es = Blk(s, 372, 292, 44, 42, "M16  DỪNG KHẨN", "nấm, 2 tiếp điểm NC", fs=7)
    es.pin("R", "11", 14, "11")
    es.pin("L", "12", 14, "12")
    es.pin("R", "21", 30, "21")
    es.pin("L", "22", 30, "22")
    f1 = fb["f1"]
    wire(ax, [f1, (356, f1[1]), (356, 244), (430, 244), (430, es["11"][1]), es["11"]], C["p24"], 1.2)
    dot(ax, (430, es["21"][1]), C["p24"])
    wire(ax, [(430, es["21"][1]), es["21"]], C["p24"], 1.2)
    tag(ax, (395, 244), "0.5 mm²", fs=5.2)
    flag(ax, es["22"], "ESTOP_NC2 → opto CH3 (tờ 3)", C["din"], "L", ln=5, fs=5.4)
    n1 = (348, es["12"][1])
    wire(ax, [es["12"], st["3"]], C["p24"], 1.2)
    dot(ax, n1, C["p24"])
    wire(ax, [n1, (n1[0], k1["13"][1])], C["p24"], 1.2)
    wire(ax, [k1["13"], (n1[0], k1["13"][1])], C["p24"], 1.2)
    n2y = 308
    wire(ax, [st["4"], (282, st["4"][1]), (282, n2y), (k1["14"][0], n2y), k1["14"]], C["p24"], 1.2)
    dot(ax, (k1["A1"][0], n2y), C["p24"])
    wire(ax, [(k1["A1"][0], n2y), k1["A1"]], C["p24"], 1.2)
    dot(ax, (282, 296), C["p24"])
    flag(ax, (282, 296), "CONTACTOR_ON → opto CH8 (tờ 3)", C["din"], "L", ln=5, fs=5.4)
    wire(ax, [k1["A2"], (k1["A2"][0], 312)], C["gnd"], 1.2)
    wire(ax, [(k1["A2"][0], 312), (276, 312), (276, 306)], C["gnd"], 1.2)
    gnd(ax, (276, 306))
    flag(ax, (356, 118), "+24V_F1A (1 A) → opto, V_BAT, cuộn K2 (tờ 3)", C["p24"], "R", ln=4, fs=5.6)
    wire(ax, [(356, f1[1]), (356, 118)], C["p24"], 1.2)
    dot(ax, (356, f1[1]), C["p24"])

    # sạc
    dk = Blk(s, 25, 225, 55, 32, "Tiếp điểm sạc", "2 lá đồng mặt trước\n29.4 V từ sạc M38 (dock)", fs=7)
    dk.pin("R", "-", 12, "−")
    dk.pin("R", "+", 24, "+")
    k2 = Blk(s, 118, 228, 58, 42, "M37  rơ-le sạc K2", "Finder 40.11 · cuộn 24 V", fs=7)
    k2.pin("L", "COM", 25, "COM (11)")
    k2.pin("R", "NO", 25, "NO (14)")
    k2.pin("B", "A1", 14, "A1")
    k2.pin("B", "A2", 44, "A2")
    wire(ax, [dk["+"], k2["COM"]], C["p24"], 1.8)
    wire(ax, [k2["NO"], (190, k2["NO"][1]), (190, bat["C+"][1]), bat["C+"]], C["p24"], 1.8)
    tag(ax, (190, 245), "1.5 mm²", rot=90)
    wire(ax, [dk["-"], (100, dk["-"][1]), (100, bat["C-"][1]), bat["C-"]], C["gnd"], 1.8)
    dot(ax, (90, dk["+"][1]), C["p24"])
    flag(ax, (90, dk["+"][1]), "DOCK+ → opto CH7", C["din"], "D", ln=4, fs=5.2)
    flag(ax, (100, 180), "DOCK− → opto CH7", C["gnd"], "D", ln=0.01, fs=5.2)
    wire(ax, [(100, dk["-"][1]), (100, 180)], C["gnd"], 1.2)
    dot(ax, (100, dk["-"][1]), C["gnd"])
    flag(ax, k2["A1"], "+24V_F1A", C["p24"], "D", ln=4, fs=5.4)
    flag(ax, k2["A2"], "← Q3 (TCA P1.2, tờ 3)", C["dout"], "D", ln=4, fs=5.4)

    legend(ax, 20, 140, [(C["p24"], "+24 V trước contactor", "-"), (C["p24s"], "+24 V sau contactor (mất khi dừng khẩn)", "-"),
                         (C["gnd"], "GND / 0 V", "-"), (C["p5"], "+5 V", "-"), (C["p33"], "+3.3 V", "-"),
                         (C["u"], "pha U (vàng)", "-"), (C["v"], "pha V (xanh lá)", "-"), (C["w"], "pha W (xanh dương)", "-"),
                         (C["hall"], "cáp hall / encoder", "--"), (C["din"], "tín hiệu vào", "-"), (C["dout"], "tín hiệu ra", "-")])
    note(ax, 120, 140, [
        "1. Bấm dừng khẩn: NC1 (11–12) mở → K1 nhả → ZLAC + 2 BTS7960 mất điện ngay.",
        "2. Nhả nút: K1 không tự đóng; phải bấm START (tiếp điểm phụ 13–14 song song START để tự giữ).",
        "3. Cản va chỉ báo về P4 (tờ 3), phanh mềm qua CAN.",
        "4. GND động lực (ZLAC, BTS, hạ áp) đi dây riêng về thanh GND,",
        "    không đi chung dây GND tín hiệu.",
        "5. Cuộn K2 cần MOSFET + diode (tờ 3): TCA9535 không kéo được cuộn rơ-le.",
        "+5V cấp: P4-NANO, mạch phụ, logic BTS7960, hall xi lanh, WS2812, còi.",
        "6. Cầu chì A sau contactor; cầu chì B trước contactor (P4, LED, dừng khẩn",
        "    vẫn có điện khi dừng khẩn để báo lỗi về máy chủ).",
    ], w=118)
    s.save("so_do_1_nguon.png", pdf)


# ───────────────────────────── TỜ 2: BUS ─────────────────────────────
def p4_block(s, h, pins, extra_sub=""):
    p4 = Blk(s, 22, 395, 100, h, "M01  ESP32-P4-NANO", "Waveshare · ESP32-P4 xử lý\n+ ESP32-C6 Wi-Fi 6 (SDIO)" + extra_sub,
             fc="#e8f1fb", tpos="top", fs=8.5)
    for name, y, label in pins:
        p4.pin("R", name, 395 - y, label, fs=6.2)
    return p4


def sheet2(pdf):
    s = Sheet(2, "BUS I²C, CAN, CAMERA")
    ax = s.ax
    Y = dict(SDA1=342, SCL1=336, CLF=300, TF=293, TR=286, SDA0=200, SCL0=194, IMU=150, EXP=143, TX=80, RX=73)
    p4 = p4_block(s, 335, [("SDA1", Y["SDA1"], "#4 I2C1_SDA"), ("SCL1", Y["SCL1"], "#5 I2C1_SCL"),
                           ("CLF", Y["CLF"], "#8 CLIFF_INT"), ("TF", Y["TF"], "#9 TOF_F_INT"), ("TR", Y["TR"], "#10 TOF_R_INT"),
                           ("SDA0", Y["SDA0"], "#2 I2C0_SDA (GPIO7)"), ("SCL0", Y["SCL0"], "#3 I2C0_SCL (GPIO8)"),
                           ("IMU", Y["IMU"], "#11 IMU_INT"), ("EXP", Y["EXP"], "#12 EXP_INT"),
                           ("TX", Y["TX"], "#6 CAN_TX"), ("RX", Y["RX"], "#7 CAN_RX")])
    p4.pin("L", "5V", 60, "5V")
    p4.pin("L", "G", 70, "GND")
    flag(ax, p4["5V"], "+5V", C["p5"], "L", ln=3)
    wire(ax, [p4["G"], (14, p4["G"][1]), (14, p4["G"][1] - 4)], C["gnd"], 1.2)
    gnd(ax, (14, p4["G"][1] - 4))
    p4.pin("B", "CSI", 30, "MIPI-CSI (FPC)")
    p4.pin("B", "STB", 80, "#25 CAM_STROBE")

    # I2C1: 2 VL53L5CX + 4 VL6180X
    xe = 585
    wire(ax, [p4["SDA1"], (xe, Y["SDA1"])], C["sda"], 1.6)
    wire(ax, [p4["SCL1"], (xe, Y["SCL1"])], C["scl"], 1.6)
    ax.text(xe, Y["SDA1"] + 2, "I2C1 – bus an toàn · 400 kHz · SDA", fontsize=6.5, color=C["sda"], ha="right", va="bottom", weight="bold")
    ax.text(xe, Y["SCL1"] - 2, "SCL", fontsize=6.5, color=C["scl"], ha="right", va="top", weight="bold")
    for x, n, lab in ((135, "SDA1", "2.2k"), (142, "SCL1", "2.2k")):
        dot(ax, (x, Y[n]), C[n[:3].lower()])
        res(ax, (x, Y[n]), (x, 362), lab)
        vcc(ax, (x, 362), "+3V3", C["p33"])
    sens = [("VL53L5CX TRƯỚC", "M09 · 0x30 · (267, 0, 140)", "LPn", "TCA P0.4", "#9 TOF_F_INT", "TF"),
            ("VL53L5CX SAU", "M09 · 0x31 · (−267, 0, 140)", "LPn", "TCA P0.5", "#10 TOF_R_INT", "TR"),
            ("VL6180X TRƯỚC TRÁI", "M10 · 0x32 · hụt sàn", "XSHUT", "TCA P0.0", "CLIFF_INT", "CLF"),
            ("VL6180X TRƯỚC PHẢI", "M10 · 0x33 · hụt sàn", "XSHUT", "TCA P0.1", "CLIFF_INT", "CLF"),
            ("VL6180X SAU TRÁI", "M10 · 0x34 · hụt sàn", "XSHUT", "TCA P0.2", "CLIFF_INT", "CLF"),
            ("VL6180X SAU PHẢI", "M10 · 0x35 · hụt sàn", "XSHUT", "TCA P0.3", "CLIFF_INT", "CLF")]
    for i, (t, sub, en, en_net, int_net, _) in enumerate(sens):
        x = 160 + i * 71
        b = Blk(s, x, 318, 58, 40, t, sub, tpos="mid", fs=6.5)
        b.pin("T", "VIN", 8, "VIN")
        b.pin("T", "SCL", 36, "SCL")
        b.pin("T", "SDA", 48, "SDA")
        b.pin("B", "GND", 8, "GND")
        b.pin("B", "EN", 30, en)
        b.pin("B", "INT", 48, "GPIO1" if "6180" in t else "INT")
        vcc(ax, b["VIN"], "+3V3", C["p33"])
        for n in ("SDA", "SCL"):
            yb = Y[n + "1"]
            wire(ax, [b[n], (b[n][0], yb)], C[n.lower()], 1.3)
            dot(ax, (b[n][0], yb), C[n.lower()])
        gnd(ax, b["GND"])
        flag(ax, b["EN"], en_net, C["dout"], "D", ln=3, fs=5.4)
        flag(ax, b["INT"], int_net, C["din"], "D", ln=3, fs=5.4)
    flag(ax, p4["TF"], "TOF_F_INT", C["din"], "R", ln=4)
    flag(ax, p4["TR"], "TOF_R_INT", C["din"], "R", ln=4)
    flag(ax, p4["CLF"], "CLIFF_INT", C["din"], "R", ln=4)
    res(ax, (128, Y["CLF"]), (128, 316), "10k")
    dot(ax, (128, Y["CLF"]), C["din"])
    vcc(ax, (128, 316), "+3V3", C["p33"])
    ax.text(160, 251, "4 chân GPIO1 của VL6180X (open-drain) nối chung 1 dây CLIFF_INT, kéo lên 10k. "
            "Mỗi VL6180X tự báo khi đo xa hơn 6 cm (mép lỗ / mép sàn).", fontsize=6, color="#444", va="top")

    # I2C0: BNO085, TCA9535, 2 VL53L0X khay; SCCB camera dùng chung
    wire(ax, [p4["SDA0"], (xe, Y["SDA0"])], C["sda"], 1.6)
    wire(ax, [p4["SCL0"], (xe, Y["SCL0"])], C["scl"], 1.6)
    ax.text(xe, Y["SDA0"] + 2, "I2C0 – bus phụ · 400 kHz · SDA (chung SCCB camera)", fontsize=6.5, color=C["sda"], ha="right", va="bottom", weight="bold")
    ax.text(xe, Y["SCL0"] - 2, "SCL", fontsize=6.5, color=C["scl"], ha="right", va="top", weight="bold")
    for x, n in ((135, "SDA0"), (142, "SCL0")):
        dot(ax, (x, Y[n]), C[n[:3].lower()])
        res(ax, (x, Y[n]), (x, 220), "4.7k")
        vcc(ax, (x, 220), "+3V3", C["p33"])

    imu = Blk(s, 160, 178, 60, 48, "M12  BNO085", "IMU · 0x4A\ntâm robot, trên tấm mạch", tpos="mid", fs=7)
    tca = Blk(s, 245, 182, 58, 74, "M18  TCA9535", "mở rộng I/O · 0x20", tpos="mid", fs=7)
    l0 = [Blk(s, 445 + i * 72, 178, 58, 48, f"VL53L0X khay {i + 1}", f"M11 · 0x3{6 + i}\ngờ trái khay x = {'+' if i == 0 else '−'}130",
              tpos="mid", fs=6.8) for i in range(2)]
    for b, pins in ((imu, ("VIN", 8, "SCL", 34, "SDA", 48)), (tca, ("VCC", 8, "SCL", 34, "SDA", 48)),
                    (l0[0], ("VIN", 8, "SCL", 34, "SDA", 48)), (l0[1], ("VIN", 8, "SCL", 34, "SDA", 48))):
        b.pin("T", pins[0], pins[1], pins[0])
        b.pin("T", "SCL", pins[3], "SCL")
        b.pin("T", "SDA", pins[5], "SDA")
        vcc(ax, b[pins[0]], "+3V3", C["p33"])
        for n in ("SDA", "SCL"):
            wire(ax, [b[n], (b[n][0], Y[n + "0"])], C[n.lower()], 1.3)
            dot(ax, (b[n][0], Y[n + "0"]), C[n.lower()])
    imu.pin("B", "GND", 8, "GND")
    imu.pin("B", "RST", 28, "RST")
    imu.pin("B", "INT", 48, "INT")
    gnd(ax, imu["GND"])
    flag(ax, imu["RST"], "TCA P1.0", C["dout"], "D", ln=3, fs=5.4)
    flag(ax, imu["INT"], "IMU_INT", C["din"], "D", ln=3, fs=5.4)
    tca.pin("B", "GND", 8, "GND")
    tca.pin("B", "A", 26, "A0 A1 A2")
    tca.pin("B", "INT", 48, "INT")
    gnd(ax, tca["GND"])
    wire(ax, [tca["A"], (tca["A"][0], tca["A"][1] - 2)], C["gnd"], 1.2)
    gnd(ax, (tca["A"][0], tca["A"][1] - 2))
    flag(ax, tca["INT"], "EXP_INT", C["din"], "D", ln=3, fs=5.4)
    tpins = [("P0.0", "XSHUT VL6180X trước trái", "dout"), ("P0.1", "XSHUT VL6180X trước phải", "dout"),
             ("P0.2", "XSHUT VL6180X sau trái", "dout"), ("P0.3", "XSHUT VL6180X sau phải", "dout"),
             ("P0.4", "LPn VL53L5CX trước", "dout"), ("P0.5", "LPn VL53L5CX sau", "dout"),
             ("P0.6", "XSHUT VL53L0X khay 1", "dout"), ("P0.7", "XSHUT VL53L0X khay 2", "dout"),
             ("P1.0", "RST BNO085", "dout"), ("P1.1", "còi – Q2 (tờ 3)", "dout"), ("P1.2", "rơ-le sạc – Q3 (tờ 3)", "dout"),
             ("P1.3", "← opto CH7 DOCK (tờ 3)", "din"), ("P1.4", "← opto CH8 CONTACTOR_ON (tờ 3)", "din"),
             ("P1.5", "camera power / reset (nếu có)", "dout"), ("P1.6", "dự phòng", "din"), ("P1.7", "dự phòng", "din")]
    for i, (pn, t, c) in enumerate(tpins):
        e = tca.pin("R", pn, 7 + i * 4.0, pn, fs=5.6)
        flag(ax, e, t, C[c], "R", ln=3, fs=5.2)
    for i, b in enumerate(l0):
        b.pin("B", "GND", 8, "GND")
        b.pin("B", "EN", 30, "XSHUT")
        gnd(ax, b["GND"])
        flag(ax, b["EN"], f"TCA P0.{6 + i}", C["dout"], "D", ln=3, fs=5.4)
    ax.text(445, 108, "Bó I2C0 lên khay: cáp mềm có lưới, ≤ 30 cm, qua lỗ nắp cạnh bản lề,\n"
            "có vòng dây mềm cho khay lật 40°. Dài hơn thì thêm IC đệm I²C (P82B715).", fontsize=6, color="#444", va="top")
    flag(ax, p4["IMU"], "IMU_INT", C["din"], "R", ln=4)
    flag(ax, p4["EXP"], "EXP_INT", C["din"], "R", ln=4)

    # CAN
    can = Blk(s, 160, 95, 62, 42, "M08  SN65HVD230", "module CAN 3.3 V", tpos="mid", fs=7)
    can.pin("L", "D", 15, "D (TX)")
    can.pin("L", "R", 22, "R (RX)")
    can.pin("T", "VCC", 10, "3V3")
    can.pin("B", "GND", 10, "GND")
    can.pin("B", "RS", 24, "Rs")
    can.pin("R", "H", 15, "CANH")
    can.pin("R", "L", 22, "CANL")
    can.pin("R", "G", 34, "GND")
    vcc(ax, can["VCC"], "+3V3", C["p33"])
    gnd(ax, can["GND"])
    gnd(ax, can["RS"])
    wire(ax, [p4["TX"], can["D"]], C["dout"], 1.4)
    wire(ax, [can["R"], p4["RX"]], C["din"], 1.4)
    zl = Blk(s, 320, 95, 70, 42, "M07  ZLAC8015D", "cổng CAN (xem tờ 1)", tpos="mid", fs=7)
    zl.pin("L", "H", 15, "CANH")
    zl.pin("L", "L", 22, "CANL")
    zl.pin("L", "G", 34, "GND CAN")
    wire(ax, [can["H"], zl["H"]], C["canh"], 1.8)
    wire(ax, [can["L"], zl["L"]], C["canl"], 1.8)
    wire(ax, [can["G"], zl["G"]], C["gnd"], 1.4)
    for x in (232, 310):
        dot(ax, (x, can["H"][1]), C["canh"])
        dot(ax, (x, can["L"][1]), C["canl"])
        res(ax, (x, can["H"][1]), (x, can["L"][1]), "")
    ax.text(236, 69.5, "120 Ω (thường có sẵn trên module)", fontsize=5.4, va="center")
    ax.text(308, 66.5, "120 Ω (công tắc DIP trên driver)", fontsize=5.4, va="center", ha="right")
    tag(ax, (270, 86), "cáp xoắn đôi 0.3 mm² · JST-GH 3 chân (H, L, GND) · 500 kbps", fs=5.4)
    ax.text(240, 48, "Cài trên driver: thời gian chờ mất lệnh (heartbeat) ≈ 200 ms → tự phanh nếu P4 treo.", fontsize=6, color="#444")

    # camera
    cam = Blk(s, 22, 42, 100, 26, "M02  OV9281 + M03 ống kính M12 + M04 LED", "global shutter · mono · MIPI 2 lane · tâm gầm (0, 0, 30)", fs=6.8)
    cam.pin("T", "FPC", 30, "")
    cam.pin("T", "FS", 80, "")
    wire(ax, [p4["CSI"], cam["FPC"]], C["ffc"], 4)
    tag(ax, (52, 52), "FFC 15 chân, 400 mm\nCSI 2 lane + SCCB (GPIO7/8)", fs=5.2)
    wire(ax, [p4["STB"], cam["FS"]], C["din"], 1.2, ls="--")
    tag(ax, (102, 52), "FSTROBE (tuỳ chọn)", fs=5.2)

    legend(ax, 400, 100, [(C["sda"], "I²C SDA", "-"), (C["scl"], "I²C SCL", "-"), (C["canh"], "CANH", "-"),
                          (C["canl"], "CANL", "-"), (C["din"], "tín hiệu vào P4 (ngắt)", "-"), (C["dout"], "tín hiệu ra (XSHUT, RST…)", "-"),
                          (C["ffc"], "cáp FFC camera", "-")])
    note(ax, 470, 100, [
        "Chân P4 ghi theo số tín hiệu #n (mục 4 tài liệu).",
        "#2/#3 = GPIO7/8 theo Waveshare (kiểm tra lại);",
        "các chân khác điền sau khi tra header NANO.",
        "Các ToF ST mặc định 0x29: lúc khởi động giữ",
        "hết XSHUT/LPn = 0, bật từng con, ghi địa chỉ mới.",
        "Mọi cảm biến lấy 3.3 V từ M32, không lấy 3V3 của NANO.",
    ], w=115)
    s.save("so_do_2_bus.png", pdf)


# ───────────────────────────── TỜ 3: VÀO / RA ─────────────────────────────
def sheet3(pdf):
    s = Sheet(3, "VÀO / RA: OPTO, XI LANH ĐIỆN, LED, ANALOG")
    ax = s.ax
    o1 = Blk(s, 180, 392, 58, 64, "M19  OPTO #1", "PC817 × 4 · vào 24 V", tpos="mid", fs=7)
    o2 = Blk(s, 180, 318, 58, 64, "M19  OPTO #2", "PC817 × 4 · vào 24 V", tpos="mid", fs=7)
    chans = [(o1, 1, "BUMP_F", "#13", "M15 cản va TRƯỚC (NO)", "sw"), (o1, 2, "BUMP_R", "#14", "M15 cản va SAU (NO)", "sw"),
             (o1, 3, "ESTOP_SENSE", "#15", "ESTOP_NC2 (tờ 1)", "net"), (o1, 4, "TRAY_DOWN", "#16", "M15 khay hạ hết (NO)", "sw"),
             (o2, 5, "ACT_END_EXT", "#17", "M14 cuối hành trình ĐẨY (nếu có)", "sw"),
             (o2, 6, "ACT_END_RET", "#18", "M14 cuối hành trình RÚT (nếu có)", "sw"),
             (o2, 7, "DOCK", "TCA P1.3", "DOCK+ (tờ 1)", "dock"), (o2, 8, "CONTACTOR_ON", "TCA P1.4", "CONTACTOR_ON = K1 A1 (tờ 1)", "net")]
    pins = []
    bus24 = 392
    for b, k, name, dst, src, kind in chans:
        i = (k - 1) % 4
        off = 12 + i * 13
        out = b.pin("L", f"O{k}", off, f"OUT{k}")
        ip = b.pin("R", f"I{k}+", off - 3, f"IN{k}+")
        im = b.pin("R", f"I{k}-", off + 3, f"IN{k}−")
        if dst.startswith("#"):
            pins.append((f"O{k}", out[1], f"{dst} {name}"))
        else:
            flag(ax, out, f"{dst} ({name})", C["din"], "L", ln=8, fs=5.6)
        if kind == "sw":
            sw(ax, ip, (bus24, ip[1]), src)
            dot(ax, (bus24, ip[1]), C["p24"])
        else:
            flag(ax, ip, "← " + src, C["din"], "R", ln=5, fs=5.6)
        if kind == "dock":
            flag(ax, im, "← DOCK− (tờ 1)", C["gnd"], "R", ln=5, fs=5.6)
        else:
            flag(ax, im, "0V", C["gnd"], "R", ln=3, fs=5.2)
    for b in (o1, o2):
        b.pin("T", "VCC", 50, "VCC")
        b.pin("L", "GND", 60, "GND")
        vcc(ax, b["VCC"], "+3V3", C["p33"])
        gnd(ax, b["GND"])
    wire(ax, [(bus24, 386), (bus24, o2["I6+"][1])], C["p24"], 1.4)
    flag(ax, (bus24, 386), "+24V_F1A (tờ 1)", C["p24"], "R", ln=4, fs=5.6)
    ax.text(250, 252, "Đầu ra opto: collector → chân P4, kéo lên 10k lên 3.3 V (module có sẵn hoặc thêm), "
            "emitter → GND. Tích cực mức thấp.", fontsize=6, color="#444", va="top")

    # xi lanh điện
    bts = {}
    for k, top in ((1, 238), (2, 168)):
        b = Blk(s, 180, top, 58, 56, f"M23  BTS7960 #{k}", "header 8 chân (IBT-2)", tpos="mid", fs=7)
        names = [("RPWM", "RPWM"), ("LPWM", "LPWM"), ("REN", "R_EN"), ("LEN", "L_EN"), ("RIS", "R_IS"), ("LIS", "L_IS")]
        for i, (n, lab) in enumerate(names):
            b.pin("L", n, 8 + i * 7, lab)
        b.pin("T", "VCC", 50, "VCC")
        b.pin("L", "GND", 51, "GND")
        vcc(ax, b["VCC"], "+5V", C["p5"])
        gnd(ax, b["GND"])
        bts[k] = b
        pins += [(f"RPWM{k}", b["RPWM"][1], f"#{19 if k == 1 else 29} ACT{k}_RPWM"),
                 (f"LPWM{k}", b["LPWM"][1], f"#{20 if k == 1 else 30} ACT{k}_LPWM"),
                 (f"IS{k}", b["RIS"][1], f"#{24 if k == 1 else 31} ACT{k}_IS")]
        # R_EN + L_EN chung → ACT_EN; R_IS + L_IS chung → IS
        xe_ = b["REN"][0] - 3
        wire(ax, [b["REN"], (xe_, b["REN"][1]), (xe_, b["LEN"][1]), b["LEN"]], C["dout"], 1.2)
        dot(ax, (xe_, b["REN"][1]), C["dout"])
        flag(ax, (xe_, (b["REN"][1] + b["LEN"][1]) / 2), "ACT_EN (#26)", C["dout"], "L", ln=4, fs=5.4)
        wire(ax, [b["RIS"], (xe_, b["RIS"][1]), (xe_, b["LIS"][1]), b["LIS"]], C["ana"], 1.2)
        dot(ax, (xe_, b["RIS"][1]), C["ana"])
        ax.text(243, top - 8, "B+ / B− / M+ / M− → tờ 1", fontsize=5.6, color="#444")
        hc = Blk(s, 300, top, 60, 50, f"Giắc hall xi lanh #{k}", "cáp 5 lõi có lưới · JST-XH", tpos="mid", fs=6.8)
        for n, off, lab in (("V", 10, "V hall"), ("G", 20, "GND"), ("SH", 30, "lưới")):
            hc.pin("L", n, off, lab)
        flag(ax, hc["V"], "+5V", C["p5"], "L", ln=4, fs=5.6)
        for n in ("G", "SH"):
            q = hc[n]
            wire(ax, [q, (q[0] - 4, q[1]), (q[0] - 4, q[1] - 2)], C["gnd"], 1.2)
            gnd(ax, (q[0] - 4, q[1] - 2))
        for n, off, num, up in (("A", 12, 27 if k == 1 else 32, True), ("B", 22, 28 if k == 1 else 33, False)):
            q = hc.pin("R", n, off, f"Hall {n}")
            nd = (372, q[1])
            wire(ax, [q, nd], C["din"], 1.2)
            dot(ax, nd, C["din"])
            r_end = (nd[0], nd[1] + 16) if up else (nd[0], nd[1] - 16)
            res(ax, nd, r_end, "4.7k")
            vcc(ax, r_end, "+3V3", C["p33"], d="U" if up else "D")
            flag(ax, nd, f"#{num} ACT{k}_HALL_{n}", C["din"], "R", ln=6, fs=5.4)
    ax.text(400, 238, "Hall ra open-collector: kéo lên 3.3 V bằng 4.7k (như hình).\n"
            "Hall ra mức 5 V: thay bằng cầu chia 10k / 20k.\n"
            "Lưới chống nhiễu chỉ nối GND ở phía robot.\n"
            "PCNT đếm 2 chiều A/B; 2 xi lanh chạy đồng bộ theo hall.", fontsize=6, color="#444", va="top")

    # đầu ra khác
    pins += [("LED", 86, "#21 LED_RING"), ("WS", 72, "#22 LED_DATA"), ("VB", 56, "#23 V_BAT")]
    flag(ax, (125, 86), "LED_RING → SIG Q1 (tờ 1)", C["dout"], "R", ln=0.01, fs=5.6)
    ic = Blk(s, 180, 80, 42, 18, "M28  74AHCT125", "", fs=6.5)
    ic.pin("L", "A", 8, "1A")
    ic.pin("R", "Y", 8, "1Y")
    ic.pin("T", "VCC", 34, "")
    ic.pin("B", "OE", 34, "")
    vcc(ax, ic["VCC"], "+5V", C["p5"])
    gnd(ax, ic["OE"])
    ax.text(203, 56, "1OE → GND", fontsize=5.4, ha="center")
    wire(ax, [(125, 72), ic["A"]], C["dout"], 1.2)
    ws = Blk(s, 252, 80, 52, 18, "M27  WS2812B", "2 dải hai bên thân", fs=6.5)
    ws.pin("L", "DIN", 8, "DIN")
    ws.pin("T", "V", 40, "")
    ws.pin("B", "G", 40, "")
    vcc(ax, ws["V"], "+5V", C["p5"])
    gnd(ax, ws["G"])
    res(ax, ic["Y"], ws["DIN"], "330 Ω")
    ax.text(258, 54, "tụ 1000 µF ở đầu dải", fontsize=5.4)
    # V_BAT
    nb = (140, 56)
    wire(ax, [(125, 56), nb], C["ana"], 1.2)
    dot(ax, nb, C["ana"])
    res(ax, nb, (nb[0], 66), "100k")
    flag(ax, (nb[0], 66), "+24V_F1A", C["p24"], "R", ln=3, fs=5.4)
    res(ax, nb, (nb[0], 40), "10k")
    gnd(ax, (nb[0], 40))
    wire(ax, [nb, (156, 56)], C["ana"], 1.2)
    cap(ax, (156, 56), (156, 44), "100 nF")
    gnd(ax, (156, 44))
    ax.text(128, 30, "29.4 V → 2.67 V · 21 V → 1.91 V", fontsize=5.4)

    # còi, cuộn K2
    for x, t, sub, net, load in ((330, "Q2  S8050 + còi 5 V", "B ← 1k ← TCA P1.1", "TCA P1.1", "còi: + → 5 V, − → C"),
                                 (420, "Q3  AO3400 + cuộn K2", "G ← 100 Ω ← TCA P1.2 · 10k G–S", "TCA P1.2",
                                  "cuộn K2: A1 → +24V_F1A, A2 → D\ndiode 1N4007 song song cuộn")):
        q = Blk(s, x, 86, 80, 32, t, sub, fs=6.8)
        q.pin("L", "IN", 18, "")
        flag(ax, q["IN"], net, C["dout"], "L", ln=4, fs=5.4)
        ax.text(x + 40, 70, load, fontsize=5.6, ha="center", va="top")

    # P4 vẽ sau cùng để chân thẳng hàng với các khối; tín hiệu nối bằng cờ đặt ở khoảng trống
    pins += [("STB", 117, "#25 CAM_STROBE"), ("H1A", 112, "#27 ACT1_HALL_A"), ("H1B", 107, "#28 ACT1_HALL_B"),
             ("H2A", 102, "#32 ACT2_HALL_A"), ("H2B", 97, "#33 ACT2_HALL_B"), ("EN", 92, "#26 ACT_EN")]
    p4 = Blk(s, 22, 395, 100, 345, "M01  ESP32-P4-NANO", "Waveshare · ESP32-P4", fc="#e8f1fb", fs=8.5)
    for n, y, lab in pins:
        p4.pin("R", n, 395 - y, lab, fs=6.2)
    for n, t, c in (("H1A", "ACT1_HALL_A", "din"), ("H1B", "ACT1_HALL_B", "din"), ("H2A", "ACT2_HALL_A", "din"),
                    ("H2B", "ACT2_HALL_B", "din"), ("EN", "ACT_EN", "dout"), ("STB", "CAM_STROBE (tờ 2)", "din")):
        flag(ax, p4[n], t, C[c], "R", ln=4, fs=5.4)
    for n, y, lab in pins:
        if n[0] == "O":
            k = int(n[1:])
            wire(ax, [p4[n], (o1 if k <= 4 else o2)[n]], C["din"], 1.3)
        elif n.startswith(("RPWM", "LPWM")):
            wire(ax, [p4[n], bts[int(n[-1])][n[:4]]], C["dout"], 1.3)
        elif n.startswith("IS"):
            k = int(n[-1])
            nd = (140, y)
            res(ax, nd, (174, y), "10k")
            wire(ax, [p4[n], nd], C["ana"], 1.2)
            dot(ax, nd, C["ana"])
            diode(ax, nd, (nd[0], y + 7), "")
            vcc(ax, (nd[0], y + 7), "+3V3", C["p33"])
            cap(ax, (nd[0] - 8, y), (nd[0] - 8, y - 8), "")
            dot(ax, (nd[0] - 8, y), C["ana"])
            gnd(ax, (nd[0] - 8, y - 8))
            ax.text(nd[0] - 6, y - 4, "100 nF", fontsize=5)
            ax.text(nd[0] + 2.4, y + 4, "BAT54", fontsize=5)
    legend(ax, 470, 395, [(C["p24"], "+24 V (cầu chì 1 A)", "-"), (C["gnd"], "GND / 0 V", "-"), (C["p5"], "+5 V", "-"),
                          (C["p33"], "+3.3 V", "-"), (C["din"], "tín hiệu vào P4", "-"), (C["dout"], "tín hiệu ra từ P4", "-"),
                          (C["ana"], "analog (ADC)", "-")])
    note(ax, 470, 330, [
        "Mọi tín hiệu 24 V qua opto, không nối thẳng vào P4.",
        "Chân P4 ghi theo số tín hiệu #n (mục 4 tài liệu);",
        "số GPIO điền sau khi tra header ESP32-P4-NANO.",
        "Thiếu chân: chuyển #16–#18 sang TCA9535 P1.6–P1.7",
        "(ngắt chung qua EXP_INT), bỏ #25 trước.",
        "ACT_IS: chọn cầu chia theo điện trở IS của module.",
        "P4 có 4 đơn vị PCNT: đủ cho 2 xi lanh (A/B).",
    ], w=115)
    s.save("so_do_3_vao_ra.png", pdf)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    with PdfPages(OUT / "so_do_dau_noi.pdf") as pdf:
        sheet1(pdf)
        sheet2(pdf)
        sheet3(pdf)
    print("→", OUT)


if __name__ == "__main__":
    main()
