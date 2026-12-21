"""Vẽ các sơ đồ khối cho báo cáo (chương 5, 6) -> docs/bao_cao_v2/hinh/.

Chạy: python3 docs/bao_cao_v2/ve_so_do.py
Sửa chữ hay thêm khối: sửa danh sách box(...) / arrow(...) trong từng hàm rồi chạy lại.
"""
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch

OUT = Path(__file__).resolve().parent / "hinh"
OUT.mkdir(exist_ok=True)
plt.rcParams["font.family"] = "DejaVu Sans"
INK, BLUE, GREY, FILL, HI = "#2A2A2E", "#1F73D9", "#777", "#FFFFFF", "#E8F1FC"


def canvas(w, h):
    fig, ax = plt.subplots(figsize=(w, h), dpi=200)
    ax.set_xlim(0, w)
    ax.set_ylim(0, h)
    ax.axis("off")
    return fig, ax


def box(ax, x, y, w, h, text, fc=FILL, ec=GREY, bold=False, size=9.5):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.08", fc=fc, ec=ec, lw=1.2))
    ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=size, color=INK,
            weight="bold" if bold else "normal", linespacing=1.3)
    return (x, y, w, h)


def arrow(ax, p, q, label=None, color=GREY, both=False, lx=0, ly=0.08):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle="<|-|>" if both else "-|>", mutation_scale=11, color=color, lw=1.3))
    if label:
        ax.text((p[0] + q[0]) / 2 + lx, (p[1] + q[1]) / 2 + ly, label, ha="center", va="bottom", fontsize=8, color=GREY)


def save(fig, name):
    fig.savefig(OUT / name, bbox_inches="tight", pad_inches=0.08, facecolor="white")
    plt.close(fig)


def nguon():
    """Hình 5.1: pin 24 V cấp thẳng cho tải lớn, 2 mạch hạ áp cho phần điều khiển."""
    fig, ax = canvas(10, 4.6)
    box(ax, 0.2, 3.6, 2.4, 0.6, "Tiếp điểm sạc 29.2 V\n(dock)")
    box(ax, 0.2, 2.35, 2.4, 0.85, "Pin LiFePO4 8S2P\n25.6 V 12 Ah + BMS", fc=HI, ec=BLUE, bold=True)
    box(ax, 0.2, 1.1, 2.4, 0.75, "Cầu chì 15 A\nnút dừng khẩn")
    arrow(ax, (1.4, 3.6), (1.4, 3.2))
    arrow(ax, (1.4, 2.35), (1.4, 1.85))
    ax.plot([2.6, 3.3, 3.3], [1.47, 1.47, 4.05], color=GREY, lw=1.3)
    ax.plot([3.3, 3.3], [1.47, 0.35], color=GREY, lw=1.3)
    ax.text(3.4, 0.3, "thanh 24 V", fontsize=8, color=GREY)
    rows = [("Driver BLDC 2 kênh", "2 động cơ BLDC 24 V có hộp số"), ("MOSFET + cầu chì", "Máy nén mini 24 V + bình 0.5 l"),
            ("MOSFET + cầu chì", "Van 3/2 24 V → 2 xi lanh Ø20"), ("Hạ áp 24 → 5.1 V 5 A", "Raspberry Pi 5 + camera QR"),
            ("Hạ áp 24 → 5 V 2 A", "STM32H743 + cảm biến")]
    for k, (a, b) in enumerate(rows):
        y = 3.8 - k * 0.82
        arrow(ax, (3.3, y + 0.25), (4.0, y + 0.25))
        box(ax, 4.0, y, 2.4, 0.5, a, size=9)
        arrow(ax, (6.4, y + 0.25), (6.9, y + 0.25))
        box(ax, 6.9, y, 3.0, 0.5, b, size=9)
    save(fig, "5_1_nguon.png")


def dieu_khien():
    """Hình 5.2: máy chủ ra lệnh theo ô qua Wi-Fi; STM32 tự phanh khi có sự cố, không chờ Pi."""
    fig, ax = canvas(10, 4.8)
    box(ax, 3.9, 4.05, 2.4, 0.55, "Máy chủ điều phối", bold=True)
    box(ax, 3.9, 2.95, 2.4, 0.55, "Raspberry Pi 5", bold=True)
    box(ax, 3.4, 0.35, 3.4, 1.9, "STM32H743\n\nđọc cảm biến, bám tốc độ bánh,\nphanh khẩn: cản va, hụt sàn,\nmất Wi-Fi > 1 s;\nđóng / mở van lật khay", fc=HI, ec=BLUE, bold=False, size=8.8)
    arrow(ax, (5.1, 4.05), (5.1, 3.5), "Wi-Fi: chuỗi ô được đi, vị trí robot", both=True, lx=1.9, ly=-0.05)
    arrow(ax, (5.1, 2.95), (5.1, 2.25), "UART", both=True, lx=0.35, ly=-0.05)
    box(ax, 0.1, 2.95, 2.6, 0.55, "Camera QR OV9281", size=9)
    arrow(ax, (2.7, 3.22), (3.9, 3.22), "USB")
    for k, (t, lab) in enumerate((("8 ToF + IMU BNO085", "I²C"), ("Cản va, công tắc khay,\ncông tắc từ", "GPIO"), ("Cảm biến áp 0–10 bar", "ADC"))):
        y = 1.75 - k * 0.68
        box(ax, 0.1, y, 2.6, 0.55, t, size=8.8)
        arrow(ax, (2.7, y + 0.27), (3.4, y + 0.27), lab)
    for k, (t, lab) in enumerate((("Driver BLDC → 2 bánh", "CAN"), ("MOSFET → máy nén", "GPIO"), ("MOSFET → van 3/2", "GPIO"))):
        y = 1.75 - k * 0.68
        arrow(ax, (6.8, y + 0.27), (7.4, y + 0.27), lab)
        box(ax, 7.4, y, 2.5, 0.55, t, size=8.8)
    save(fig, "5_2_dieu_khien.png")


def vong_doi():
    """Hình 6.1: vòng đời 1 robot trong bộ điều phối (sim/dispatch.py)."""
    fig, ax = canvas(10.5, 3.7)
    st = [(0.2, 2.5, "home\nđứng ở dock, sạc"), (2.75, 2.5, "to_slot1 / at_slot1\nchỗ chờ (dãy đi lên)"),
          (5.3, 2.5, "to_pick\ntới ô nhận hàng"), (7.85, 2.5, "loading\ntrạm mở cửa,\nkiện rơi vào khay")]
    for x, y, t in st:
        box(ax, x, y, 2.3, 0.8, t, size=8.6, fc=HI if "loading" in t else FILL, ec=BLUE if "loading" in t else GREY)
    for k in range(3):
        arrow(ax, (st[k][0] + 2.3, 2.9), (st[k + 1][0], 2.9))
    box(ax, 7.85, 0.6, 2.3, 0.8, "to_drop\ntới ô cạnh lỗ đích", size=8.6)
    box(ax, 5.3, 0.6, 2.3, 0.8, "dropping\ntiến 10 cm, quay, lật khay", size=8.6, fc=HI, ec=BLUE)
    box(ax, 2.75, 0.6, 2.3, 0.8, "free\nđổ xong", size=8.6)
    box(ax, 0.2, 0.6, 2.3, 0.8, "to_home\nhết việc: về dock", size=8.6)
    arrow(ax, (9.0, 2.5), (9.0, 1.4), "nhận kiện:\nbiết lỗ đích", lx=0.75, ly=-0.25)
    arrow(ax, (7.85, 1.0), (7.6, 1.0))
    arrow(ax, (5.3, 1.0), (5.05, 1.0))
    arrow(ax, (2.75, 1.0), (2.5, 1.0))
    ax.text(2.62, 0.45, "không dãy nào cần", ha="center", va="top", fontsize=8, color=GREY)
    arrow(ax, (1.35, 1.4), (1.35, 2.5))
    arrow(ax, (3.9, 1.4), (6.0, 2.5), "có dãy có đơn: giao việc ngay", lx=-0.2, ly=0.05)
    save(fig, "6_1_vong_doi.png")


def ba_tang():
    """Hình 6.2: các tầng điều phối và file code tương ứng."""
    fig, ax = canvas(10, 5.2)
    rows = [("Đơn hàng + cấp kiện lên băng", "sim/orders.py, Feeder (sim/dispatch.py)"),
            ("Giao việc theo đơn", "Dispatcher.assign()"),
            ("Tầng 2: Windowed Cooperative A*", "Traffic.plan()  ← dùng Tầng 1: Rules.allowed()"),
            ("Tầng 3: khoá ô + gỡ kẹt", "Traffic.advance(), Dispatcher.resolve()"),
            ("Điều khiển 1 robot", "controller/agv.py: goto / face / tilt / level"),
            ("Mô phỏng vật lý (MuJoCo) / robot thật", "băng tải, trạm nhận hàng: sim/conveyor.py, sim/station.py")]
    for k, (a, b) in enumerate(rows):
        y = 4.45 - k * 0.85
        box(ax, 0.2, y, 4.0, 0.6, a, bold=True, size=9.2, fc=HI if "Tầng" in a else FILL, ec=BLUE if "Tầng" in a else GREY)
        ax.text(4.45, y + 0.3, b, va="center", fontsize=8.8, color=INK)
        if k < len(rows) - 1:
            arrow(ax, (2.2, y), (2.2, y - 0.25))
    save(fig, "6_2_cac_tang.png")


if __name__ == "__main__":
    nguon()
    dieu_khien()
    vong_doi()
    ba_tang()
    print("Xong:", OUT)
