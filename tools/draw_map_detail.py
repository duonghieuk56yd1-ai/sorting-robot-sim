#!/usr/bin/env python3
"""Bản đồ cho báo cáo: 1 ảnh tổng thể chữ to + các ảnh phóng to giải thích robot đi thế nào.

Mũi tên trong ô lấy thẳng từ luật một chiều của bộ điều phối (sim/traffic.py: Rules.allowed), nên ảnh luôn khớp code.
Ảnh ra media/images/map/:
  tong_the.png       toàn kho, các khu, khung A/B/C chỉ chỗ phóng to
  a_cot_lo.png       1 cột lỗ thả + trục chính: làn vào, làn ra, ô dừng đổ, đường đi mẫu
  b_nhan_hang.png    khu nhận hàng: băng tải, máng, ô nhận hàng, chỗ chờ, hành lang, lối ra
  c_khu_sac.png      khu sạc: lối vào, lối ra, ô sạc có dock
  o_luoi.png         1 ô lưới: mã QR, robot trong ô, khoảng hở, robot đứng đổ hàng cạnh lỗ
Chạy:  python3 tools/draw_map_detail.py
"""
import json
import sys
from collections import deque
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, Patch, Polygon, Rectangle

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from sim.grid import GridMap  # noqa: E402
from sim.traffic import Rules  # noqa: E402

OUT = ROOT / "media/images/map"
FILL = {"T": "#FFFFFF", "L": "#EBA8A6", "C": "#EBA8A6", "I": "#FFE9A8", "H": "#9E1218", "V": "#FFFFFF", "#": "#D5D5D8"}
INK, RED, BLUE, GREEN = "#2A2A2E", "#9E1218", "#1F73D9", "#1E8E3E"
DIRS = ((1, 0), (-1, 0), (0, 1), (0, -1))

gm = json.loads((ROOT / "maps/grid_map.json").read_text(encoding="utf-8"))
G = GridMap(gm)
R = Rules(gm, G)
C = gm["cell"]


def legal_path(a, b):
    """Đường ngắn nhất theo luật một chiều (bỏ qua hướng robot), để vẽ đường đi mẫu."""
    prev, q = {a: None}, deque([a])
    while q:
        cur = q.popleft()
        if cur == b:
            break
        for di, dj in DIRS:
            nb = (cur[0] + di, cur[1] + dj)
            if nb not in prev and R.allowed(cur, nb) and (G.kind(*nb) != "I" or nb == b):
                prev[nb] = cur
                q.append(nb)
    out, c = [], b
    while c is not None:
        out.append(c)
        c = prev[c]
    return out[::-1]


def draw_cells(ax, i0, i1, j0, j1, arrows=True, qr=True, labels=True):
    for j in range(j0, j1 + 1):
        for i in range(i0, i1 + 1):
            t = G.kind(i, j)
            ax.add_patch(Rectangle((i, j), 1, 1, fc=FILL[t], ec="#BDBDC2", lw=0.8, hatch="///" if t == "V" else None))
            if t == "H":
                ax.add_patch(Rectangle((i + 0.12, j + 0.12), 0.76, 0.76, fc=INK, lw=0))
            if qr and G.drivable(i, j):                # mã QR ở tâm mỗi ô robot đi được
                ax.add_patch(Rectangle((i + 0.43, j + 0.43), 0.14, 0.14, fc=INK, lw=0))
                ax.add_patch(Rectangle((i + 0.47, j + 0.47), 0.06, 0.06, fc="white", lw=0))
            if arrows and G.drivable(i, j):            # hướng được phép đi sang ô bên cạnh
                for di, dj in DIRS:
                    if R.allowed((i, j), (i + di, j + dj)):
                        ax.annotate("", (i + 0.5 + di * 0.42, j + 0.5 + dj * 0.42), (i + 0.5 + di * 0.16, j + 0.5 + dj * 0.16),
                                    arrowprops=dict(arrowstyle="-|>", color="#6B6B70", lw=1.0, mutation_scale=9))
    if labels:
        for h in gm["holes"]:
            i, j = h["cell"]
            if i0 <= i <= i1 and j0 <= j <= j1:
                ax.text(i + 0.5, j + 0.5, h["id"], ha="center", va="center", fontsize=7, color="white", weight="bold")
        for ch in gm["chargers"]:
            i, j = ch["cell"]
            if i0 <= i <= i1 and j0 <= j <= j1:
                ax.text(i + 0.5, j + 0.78, ch["id"], ha="center", va="center", fontsize=8, color=RED, weight="bold")
                dx = 0.9 if ch["dock_faces"] == "W" else 0.0     # dock ở cạnh ngoài ô sạc
                ax.add_patch(Rectangle((i + dx, j + 0.25), 0.1, 0.5, fc=INK, lw=0))


def route(ax, cells, color, label=None, z=5):
    xs = [c[0] + 0.5 for c in cells]
    ys = [c[1] + 0.5 for c in cells]
    ax.plot(xs, ys, color=color, lw=4, alpha=0.85, solid_capstyle="round", zorder=z, label=label)
    ax.annotate("", (xs[-1], ys[-1]), (xs[-2], ys[-2]),
                arrowprops=dict(arrowstyle="-|>", color=color, lw=4, mutation_scale=26), zorder=z)


def callout(ax, xy, text, txy, color=INK, ha="left"):
    ax.annotate(text, xy=xy, xytext=txy, fontsize=12, color=color, weight="bold", ha=ha, va="center",
                bbox=dict(boxstyle="round,pad=0.35", fc="white", ec=color, lw=1.3),
                arrowprops=dict(arrowstyle="-|>", color=color, lw=1.5), zorder=10)


def finish(fig, ax, name, title, xlim, ylim):
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.set_title(title, fontsize=17, weight="bold", color=INK, pad=12)
    fig.savefig(OUT / name, bbox_inches="tight", dpi=130)
    plt.close(fig)


def overview():
    fig, ax = plt.subplots(figsize=(22, 11.5))
    draw_cells(ax, 0, G.nx - 1, 0, G.ny - 1, arrows=False, qr=False, labels=False)
    bl = gm["conveyor"]["length"] / C
    for p in gm["pickups"]:
        i, j = p["cell"]
        ax.add_patch(Rectangle((i + 0.12, j + 1.03), 0.76, bl, fc=INK, ec=RED, lw=0.8))
    for sp in gm["spawns"]:
        i, j = sp["cell"]
        ax.add_patch(Rectangle((i + 0.2, j + 0.2), 0.6, 0.6, fc=BLUE, lw=0))
    for col in gm["columns"]:
        i, j = col["label"]
        ax.text(i + 0.5, j + 0.5, col["id"], ha="center", va="center", fontsize=11, weight="bold", color=INK)
    big = dict(fontsize=17, weight="bold", ha="center", va="center")
    ax.text(29, 12.9, "TRỤC CHÍNH (6 hàng)", color=INK, **big)
    ax.annotate("", (40, 14.5), (18, 14.5), arrowprops=dict(arrowstyle="-|>", color=GREEN, lw=4, mutation_scale=30))
    ax.annotate("", (18, 11.3), (40, 11.3), arrowprops=dict(arrowstyle="-|>", color=GREEN, lw=4, mutation_scale=30))
    ax.text(41, 14.5, "3 hàng trên: sang Đông", color=GREEN, fontsize=13, weight="bold", va="center")
    ax.text(17, 11.3, "3 hàng dưới: sang Tây", color=GREEN, fontsize=13, weight="bold", va="center", ha="right")
    ax.text(28.5, G.ny + bl + 0.9, "KHU NHẬN HÀNG: 15 băng tải", color=RED, **big)
    ax.text(59, 27, "KHU SẠC\n40 dock", color=RED, **big)
    ax.text(28.5, -1.6, "14 cột lỗ thả (8 Nam, 6 Bắc) – 224 lỗ, mỗi lỗ 1 địa chỉ, bao hứng dưới sàn", color=INK, **big)
    for (i0, j0, i1, j1), name in (((0, 0, 9, 16), "A"), ((19, 10, 38, 29.2), "B"), ((52, 0, 62, 26), "C")):
        ax.add_patch(Rectangle((i0, j0), i1 - i0, j1 - j0, fc="none", ec=BLUE, lw=3, ls="--", zorder=6))
        ax.text(i0 + 0.3, j1 - 0.3, name, fontsize=24, weight="bold", color=BLUE, va="top", zorder=7,
                bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=BLUE))
    handles = [Patch(fc=FILL["T"], ec="#999", label="Trục chính"), Patch(fc=FILL["L"], ec="#999", label="Làn / ô sạc"),
               Patch(fc=FILL["I"], ec="#999", label="Ô nhận hàng (dưới máng)"), Patch(fc=FILL["H"], label="Lỗ thả"),
               Patch(fc="white", ec="#999", hatch="///", label="Khe lấy bao (không sàn)"), Patch(fc=FILL["#"], label="Không có sàn"),
               Patch(fc=BLUE, label="40 robot ở dock lúc bắt đầu"), Patch(fc="none", ec=BLUE, ls="--", label="A, B, C: xem ảnh phóng to")]
    ax.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, -0.04), ncol=4, fontsize=13, frameon=False)
    finish(fig, ax, "tong_the.png", f"Mặt bằng kho: lưới {G.nx} × {G.ny} ô, mỗi ô 0.8 m ({G.nx * C:.1f} × {G.ny * C:.1f} m)",
           (-0.5, G.nx + 0.5), (-2.6, G.ny + bl + 1.8))


def zoom_column():
    fig, ax = plt.subplots(figsize=(13, 15))
    draw_cells(ax, 0, 9, 0, 16)
    start, drop, back = (9, 11), (2, 5), (6, 14)
    go = legal_path(start, drop)
    route(ax, go, BLUE)
    route(ax, legal_path(drop, back), GREEN)
    ax.add_patch(Rectangle((drop[0] + 0.22, drop[1] + 0.2), 0.56, 0.6, fc=BLUE, ec="white", lw=2, zorder=8))
    ax.annotate("", (drop[0] - 0.1, drop[1] + 0.5), (drop[0] + 0.5, drop[1] + 0.5),
                arrowprops=dict(arrowstyle="-|>", color="#F2B705", lw=4, mutation_scale=28), zorder=9)
    callout(ax, (3.5, 8.0), "Làn vào: chỉ đi xuống", (11.2, 8.6), BLUE)
    callout(ax, (4.5, 3.0), "Làn ra: chỉ đi lên", (11.2, 3.0), GREEN)
    callout(ax, (2.5, 2.5), "Ô dừng đổ: chỉ rẽ ngang vào,\nkhông đi dọc", (11.2, 1.0))
    callout(ax, (1.5, 5.5), "Robot quay cho lỗ ở bên phải,\nlật khay, kiện rơi xuống bao", (11.2, 5.6), "#B8860B")
    callout(ax, (7.5, 4.5), "Khe lấy bao: không có sàn,\nngười đi dưới thay bao", (11.2, 6.9))
    callout(ax, (8.5, 12.5), "Trục chính: hàng dưới sang Tây,\nhàng trên sang Đông, đổi hàng tự do", (11.2, 12.2), GREEN)
    callout(ax, (5.5, 10.5), "Mã QR ở tâm mỗi ô:\nrobot đọc khi đi qua để biết vị trí", (11.2, 15.3))
    ax.legend(handles=[Patch(fc=BLUE, label="Đi vào đổ hàng"), Patch(fc=GREEN, label="Đổ xong đi ra")],
              loc="lower left", fontsize=13, bbox_to_anchor=(0.0, -0.06), ncol=2, frameon=False)
    finish(fig, ax, "a_cot_lo.png", "A – Một cột lỗ thả (C01): làn 4 ô, 16 lỗ hai bên", (-0.2, 19.5), (-0.3, 17.2))


def zoom_pickup():
    fig, ax = plt.subplots(figsize=(18, 13))
    i0, i1, j0, j1 = 19, 37, 10, 25
    draw_cells(ax, i0, i1, j0, j1)
    bl = gm["conveyor"]["length"] / C
    for p in gm["pickups"]:
        i, j = p["cell"]
        ax.add_patch(Rectangle((i + 0.12, j + 1.6), 0.76, bl, fc=INK, ec=RED, lw=1))
        ax.add_patch(Polygon([(i + 0.15, j + 1.6), (i + 0.85, j + 1.6), (i + 0.8, j + 0.75), (i + 0.2, j + 0.75)],
                             fc="#7A7A80", ec=INK, lw=1, alpha=0.85))         # máng dốc chìa vào trên ô nhận hàng
        ax.plot([i + 0.2, i + 0.8], [j + 0.75, j + 0.75], color=RED, lw=3)      # cửa treo cuối máng
        ax.add_patch(Rectangle((i + 0.3, j + 2.4), 0.4, 0.4, fc="#C8A165", ec="#7A5A2A"))   # kiện trên băng
        ax.text(i + 0.5, j + 1.6 + bl - 0.4, p["conveyor"], ha="center", fontsize=8, color="white", weight="bold")
        ax.text(i + 0.5, j + 0.3, p["id"], ha="center", va="center", fontsize=8, color=RED, weight="bold")
    a, b = (19, 13), (23, 25)                            # ví dụ: dãy N03 (dãy đi lên, có chỗ chờ)
    route(ax, legal_path(a, b), BLUE)
    route(ax, legal_path(b, (19, 12))[:], GREEN)            # lùi ra, sang N04 (dãy đi xuống), về trục chính
    ax.add_patch(Rectangle((23.22, 23.2), 0.56, 0.6, fc="#888", ec="white", lw=2, zorder=8))
    callout(ax, (24.5, 27.5), "Băng tải ngoài mép sàn (cao 0.9 m),\nkiện chạy về phía sàn", (38.3, 28.3), INK)
    callout(ax, (25.5, 26.0), "Máng dốc + cửa treo + cảm biến quang:\nmỗi máng giữ đúng 1 kiện", (38.3, 26.2), RED)
    callout(ax, (23.5, 25.3), "Ô nhận hàng N: robot vào\nđứng dưới máng, nhận kiện,\nrồi LÙI ra", (38.3, 23.6), "#B8860B")
    callout(ax, (23.5, 23.5), "Chỗ chờ (chỉ dãy đi lên):\nrobot sau đứng đợi", (38.3, 21.4), INK)
    callout(ax, (30.5, 24.5), "Hành lang ngang: robot có kiện lùi ra,\nđi ngang 1 ô sang dãy đi xuống bên cạnh", (38.3, 19.6), INK)
    callout(ax, (24.5, 19.5), "N02, N04, …, N14 (7 dãy):\nchỉ đi xuống trục chính", (38.3, 17.3), GREEN)
    callout(ax, (29.5, 18.5), "N01, N03, …, N15 (8 dãy): chỉ đi lên", (38.3, 15.4), BLUE)
    ax.legend(handles=[Patch(fc=BLUE, label="Tới nhận hàng"), Patch(fc=GREEN, label="Có kiện, đi ra trục chính")],
              loc="lower left", fontsize=13, bbox_to_anchor=(0.0, -0.05), ncol=2, frameon=False)
    finish(fig, ax, "b_nhan_hang.png", "B – Khu nhận hàng: 15 băng tải, mỗi băng một ô nhận hàng",
           (i0 - 0.2, 47.5), (j0 - 0.3, j1 + 1.6 + bl + 0.3))


def zoom_depot():
    fig, ax = plt.subplots(figsize=(13, 15))
    i0, i1, j0, j1 = 52, 61, 4, 21
    draw_cells(ax, i0, i1, j0, j1)
    route(ax, legal_path((52, 14), (57, 19)), BLUE)
    route(ax, legal_path((57, 19), (59, 15)), GREEN)
    for sp in gm["spawns"]:
        i, j = sp["cell"]
        if j0 <= j <= j1 and sp["at"] != "K13":           # K13 để trống: đích của đường đi mẫu
            ax.add_patch(Rectangle((i + 0.25, j + 0.15), 0.5, 0.45, fc=BLUE, ec="white", lw=1.5, zorder=8, alpha=0.9))
    callout(ax, (57.6, 18.2), "Ô sạc K: dock ở cạnh ngoài,\nrobot chạy thẳng vào cho\ntiếp điểm chạm dock", (62.5, 20.5), RED)
    callout(ax, (58.5, 18.5), "Lối giữa thứ nhất: chỉ đi xa trục chính", (62.5, 17.2), BLUE)
    callout(ax, (59.5, 17.5), "Lối giữa thứ hai: chỉ đi về trục chính", (62.5, 15.6), GREEN)
    callout(ax, (55.5, 12.5), "Trục chính xuyên qua khu sạc", (62.5, 12.5), INK)
    callout(ax, (58.5, 7.5), "Phía Nam giống hệt, đối xứng", (62.5, 8.0), INK)
    ax.legend(handles=[Patch(fc=BLUE, label="Về dock sạc"), Patch(fc=GREEN, label="Rời dock (lùi ra rồi đi)")],
              loc="lower left", fontsize=13, bbox_to_anchor=(0.0, -0.05), ncol=2, frameon=False)
    finish(fig, ax, "c_khu_sac.png", "C – Khu sạc: 4 hàng (sạc / lối vào / lối ra / sạc)", (i0 - 0.2, 74), (j0 - 0.3, j1 + 1.3))


def cell_detail():
    """1 ô lưới thật kích thước (mm): mã QR, robot đứng giữa ô, robot đổ hàng ở ô cạnh lỗ."""
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(17, 8.5), gridspec_kw={"width_ratios": [1, 1.6]})
    for ax in (a1, a2):
        ax.set_aspect("equal")
        ax.axis("off")
    # trái: 1 ô, robot ở tâm
    a1.add_patch(Rectangle((0, 0), 800, 800, fc=FILL["T"], ec="#888", lw=2))
    a1.add_patch(Rectangle((150, 180), 500, 440, fc="none", ec=BLUE, lw=3, ls="--"))
    a1.add_patch(Rectangle((360, 360), 80, 80, fc=INK))
    a1.add_patch(Rectangle((385, 385), 30, 30, fc="white"))
    a1.text(400, 650, "đường bao robot 500 × 440", ha="center", fontsize=13, color=BLUE, weight="bold")
    a1.text(400, 330, "mã QR 80 mm\n(vị trí + hướng ô)", ha="center", va="top", fontsize=12, weight="bold")
    for y, txt in ((-60, "800"),):
        a1.annotate("", (0, y + 20), (800, y + 20), arrowprops=dict(arrowstyle="<->", color="#555"))
        a1.text(400, y - 10, txt, ha="center", va="top", fontsize=12, color="#555")
    a1.annotate("", (0, 400), (150, 400), arrowprops=dict(arrowstyle="<->", color=RED))
    a1.text(75, 420, "150", ha="center", fontsize=12, color=RED, weight="bold")
    a1.annotate("", (650, 400), (800, 400), arrowprops=dict(arrowstyle="<->", color=RED))
    a1.text(725, 420, "150", ha="center", fontsize=12, color=RED, weight="bold")
    a1.text(400, 880, "2 robot ở 2 ô cạnh nhau còn cách nhau ≥ 300 mm", ha="center", fontsize=12, color=RED)
    a1.set_xlim(-30, 830)
    a1.set_ylim(-140, 930)
    a1.set_title("Một ô lưới (mm)", fontsize=16, weight="bold")
    # phải: hàng ô ngang qua làn C01: lỗ | ô dừng đổ (robot) | làn vào | làn ra | ô dừng đổ | lỗ
    kinds = ["H", "L", "L", "L", "L", "H"]
    names = ["lỗ thả", "ô dừng đổ", "làn vào", "làn ra", "ô dừng đổ", "lỗ thả"]
    for k, (t, n) in enumerate(zip(kinds, names)):
        x = k * 800
        a2.add_patch(Rectangle((x, 0), 800, 800, fc=FILL[t] if t != "H" else "#B9B9BE", ec="#888", lw=1.5))
        if t == "H":
            a2.add_patch(Rectangle((x + 100, 100), 600, 600, fc=INK, ec=RED, lw=4))
            a2.text(x + 400, 400, "lỗ 600 × 600\nbao ở dưới", ha="center", va="center", color="white", fontsize=9)
        else:
            a2.add_patch(Rectangle((x + 360, 360), 80, 80, fc=INK))
        a2.text(x + 400, 850, n, ha="center", fontsize=13, weight="bold")
    # robot đứng ở ô dừng đổ bên trái, quay mặt về Nam (xuống) để lỗ phía Tây nằm bên phải robot
    rx, ry = 800 + 180, 150
    a2.add_patch(Rectangle((rx, ry), 440, 500, fc=BLUE, ec="white", lw=2, alpha=0.9))
    a2.add_patch(Rectangle((rx - 40, ry - 10), 520, 520, fc="none", ec="white", lw=2, ls=":"))
    a2.annotate("", (rx + 220, ry - 70), (rx + 220, ry + 120), arrowprops=dict(arrowstyle="-|>", color="white", lw=3, mutation_scale=22))
    a2.text(rx + 220, ry + 330, "robot", ha="center", va="center", color="white", fontsize=11, weight="bold")
    a2.annotate("", (650, 400), (rx - 30, 400), arrowprops=dict(arrowstyle="-|>", color="#F2B705", lw=5, mutation_scale=30))
    a2.text(820, -60, "khay lật sang phải 40°: kiện trượt qua mép khay, rơi vào lỗ", ha="left", va="top", fontsize=13,
            color="#B8860B", weight="bold")
    a2.text(2400, -200, "Robot chỉ đổ được về bên phải, nên trước khi đổ phải quay tại chỗ cho lỗ nằm bên phải.\n"
            "Ở đây lỗ phía Tây nên robot quay mặt xuống Nam (mũi tên trắng là hướng đầu xe).",
            ha="center", va="top", fontsize=12, color=INK)
    a2.set_xlim(-30, 4830)
    a2.set_ylim(-330, 930)
    a2.set_title("Robot đứng đổ hàng ở ô cạnh lỗ (cắt ngang 1 làn)", fontsize=16, weight="bold")
    fig.tight_layout()
    fig.savefig(OUT / "o_luoi.png", bbox_inches="tight", dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    overview()
    zoom_column()
    zoom_pickup()
    zoom_depot()
    cell_detail()
    print(f"Ảnh: {OUT}/ (tong_the, a_cot_lo, b_nhan_hang, c_khu_sac, o_luoi)")
