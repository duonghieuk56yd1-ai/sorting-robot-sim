#!/usr/bin/env python3
"""Vẽ bản đồ lưới 2D từ maps/grid_map.json ra media/images/map_2d.png (dùng cho slide).

Chạy:  python3 tools/draw_map.py
"""
import json
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Patch, Rectangle

ROOT = Path(__file__).resolve().parents[1]

COLORS = {"#": "#FFFFFF", "T": "#F5F5F5", "I": "#F5F5F5", "L": "#EBA8A6", "C": "#EBA8A6",
          "H": "#9E1218", "V": "#FFFFFF"}
NAMES = {"T": "Trục chính", "L": "Làn (K: ô sạc có dock)", "I": "Ô nhận hàng (N) dưới máng",
         "H": "Lỗ thả hàng", "V": "Khe hở lấy bao (không sàn)", "#": "Không có sàn"}
MARKS = {"C": "K", "I": "N"}


def main():
    gm = json.loads((ROOT / "maps/grid_map.json").read_text(encoding="utf-8"))
    nx, ny, c = gm["nx"], gm["ny"], gm["cell"]
    fig, ax = plt.subplots(figsize=(nx * 0.42, (ny + 4.3) * 0.42 + 1.2), dpi=150)
    for j, row in enumerate(gm["grid"]):
        for i, t in enumerate(row):
            ax.add_patch(Rectangle((i, j), 1, 1, facecolor=COLORS[t], edgecolor="#C9C2C2" if t in "V#" else "white", linewidth=0.6 if t != "#" else 0,
                                   hatch="///" if t == "V" else None))
            if t == "H":
                ax.add_patch(Rectangle((i + 0.15, j + 0.15), 0.7, 0.7, facecolor="#2A2A2E", linewidth=0))
            elif t in MARKS:                           # ô cùng màu nền nhưng có chức năng riêng
                ax.text(i + 0.5, j + 0.5, MARKS[t], ha="center", va="center", fontsize=7, color="#B71C1C", weight="bold")

    for col in gm["columns"]:                          # tên cột ở đầu làn
        i, j = col["label"]
        ax.text(i + 0.5, j + 0.5, col["id"], ha="center", va="center", fontsize=6.5, weight="bold", color="#2A2A2E")
    bl = gm["conveyor"]["length"] / c                  # băng tải riêng cho từng dãy, ngoài mép sàn phía Bắc
    for p in gm["pickups"]:
        i, j = p["cell"]
        ax.add_patch(Rectangle((i + 0.12, j + 1.03), 0.76, bl, facecolor="#2A2A2E", edgecolor="#B71C1C", linewidth=0.8))
        ax.text(i + 0.5, j + 1.03 + bl / 2, "↓", ha="center", va="center", fontsize=9, color="white")
    ia, ib = gm["pickups"][0]["cell"][0], gm["pickups"][-1]["cell"][0]
    ax.text(ib + 1.3, ny + bl / 2, f"{len(gm['pickups'])} băng tải,\nhàng chạy vào sàn", ha="left", va="center", fontsize=8)
    for sp in gm.get("spawns", []):                    # vị trí xuất hiện của robot
        i, j = sp["cell"]
        ax.add_patch(Circle((i + 0.5, j + 0.5), 0.33, facecolor="#2A2A2E", edgecolor="white", linewidth=0.6, zorder=3))
        ax.text(i + 0.5, j + 0.5, sp["robot"][1:], ha="center", va="center", fontsize=5, color="white", zorder=4)
    i0, i1 = gm["depot"]["cols"]
    ax.text((i0 + i1 + 1) / 2, ny + 0.5, "KHU SẠC", ha="center", va="center", fontsize=8, weight="bold", color="#B71C1C")
    for h in (gm["holes"][0], gm["holes"][-1]):        # đánh dấu vài lỗ để thấy cách đánh số
        i, j = h["cell"]
        ax.text(i + 0.5, j + 0.5, h["id"][1:], ha="center", va="center", fontsize=5, color="white")

    ax.set_xlim(0, nx)
    ax.set_ylim(0, ny + gm["conveyor"]["length"] / c + 0.3)
    ax.set_aspect("equal")
    ax.set_xticks(range(0, nx + 1, 5))
    ax.set_yticks(range(0, ny + 1, 5))
    ax.tick_params(labelsize=7)
    ax.set_xlabel(f"i (ô, mỗi ô {c} m) → Đông", fontsize=8)
    ax.set_ylabel("j (ô) → Bắc", fontsize=8)
    n_h, n_c = len(gm["holes"]), len(gm["columns"])
    ax.set_title(f"Bản đồ lưới {nx} × {ny} ô ({nx * c:.1f} × {ny * c:.1f} m): "
                 f"{n_c} cột, {n_h} lỗ thả, {len(gm['pickups'])} băng tải nhận hàng, {len(gm['chargers'])} ô sạc có dock, {len(gm.get('spawns', []))} robot", fontsize=10)
    handles = [Patch(facecolor=COLORS[k], edgecolor="#9AA5B1", hatch="///" if k == "V" else None, label=v) for k, v in NAMES.items()]
    handles.append(Line2D([], [], marker="o", linestyle="", markerfacecolor="#2A2A2E", markeredgecolor="white",
                          markersize=8, label=f"Robot lúc xuất hiện ({len(gm.get('spawns', []))} robot)"))
    ax.legend(handles=handles,
              loc="upper center", bbox_to_anchor=(0.5, -0.07), ncol=4, fontsize=7, frameon=False)
    fig.tight_layout()
    out = ROOT / "media/images/map_2d.png"
    fig.savefig(out, bbox_inches="tight")
    print(out)


if __name__ == "__main__":
    main()
