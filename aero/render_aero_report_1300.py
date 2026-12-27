#!/usr/bin/env python3
"""
Generate High-Resolution 2-Page 1.3m (1300 mm) Wingspan Aerodynamic, Efficiency & Optimization Report
comparing 1.0m Optimized vs 1.3m Span-Extended (AR=6.51) vs 1.3m Uniformly Scaled (1:7.75, 90mm EDF).
"""

import json
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.gridspec import GridSpec
from reportlab.lib.pagesizes import A4, landscape
from reportlab.pdfgen import canvas as rl_canvas

OUT_DIR = "/home/antigravity/mig15_rc_model"
FONT_REG = FontProperties(fname="/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
FONT_BOLD = FontProperties(fname="/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc")
plt.rcParams["axes.unicode_minus"] = False

with open(os.path.join(OUT_DIR, "aero_results_1300.json"), "r", encoding="utf-8") as f:
    D13 = json.load(f)
with open(os.path.join(OUT_DIR, "aero_results.json"), "r", encoding="utf-8") as f:
    D10 = json.load(f)

SB = D13["stretch_base"]
SO = D13["stretch_opt"]
KB = D13["scale_base"]
KO = D13["scale_opt"]
O10 = D10["optimized"]

C_STR_O = "#10B981"   # Emerald: 1.3m Span-Extended Optimized
C_STR_B = "#F59E0B"   # Amber: 1.3m Span-Extended Baseline
C_SCL_O = "#2563EB"   # Royal Blue: 1.3m Scaled Optimized
C_SCL_B = "#EF4444"   # Red: 1.3m Scaled Baseline
C_10_O  = "#64748B"   # Slate: 1.0m Optimized reference
C_DARK  = "#0F172A"
C_MUTED = "#475569"
C_GRID  = "#CBD5E1"


def style_ax(ax, title, xlabel, ylabel):
    ax.set_facecolor("#FFFFFF")
    ax.grid(True, linestyle="--", linewidth=0.6, color=C_GRID, alpha=0.8)
    ax.set_title(title, fontproperties=FONT_BOLD, fontsize=10.8, color=C_DARK, pad=7)
    ax.set_xlabel(xlabel, fontproperties=FONT_REG, fontsize=8.8, color=C_MUTED)
    ax.set_ylabel(ylabel, fontproperties=FONT_REG, fontsize=8.8, color=C_MUTED)
    ax.tick_params(labelsize=8.2, colors="#334155")
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    for sp in ("left", "bottom"):
        ax.spines[sp].set_color("#94A3B8")


def add_header(fig, title, subtitle, page_str):
    banner = fig.add_axes([0.0, 0.925, 1.0, 0.075])
    banner.set_facecolor("#0F172A")
    banner.set_xticks([]); banner.set_yticks([])
    for sp in banner.spines.values():
        sp.set_visible(False)
    banner.axhline(0.0, color="#06B6D4", linewidth=4.5)  # Distinct Cyan stripe for 1.3m Edition!
    banner.text(0.02, 0.62, title, fontproperties=FONT_BOLD, fontsize=14.2, color="#FFFFFF", va="center")
    banner.text(0.02, 0.24, subtitle, fontproperties=FONT_REG, fontsize=9.0, color="#CBD5E1", va="center")
    banner.text(0.98, 0.50, page_str, fontproperties=FONT_BOLD, fontsize=9.8, color="#22D3EE", va="center", ha="right",
                bbox=dict(boxstyle="round,pad=0.35", facecolor="#1E293B", edgecolor="#06B6D4", linewidth=1.0))


def make_page1():
    fig = plt.figure(figsize=(14.0, 9.9), dpi=180, facecolor="#F8FAFC")
    add_header(
        fig,
        "MiG-15bis 1.3 米翼展 (1300 mm) 气动与效率仿真报告 — 两种 1.3m 构型对比",
        "1.3m Span-Extended High-AR (AR=6.51, 70mm EDF, 1.65kg) vs 1.3m Uniformly Scaled (1:7.75, 90mm EDF, 2.80kg) vs 1.0m Ref",
        "1.3M PAGE 1 / 2"
    )
    gs = GridSpec(2, 3, left=0.055, right=0.975, top=0.885, bottom=0.072, wspace=0.25, hspace=0.34)

    # 1. L/D - alpha Polar (3-way comparison!)
    ax1 = fig.add_subplot(gs[0, 0])
    a = [x["alpha_deg"] for x in SO["polars"]["V28_clean"]]
    ax1.plot(a, [x["LD"] for x in SO["polars"]["V28_clean"]], color=C_STR_O, lw=2.5, marker="s", ms=3.8,
             label=f"1.3m 加长翼优化 (AR=6.51, L/D={SO['kpis']['LD_max_untrimmed']})")
    ax1.plot(a, [x["LD"] for x in KO["polars"]["V28_clean"]], color=C_SCL_O, lw=2.3, marker="o", ms=3.8,
             label=f"1.3m 等比放大优化 (AR=5.05, L/D={KO['kpis']['LD_max_untrimmed']})")
    ax1.plot(a, [x["LD"] for x in O10["polars"]["V28_clean"]], color=C_10_O, lw=1.8, ls="--",
             label=f"原 1.0m 优化参考 (AR=5.05, L/D={O10['kpis']['LD_max_cruise']})")
    ax1.axhline(0, color="#94A3B8", lw=0.8)
    style_ax(ax1, "升阻比极曲线 L/D - α（翼展拉长增效显著）", "迎角 α (deg)", "升阻比 L/D")
    ax1.legend(prop=FONT_REG, fontsize=7.2, loc="lower right", frameon=True, framealpha=0.94)

    # 2. Trimmed L/D vs Airspeed V (Best Glide Speed & AoA!)
    ax2 = fig.add_subplot(gs[0, 1])
    for cfg, col, mk, lbl in [
        (SO, C_STR_O, "s", "1.3m 加长翼优化 (峰 10.72 @ 12.5m/s)"),
        (KO, C_SCL_O, "o", "1.3m 等比放大优化 (峰 9.64 @ 14.5m/s)"),
        (SB, C_STR_B, "^", "1.3m 加长翼基准 (峰 8.18 @ 12.0m/s)"),
    ]:
        ec = cfg["eff_curve"]
        ax2.plot([r["V"] for r in ec], [r["LD"] for r in ec], color=col, lw=2.2, marker=mk, ms=3.0, markevery=2, label=lbl)
        bg = cfg["kpis"]["opt_best_glide"]
        ax2.scatter([bg["V"]], [bg["LD"]], color=col, s=55, zorder=5, edgecolor="#0F172A", lw=1.0)
    ax2.annotate("最佳滑翔: 12.5m/s, α=7.5°", xy=(12.5, 10.72), xytext=(17.0, 10.6),
                 fontproperties=FONT_BOLD, fontsize=7.6, color="#047857",
                 arrowprops=dict(arrowstyle="->", color=C_STR_O, lw=1.2))
    ax2.set_xlim(10, 32)
    style_ax(ax2, "1G 平飞配平升阻比 vs 速度（最佳滑翔甜点）", "飞行速度 V (m/s)", "配平升阻比 L/D")
    ax2.legend(prop=FONT_REG, fontsize=7.1, loc="lower left", frameon=True, framealpha=0.94)

    # 3. Electrical Energy per km (Wh/km) & Power vs Speed (Best Range & Endurance!)
    ax3 = fig.add_subplot(gs[0, 2])
    ec_so = SO["eff_curve"]
    ec_ko = KO["eff_curve"]
    ax3.plot([r["V"] for r in ec_so], [r["Wh_km"] for r in ec_so], color=C_STR_O, lw=2.4, marker="s", ms=3, markevery=2,
             label="1.3m 加长翼 70涵道 (最低 1.06 Wh/km @ 13.5m/s)")
    ax3.plot([r["V"] for r in ec_ko], [r["Wh_km"] for r in ec_ko], color=C_SCL_O, lw=2.3, marker="o", ms=3, markevery=2,
             label="1.3m 等比 90涵道 (最低 1.91 Wh/km @ 15.5m/s)")
    b1 = SO["kpis"]["opt_max_range_edf"]
    b2 = KO["kpis"]["opt_max_range_edf"]
    ax3.scatter([b1["V"], b2["V"]], [b1["Wh_km"], b2["Wh_km"]], color=["#059669", "#1D4ED8"], s=65, zorder=6, edgecolor="#0F172A")
    ax3.annotate(f"70涵道最远: {b1['V']}m/s, α={b1['alpha']}°", xy=(b1["V"], b1["Wh_km"]), xytext=(19.2, 0.92),
                 fontproperties=FONT_BOLD, fontsize=7.4, color="#047857",
                 arrowprops=dict(arrowstyle="->", color=C_STR_O, lw=1.2),
                 bbox=dict(boxstyle="round,pad=0.25", fc="#ECFDF5", ec=C_STR_O, alpha=0.96))
    ax3.annotate(f"90涵道最远: {b2['V']}m/s, α={b2['alpha']}°", xy=(b2["V"], b2["Wh_km"]), xytext=(12.2, 2.86),
                 fontproperties=FONT_BOLD, fontsize=7.4, color="#1D4ED8",
                 arrowprops=dict(arrowstyle="->", color=C_SCL_O, lw=1.2),
                 bbox=dict(boxstyle="round,pad=0.25", fc="#EFF6FF", ec=C_SCL_O, alpha=0.96))
    ax3.set_xlim(10, 32)
    ax3.set_ylim(0.75, 4.45)
    style_ax(ax3, "实飞涵道每公里耗电 Wh/km vs 速度（最佳航程点）", "飞行速度 V (m/s)", "单位航程电耗 (Wh/km)")
    ax3.legend(prop=FONT_REG, fontsize=7.0, loc="upper left", frameon=True, framealpha=0.94)

    # 4. AC / NP / CG vs Speed (Both 1.3m variants!)
    ax4 = fig.add_subplot(gs[1, 0])
    vs = [s["V_ms"] for s in SO["speed_table"]]
    ax4.plot(vs, [s["x_NP_mm"] for s in KO["speed_table"]], color=C_SCL_O, lw=2.3, marker="o", ms=4, label="1.3m 等比放大 NP (~627mm)")
    ax4.axhline(KO["kpis"]["cg_x_mm"], color=C_SCL_O, lw=1.6, ls="-.", label=f"等比放大黄金 CG ({KO['kpis']['cg_x_mm']}mm)")
    ax4.plot(vs, [s["x_NP_mm"] for s in SO["speed_table"]], color=C_STR_O, lw=2.3, marker="s", ms=4, label="1.3m 加长翼 NP (~529mm)")
    ax4.axhline(SO["kpis"]["cg_x_mm"], color=C_STR_O, lw=1.6, ls="-.", label=f"加长翼黄金 CG ({SO['kpis']['cg_x_mm']}mm)")
    ax4.axhline(484.9, color=C_10_O, lw=1.4, ls=":", label="原 1.0m 中性点 NP (485mm)")
    ax4.set_ylim(470, 645)
    style_ax(ax4, "1.3m 两种构型的中性点 NP 与黄金重心 CG", "飞行速度 V (m/s)", "距机头纵向坐标 X (mm)")
    ax4.legend(prop=FONT_REG, fontsize=7.0, loc="center right", frameon=True, framealpha=0.94)

    # 5. Maneuver G-Load Envelope
    ax5 = fig.add_subplot(gs[1, 1])
    ax5.plot(vs, [s["n_max_sust_G"] for s in SO["speed_table"]], color=C_STR_O, lw=2.4, marker="s", ms=4,
             label=f"1.3m 加长翼持续过载 (峰 {SO['kpis']['n_max_sust_G']} G)")
    ax5.plot(vs, [s["n_max_sust_G"] for s in KO["speed_table"]], color=C_SCL_O, lw=2.4, marker="o", ms=4,
             label=f"1.3m 等比90涵道持续过载 (峰 {KO['kpis']['n_max_sust_G']} G)")
    ax5.plot(vs, [s["n_max_sust_G"] for s in O10["speed_table"]], color=C_10_O, lw=1.6, ls="--",
             label="原 1.0m 优化版 (峰 7.89 G)")
    ax5.set_ylim(0, 12.2)
    style_ax(ax5, "机动持续盘旋过载包线 (G 值 vs 速度)", "飞行速度 V (m/s)", "持续可用过载 n (G)")
    ax5.legend(prop=FONT_REG, fontsize=7.2, loc="upper right", frameon=True, framealpha=0.94)

    # 6. Thrust vs Drag & Top Speed
    ax6 = fig.add_subplot(gs[1, 2])
    ax6.plot(vs, [s["thrust_max_N"] for s in KO["speed_table"]], color=C_SCL_O, lw=2.0, ls="--", label="90mm 涵道满推 (36N)")
    ax6.plot(vs, [s["drag_1g_N"] for s in KO["speed_table"]], color=C_SCL_O, lw=2.3, marker="o", ms=3.8,
             label=f"1.3m 等比阻力 (极速 {KO['kpis']['V_max_level_ms']} m/s)")
    ax6.plot(vs, [s["thrust_max_N"] for s in SO["speed_table"]], color=C_STR_O, lw=2.0, ls="--", label="70mm 涵道满推 (18.5N)")
    ax6.plot(vs, [s["drag_1g_N"] for s in SO["speed_table"]], color=C_STR_O, lw=2.3, marker="s", ms=3.8,
             label=f"1.3m 加长翼阻力 (极速 {SO['kpis']['V_max_level_ms']} m/s)")
    style_ax(ax6, "推力-阻力匹配与平飞极速 (70mm vs 90mm)", "飞行速度 V (m/s)", "力 (N)")
    ax6.legend(prop=FONT_REG, fontsize=7.0, loc="upper center", frameon=True, framealpha=0.94)

    out1 = os.path.join(OUT_DIR, "MiG15_1300mm_Aero_Page1_Comparison.png")
    fig.savefig(out1, dpi=180)
    plt.close(fig)
    print(f"Rendered: {out1}")
    return out1


def make_page2():
    fig = plt.figure(figsize=(14.0, 9.9), dpi=180, facecolor="#F8FAFC")
    add_header(
        fig,
        "MiG-15bis 1.3 米翼展 — 失速诊断、需用电功率曲线与专属改型建议",
        "Spanwise Stall Safety | Electrical Power Curve (Max Endurance) | Complete 1.0m vs 1.3m Engineering Summary",
        "1.3M PAGE 2 / 2"
    )
    gs = GridSpec(2, 2, left=0.065, right=0.975, top=0.885, bottom=0.065, wspace=0.22, hspace=0.33,
                  height_ratios=[1.02, 1.0])

    # 1. Spanwise Stall Margin (a=12 deg, V=18 m/s)
    ax1 = fig.add_subplot(gs[0, 0])
    for cfg, col, mk, lbl in [
        (SB, C_STR_B, "o", "1.3m 加长翼基准 (-1.5°扭转, 峰 78% 翼尖先失速!)"),
        (SO, C_STR_O, "s", "1.3m 加长翼优化 (-4.5°扭转+12%翼尖, 峰 50% 翼中)"),
        (KB, C_SCL_B, "^", "1.3m 等比放大基准 (-1.5°扭转, 峰 80% 翼尖先失速!)"),
        (KO, C_SCL_O, "D", "1.3m 等比放大优化 (-4.2°扭转+12%翼尖, 峰 54% 翼中)"),
    ]:
        st = [s for s in cfg["ha_strips"] if s["y_frac"] >= 0]
        ax1.plot([s["y_frac"] * 100 for s in st], [s["stall_ratio"] for s in st], color=col, lw=2.1, marker=mk, ms=3.8, label=lbl)
    ax1.axhline(1.0, color="#DC2626", lw=1.4, ls="--", label="局部失速红线 (Cl / Cl_max = 1.0)")
    ax1.axvspan(52, 95, color="#3B82F6", alpha=0.07)
    ax1.set_ylim(0.50, 1.25)
    style_ax(ax1, "1.3m 展向失速裕度诊断 (α=12°, V=18 m/s)", "半展长位置 y / (b/2) (%)", "局部失速比 Cl / Cl_max")
    ax1.legend(prop=FONT_REG, fontsize=7.1, loc="lower left", frameon=True, framealpha=0.94)

    # 2. Electrical Power Curve P_elec (W) vs Speed (Shows Max Endurance Sweet Spot!)
    ax2 = fig.add_subplot(gs[0, 1])
    for cfg, col, mk, lbl in [
        (SO, C_STR_O, "s", f"1.3m 加长翼优化 70涵道 (最低 {SO['kpis']['opt_max_endurance_edf']['P_elec_W']}W @ 11.0m/s)"),
        (SB, C_STR_B, "^", f"1.3m 加长翼基准 70涵道 (最低 {SB['kpis']['opt_max_endurance_edf']['P_elec_W']}W @ 12.0m/s)"),
        (KO, C_SCL_O, "o", f"1.3m 等比优化 90涵道 (最低 {KO['kpis']['opt_max_endurance_edf']['P_elec_W']}W @ 13.0m/s)"),
    ]:
        ec = cfg["eff_curve"]
        ax2.plot([r["V"] for r in ec], [r["P_elec_W"] for r in ec], color=col, lw=2.3, marker=mk, ms=3.2, markevery=2, label=lbl)
        me = cfg["kpis"]["opt_max_endurance_edf"]
        ax2.scatter([me["V"]], [me["P_elec_W"]], color=col, s=60, zorder=6, edgecolor="#0F172A")
    ax2.set_xlim(10, 30)
    ax2.set_ylim(25, 340)
    style_ax(ax2, "实飞平飞电功率 P_elec vs 速度（最长留空甜点）", "飞行速度 V (m/s)", "平飞需用电功率 (W)")
    ax2.legend(prop=FONT_REG, fontsize=7.2, loc="upper left", frameon=True, framealpha=0.94)

    # 3. Clean Quantitative Comparison Table Card (Bottom Left)
    ax3 = fig.add_subplot(gs[1, 0])
    ax3.set_facecolor("#FFFFFF")
    ax3.set_xticks([]); ax3.set_yticks([])
    for sp in ax3.spines.values():
        sp.set_edgecolor("#CBD5E1")
    ax3.text(0.025, 0.94, "核心气动与最佳效率参数总表（1.0m vs 1.3m 两种方案）",
             fontproperties=FONT_BOLD, fontsize=10.2, color=C_DARK, va="top")

    rows = [
        ["关键参数", "原 1.0m 优化", "1.3m 加长翼优化", "1.3m 等比放大优化"],
        ["翼展 / 展弦比 AR", "1008 mm / 5.05", "1300 mm / 6.51", "1300 mm / 5.05"],
        ["起飞重 / 推荐涵道", "1.50 kg / 70mm", "1.65 kg / 70mm", "2.80 kg / 90mm"],
        ["AC / 中性点 NP", "453 / 485 mm", "498 / 529 mm", "584 / 627 mm"],
        ["黄金重心 CG (11.5%SM)", "461 mm", "505 mm", "596 mm"],
        ["最佳滑翔 (L/D_max)", "13.5m/s, 8.1° (9.22)", "12.5m/s, 7.5° (10.72)", "14.5m/s, 7.6° (9.64)"],
        ["涵道最远航程 (最低Wh/km)", "15.0m/s, 6.0° (1.08)", "13.5m/s, 6.1° (1.06)", "15.5m/s, 6.4° (1.91)"],
        ["涵道最长留空 (最低电功)", "12.5m/s, 9.8° (53W)", "11.0m/s, 10.5° (47W)", "13.0m/s, 10.2° (99W)"],
        ["失速 (光洁/襟翼25°)", "10.5 / 9.9 m/s", "9.6 / 9.2 m/s", "10.9 / 10.4 m/s"],
        ["极速 / 持续盘旋过载", "44.2 m/s / 7.89 G", "42.7 m/s / 8.69 G", "49.5 m/s / 8.54 G"],
    ]
    col_x = [0.025, 0.355, 0.565, 0.785]
    y_r = 0.84
    for r_idx, r in enumerate(rows):
        if r_idx == 0:
            ax3.axhspan(y_r - 0.055, y_r + 0.02, xmin=0.015, xmax=0.985, color="#F1F5F9")
        elif r_idx % 2 == 0:
            ax3.axhspan(y_r - 0.055, y_r + 0.02, xmin=0.015, xmax=0.985, color="#F8FAFC")
        for c_idx, txt in enumerate(r):
            fp = FONT_BOLD if (r_idx == 0 or c_idx == 0 or (r_idx in (4, 5, 6) and c_idx >= 2)) else FONT_REG
            col = C_DARK if (r_idx == 0 or c_idx == 0) else (C_STR_O if c_idx == 2 else (C_SCL_O if c_idx == 3 else C_MUTED))
            ax3.text(col_x[c_idx], y_r, txt, fontproperties=fp, fontsize=7.4, color=col, va="top")
        y_r -= 0.083
    ax3.set_xlim(0, 1); ax3.set_ylim(0, 1)

    # 4. Actionable 1.3m Optimization Notes Card (Bottom Right)
    ax4 = fig.add_subplot(gs[1, 1])
    ax4.set_facecolor("#FFFFFF")
    ax4.set_xticks([]); ax4.set_yticks([])
    for sp in ax4.spines.values():
        sp.set_edgecolor("#CBD5E1")
    ax4.text(0.03, 0.94, "改成 1.3 米翼展后必须同步注意的 4 项工程优化",
             fontproperties=FONT_BOLD, fontsize=10.2, color=C_DARK, va="top")
    notes = [
        ("1. 若选「仅加长机翼 (AR=6.51)」— 效率最高但须补尾容积",
         "• 35° 后掠翼拉长使 NP 大幅后移 44 mm 至 529 mm，重心须移至 505 mm。\n"
         "• 原平尾/垂尾力臂缩短导致 VH 跌至 0.194、VV 跌至 0.037！建议平尾放大 +14%\n"
         "  且垂尾面积增 +15%，或将主翼整体前移 38 mm 兼顾力臂与设备舱重心！"),
        ("2. 主翼结构与防翼尖失速（两种 1.3m 方案均适用）",
         "• 翼展增至 1300 mm 后翼根弯矩暴增 ~55%，单根 Ø8 碳梁建议升至 Ø10 碳管。\n"
         "• 负扭转需保持 -4.2° ~ -4.5° 且翼尖 12% 厚度，失速点安全留在 50%–54% 翼中。"),
        ("3. 若选「整机等比放大 1:7.75 (90mm涵道)」— 像真与极速兼得",
         "• 尾容积天然健康 (VH=0.282, VV=0.071)，雷诺数 +29% 让滑翔比自然升至 9.64。\n"
         "• 黄金重心 596 mm (距机头)，90mm 6S/8S 涵道极速可达 49.5 m/s (178 km/h)！"),
        ("4. 1.3m 巡航效率怎么选？",
         "• 追求极致续航/长航时 FPV：选「加长翼 70涵道」，11–13.5 m/s 平飞仅 47 W！\n"
         "• 追求仿真比例 + 高速大机动：选「等比放大 90涵道」，巡航甜点 15.5 m/s / 6.4°。"),
    ]
    yc = 0.84
    cols = ["#059669", "#D97706", "#2563EB", "#7C3AED"]
    for i, (hd, bd) in enumerate(notes):
        ax4.text(0.03, yc, hd, fontproperties=FONT_BOLD, fontsize=8.4, color=cols[i], va="top")
        ax4.text(0.045, yc - 0.048, bd, fontproperties=FONT_REG, fontsize=7.4, color="#334155", va="top", linespacing=1.32)
        yc -= 0.205
    ax4.set_xlim(0, 1); ax4.set_ylim(0, 1)

    out2 = os.path.join(OUT_DIR, "MiG15_1300mm_Aero_Page2_OptAndCurves.png")
    fig.savefig(out2, dpi=180)
    plt.close(fig)
    print(f"Rendered: {out2}")
    return out2


def build_pdf(pages):
    pdf_path = os.path.join(OUT_DIR, "MiG15_1300mm_Aero_Report.pdf")
    pw, ph = landscape(A4)
    c = rl_canvas.Canvas(pdf_path, pagesize=(pw, ph))
    for p in pages:
        c.drawImage(p, 0, 0, width=pw, height=ph, preserveAspectRatio=True, anchor="c")
        c.showPage()
    c.save()
    print(f"Saved PDF: {pdf_path} ({os.path.getsize(pdf_path)/1024:.1f} KB)")
    return pdf_path


if __name__ == "__main__":
    p1 = make_page1()
    p2 = make_page2()
    build_pdf([p1, p2])
