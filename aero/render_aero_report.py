#!/usr/bin/env python3
"""
Generate High-Resolution 2-Page Aerodynamic & Maneuver Optimization Engineering Report
(PNGs + Landscape A4 PDF) from real 3D VLM + Low-Re Viscous solver output (aero_results.json).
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

with open(os.path.join(OUT_DIR, "aero_results.json"), "r", encoding="utf-8") as f:
    DATA = json.load(f)

BASE = DATA["baseline"]
OPT = DATA["optimized"]
REF = DATA["ref_geom"]

C_BASE = "#EF4444"   # Red - Baseline v5
C_OPT = "#10B981"    # Emerald - Optimized v6
C_BLUE = "#2563EB"
C_AMBER = "#F59E0B"
C_PURP = "#7C3AED"
C_DARK = "#0F172A"
C_MUTED = "#475569"
C_GRID = "#CBD5E1"


def style_ax(ax, title, xlabel, ylabel):
    ax.set_facecolor("#FFFFFF")
    ax.grid(True, linestyle="--", linewidth=0.6, color=C_GRID, alpha=0.8)
    ax.set_title(title, fontproperties=FONT_BOLD, fontsize=11, color=C_DARK, pad=7)
    ax.set_xlabel(xlabel, fontproperties=FONT_REG, fontsize=9, color=C_MUTED)
    ax.set_ylabel(ylabel, fontproperties=FONT_REG, fontsize=9, color=C_MUTED)
    ax.tick_params(labelsize=8.5, colors="#334155")
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    for sp in ("left", "bottom"):
        ax.spines[sp].set_color("#94A3B8")


def add_header(fig, title, subtitle, page_str):
    # Top banner bar
    banner = fig.add_axes([0.0, 0.925, 1.0, 0.075])
    banner.set_facecolor("#0F172A")
    banner.set_xticks([]); banner.set_yticks([])
    for sp in banner.spines.values():
        sp.set_visible(False)
    banner.axhline(0.0, color="#F59E0B", linewidth=4.5)
    banner.text(0.02, 0.62, title, fontproperties=FONT_BOLD, fontsize=14.5, color="#FFFFFF", va="center")
    banner.text(0.02, 0.24, subtitle, fontproperties=FONT_REG, fontsize=9.2, color="#CBD5E1", va="center")
    banner.text(0.98, 0.50, page_str, fontproperties=FONT_BOLD, fontsize=10, color="#F59E0B", va="center", ha="right",
                bbox=dict(boxstyle="round,pad=0.35", facecolor="#1E293B", edgecolor="#F59E0B", linewidth=1.0))


def make_page1():
    fig = plt.figure(figsize=(14.0, 9.9), dpi=180, facecolor="#F8FAFC")
    add_header(
        fig,
        "MiG-15bis 1:10 航模气动与机动仿真报告 — 气动极曲线、升阻比与俯仰配平",
        "Coupled 3D VLM + Low-Re Viscous Solver | Exact v5 Geometry (b=1008mm, S=0.201m², AR=5.05, AUW=1.50kg, 70mm 6S EDF)",
        "AERO PAGE 1 / 2"
    )
    gs = GridSpec(2, 3, left=0.055, right=0.975, top=0.885, bottom=0.075, wspace=0.24, hspace=0.33)

    # 1. CL - alpha (Multi-speed + Flap)
    ax1 = fig.add_subplot(gs[0, 0])
    p_b16 = BASE["polars"]["V16_clean"]
    p_b28 = BASE["polars"]["V28_clean"]
    p_o28 = OPT["polars"]["V28_clean"]
    p_of = OPT["polars"]["V16_flap25"]
    a = [x["alpha_deg"] for x in p_b28]
    ax1.plot(a, [x["CL"] for x in p_b28], color=C_BASE, lw=2.2, marker="o", ms=3.5, label="v5 基准 28m/s")
    ax1.plot(a, [x["CL"] for x in p_b16], color=C_BASE, lw=1.4, ls="--", label="v5 基准 16m/s (低Re)")
    ax1.plot(a, [x["CL"] for x in p_o28], color=C_OPT, lw=2.3, marker="s", ms=3.5, label="v6 优化 28m/s")
    ax1.plot(a, [x["CL"] for x in p_of], color=C_BLUE, lw=1.9, ls="-.", label="v6 襟翼25° 16m/s")
    ax1.axhline(0, color="#94A3B8", lw=0.8)
    style_ax(ax1, "升力曲线 CL - α (含低Re与襟翼)", "迎角 α (deg)", "升力系数 CL")
    ax1.legend(prop=FONT_REG, fontsize=7.8, loc="lower right", frameon=True, framealpha=0.92)

    # 2. L/D - alpha
    ax2 = fig.add_subplot(gs[0, 1])
    ax2.plot(a, [x["LD"] for x in p_b28], color=C_BASE, lw=2.2, marker="o", ms=3.5,
             label=f"v5 基准 (L/D max={BASE['kpis']['LD_max_cruise']})")
    ax2.plot(a, [x["LD"] for x in p_o28], color=C_OPT, lw=2.4, marker="s", ms=3.5,
             label=f"v6 优化 (L/D max={OPT['kpis']['LD_max_cruise']})")
    ax2.plot(a, [x["LD"] for x in BASE["polars"]["V48_clean"]], color=C_AMBER, lw=1.5, ls=":", label="v5 48m/s 高速")
    ax2.axhline(0, color="#94A3B8", lw=0.8)
    style_ax(ax2, "升阻比曲线 L/D - α (28 m/s 巡航)", "迎角 α (deg)", "升阻比 L/D")
    ax2.legend(prop=FONT_REG, fontsize=7.8, loc="lower right", frameon=True, framealpha=0.92)

    # 3. Cm - alpha (Pitch Stability & CG Effect!)
    ax3 = fig.add_subplot(gs[0, 2])
    ax3.plot(a, [x["Cm"] for x in p_b28], color=C_BASE, lw=2.2, marker="o", ms=3.5,
             label=f"v5 基准 (CG=385mm, SM={BASE['kpis']['SM_cruise_pct']}%)")
    ax3.plot(a, [x["Cm"] for x in p_o28], color=C_OPT, lw=2.4, marker="s", ms=3.5,
             label=f"v6 优化 (CG=461mm, SM={OPT['kpis']['SM_cruise_pct']}%)")
    ax3.axhline(0, color="#0F172A", lw=1.0, ls="--")
    ax3.annotate("v5过头重: 斜率过陡\n需大抬头舵才能配平!", xy=(4.0, -0.22), xytext=(5.5, -0.52),
                 fontproperties=FONT_BOLD, fontsize=8, color=C_BASE,
                 arrowprops=dict(arrowstyle="->", color=C_BASE, lw=1.2),
                 bbox=dict(boxstyle="round,pad=0.3", fc="#FEF2F2", ec=C_BASE))
    style_ax(ax3, "俯仰力矩 Cm - α (静稳定性与配平)", "迎角 α (deg)", "俯仰力矩系数 Cm (绕CG)")
    ax3.legend(prop=FONT_REG, fontsize=7.6, loc="upper right", frameon=True, framealpha=0.92)

    # 4. AC & NP vs Airspeed V (Direct answer to user's question!)
    ax4 = fig.add_subplot(gs[1, 0])
    vs = [s["V_ms"] for s in BASE["speed_table"]]
    ax4.plot(vs, [s["x_NP_mm"] for s in BASE["speed_table"]], color=C_OPT, lw=2.4, marker="o", ms=4.5, label="全机中性点 NP (mm)")
    ax4.plot(vs, [s["x_AC_wing_mm"] for s in BASE["speed_table"]], color=C_BLUE, lw=2.0, marker="^", ms=4.5, ls="--", label="机翼气动中心 AC (mm)")
    ax4.axhline(460.8, color=C_AMBER, lw=2.0, ls="-.", label="推荐黄金重心 CG=461mm (SM≈11.5%)")
    ax4.axhline(385.0, color=C_BASE, lw=1.8, ls=":", label="当前 v5 重心 CG=385mm (过头重!)")
    ax4.fill_between(vs, 455, 466, color=C_AMBER, alpha=0.18, label="推荐 CG 安全区间 (455–466mm)")
    ax4.set_ylim(372, 502)
    style_ax(ax4, "不同速度下的气动中心 AC / 中性点 NP 位置", "飞行速度 V (m/s)", "距机头纵向坐标 X (mm)")
    ax4.legend(prop=FONT_REG, fontsize=7.2, loc="center", bbox_to_anchor=(0.56, 0.36), frameon=True, framealpha=0.95)

    # 5. Thrust vs Drag & Max Level Speed + Elevator Trim
    ax5 = fig.add_subplot(gs[1, 1])
    ax5.plot(vs, [s["thrust_max_N"] for s in BASE["speed_table"]], color=C_PURP, lw=2.4, marker="D", ms=4, label="70mm 6S 涵道满推力 (N)")
    ax5.plot(vs, [s["drag_1g_N"] for s in BASE["speed_table"]], color=C_BASE, lw=2.1, marker="o", ms=4,
             label=f"v5 基准平飞阻力 (极速 {BASE['kpis']['V_max_level_ms']} m/s)")
    ax5.plot(vs, [s["drag_1g_N"] for s in OPT["speed_table"]], color=C_OPT, lw=2.3, marker="s", ms=4,
             label=f"v6 优化平飞阻力 (极速 {OPT['kpis']['V_max_level_ms']} m/s)")
    ax5.fill_between(vs, [s["drag_1g_N"] for s in OPT["speed_table"]], [s["thrust_max_N"] for s in OPT["speed_table"]],
                     where=[s["thrust_max_N"] >= s["drag_1g_N"] for s in OPT["speed_table"]],
                     color=C_OPT, alpha=0.10)
    style_ax(ax5, "平飞推力-阻力匹配与极速包线 (AUW=1.5kg)", "飞行速度 V (m/s)", "力 (N)")
    ax5.legend(prop=FONT_REG, fontsize=7.5, loc="upper center", frameon=True, framealpha=0.92)

    # 6. Maneuver Envelope: Sustained & Instantaneous G-Load + Trim Elevator
    ax6 = fig.add_subplot(gs[1, 2])
    ax6.plot(vs, [s["n_max_inst_G"] for s in OPT["speed_table"]], color=C_BLUE, lw=1.8, ls="--", marker="^", ms=3.5, label="v6 瞬时最大过载 (失速边界 G)")
    ax6.plot(vs, [s["n_max_sust_G"] for s in BASE["speed_table"]], color=C_BASE, lw=2.0, marker="o", ms=4, label="v5 持续盘旋过载 (推力限制 G)")
    ax6.plot(vs, [s["n_max_sust_G"] for s in OPT["speed_table"]], color=C_OPT, lw=2.4, marker="s", ms=4, label="v6 持续盘旋过载 (峰值 7.9 G)")
    ax6.set_ylim(0, 11.5)
    style_ax(ax6, "机动过载包线 (瞬时/持续盘旋 G 值 vs 速度)", "飞行速度 V (m/s)", "可用过载 n (G)")
    ax6.legend(prop=FONT_REG, fontsize=7.6, loc="upper right", frameon=True, framealpha=0.92)

    out1 = os.path.join(OUT_DIR, "MiG15_v5_Aero_Page1_Curves.png")
    fig.savefig(out1, dpi=180)
    plt.close(fig)
    print(f"Rendered: {out1}")
    return out1


def make_page2():
    fig = plt.figure(figsize=(14.0, 9.9), dpi=180, facecolor="#F8FAFC")
    add_header(
        fig,
        "MiG-15bis 1:10 气动瓶颈诊断与 5 项精准优化方案（v5 基准 vs v6 优化）",
        "Spanwise Tip-Stall Diagnosis | Trim Elevator Saturation | Parasitic Drag Breakdown | Actionable CAD Upgrade Plan",
        "AERO PAGE 2 / 2"
    )
    gs = GridSpec(2, 2, left=0.115, right=0.975, top=0.885, bottom=0.065, wspace=0.22, hspace=0.33,
                  height_ratios=[1.05, 1.0])

    # 1. Spanwise Lift & Tip-Stall Diagnosis (alpha=12 deg, V=18 m/s)
    ax1 = fig.add_subplot(gs[0, 0])
    sb = [s for s in BASE["span_snapshots"]["high_alpha_a12"]["strips"] if s["y_frac"] >= 0]
    so = [s for s in OPT["span_snapshots"]["high_alpha_a12"]["strips"] if s["y_frac"] >= 0]
    yb = [s["y_frac"] * 100.0 for s in sb]
    yo = [s["y_frac"] * 100.0 for s in so]
    ax1.plot(yb, [s["stall_ratio"] for s in sb], color=C_BASE, lw=2.4, marker="o", ms=4.5,
             label="v5 基准 (-1.5°扭转, 翼尖10%薄翼型)")
    ax1.plot(yo, [s["stall_ratio"] for s in so], color=C_OPT, lw=2.4, marker="s", ms=4.5,
             label="v6 优化 (-4.2°扭转, 翼尖12%厚翼型)")
    ax1.axhline(1.0, color="#DC2626", lw=1.4, ls="--", label="局部失速红线 (Cl / Cl_max = 1.0)")
    ax1.axvspan(54, 95, color="#3B82F6", alpha=0.08, label="副翼展向区间 (54%–95%)")
    ax1.annotate("v5 在 83% 副翼外段先失速!\n易触发掉翼尖 + 上仰", xy=(82.9, max(s["stall_ratio"] for s in sb)),
                 xytext=(50, 1.24), fontproperties=FONT_BOLD, fontsize=8.0, color=C_BASE,
                 arrowprops=dict(arrowstyle="->", color=C_BASE, lw=1.3),
                 bbox=dict(boxstyle="round,pad=0.3", fc="#FEF2F2", ec=C_BASE))
    ax1.annotate("v6 峰值内移至 53.5%\n翼根柔和失速，副翼仍有效!", xy=(53.5, max(s["stall_ratio"] for s in so)),
                 xytext=(3, 1.13), fontproperties=FONT_BOLD, fontsize=8.0, color="#047857",
                 arrowprops=dict(arrowstyle="->", color=C_OPT, lw=1.3),
                 bbox=dict(boxstyle="round,pad=0.3", fc="#ECFDF5", ec=C_OPT))
    ax1.set_ylim(0.55, 1.42)
    style_ax(ax1, "展向失速裕度诊断 (α=12°, V=18 m/s — 翼尖失速对比)", "半展长位置 y / (b/2) (%)", "局部失速比 Cl / Cl_max")
    ax1.legend(prop=FONT_REG, fontsize=7.4, loc="lower left", frameon=True, framealpha=0.92)

    # 2. Elevator Trim Deflection vs Speed (Shows v5 Saturation!)
    ax2 = fig.add_subplot(gs[0, 1])
    vs = [s["V_ms"] for s in BASE["speed_table"]]
    ax2.plot(vs, [s["de_trim_deg"] for s in BASE["speed_table"]], color=C_BASE, lw=2.4, marker="o", ms=5,
             label="v5 基准 (CG=385mm, 平尾 0.0°)")
    ax2.plot(vs, [s["de_trim_deg"] for s in OPT["speed_table"]], color=C_OPT, lw=2.4, marker="s", ms=5,
             label="v6 优化 (CG=461mm, 平尾 -0.35°)")
    ax2.axhline(0, color="#0F172A", lw=1.0, ls="--")
    ax2.axhline(-25, color="#DC2626", lw=1.2, ls=":", label="升降舵最大抬头行程限位 (-25°)")
    ax2.annotate("14m/s 进近舵量拉满饱和!\n降落拉飘极易失控", xy=(14.5, -24.5), xytext=(22, -22),
                 fontproperties=FONT_BOLD, fontsize=8.2, color=C_BASE,
                 arrowprops=dict(arrowstyle="->", color=C_BASE, lw=1.3),
                 bbox=dict(boxstyle="round,pad=0.3", fc="#FEF2F2", ec=C_BASE))
    ax2.annotate("26m/s 巡航仅需 +0.1°\n几乎零配平阻力!", xy=(26, 0.11), xytext=(32, -8.5),
                 fontproperties=FONT_BOLD, fontsize=8.2, color="#047857",
                 arrowprops=dict(arrowstyle="->", color=C_OPT, lw=1.3),
                 bbox=dict(boxstyle="round,pad=0.3", fc="#ECFDF5", ec=C_OPT))
    ax2.set_ylim(-27, 6)
    style_ax(ax2, "平飞配平升降舵偏角 vs 速度 (负值=上偏抬头)", "飞行速度 V (m/s)", "配平升降舵偏角 δe (deg)")
    ax2.legend(prop=FONT_REG, fontsize=7.6, loc="lower right", frameon=True, framealpha=0.92)

    # 3. Component Zero-Lift Drag Breakdown (V=26 m/s)
    ax3 = fig.add_subplot(gs[1, 0])
    bd_b = BASE["speed_table"][3]["cd0_breakdown"]
    bd_o = OPT["speed_table"][3]["cd0_breakdown"]
    cats = ["机身+座舱+航炮", "主翼蒙皮与干扰", "进气唇口与S涵道", "外置舵角/拉杆/缝隙", "垂尾+平尾", "4片翼刀"]
    vb = [bd_b["fuselage_canopy"]*1e4, bd_b["wing"]*1e4, bd_b["intake_duct"]*1e4,
          bd_b["horns_hinges_seams"]*1e4, (bd_b["vtail"]+bd_b["htail"])*1e4, bd_b["wing_fences"]*1e4]
    vo = [bd_o["fuselage_canopy"]*1e4, bd_o["wing"]*1e4, bd_o["intake_duct"]*1e4,
          bd_o["horns_hinges_seams"]*1e4, (bd_o["vtail"]+bd_o["htail"])*1e4, bd_o["wing_fences"]*1e4]
    y_pos = np.arange(len(cats))
    h = 0.36
    bars_b = ax3.barh(y_pos + h/2, vb, height=h, color=C_BASE, alpha=0.85, label=f"v5 基准 (总 CD0={bd_b['total']:.4f})")
    bars_o = ax3.barh(y_pos - h/2, vo, height=h, color=C_OPT, alpha=0.88, label=f"v6 优化 (总 CD0={bd_o['total']:.4f}, -12%)")
    for i, (b_val, o_val) in enumerate(zip(vb, vo)):
        ax3.text(b_val + 2.5, y_pos[i] + h/2, f"{b_val:.0f}", va="center", fontsize=7.8, color=C_BASE, fontproperties=FONT_BOLD)
        ax3.text(o_val + 2.5, y_pos[i] - h/2, f"{o_val:.0f}", va="center", fontsize=7.8, color="#047857", fontproperties=FONT_BOLD)
    ax3.set_yticks(y_pos)
    ax3.set_yticklabels(cats, fontproperties=FONT_REG, fontsize=8.5)
    ax3.invert_yaxis()
    ax3.set_xlim(0, max(vb) * 1.20)
    style_ax(ax3, "部件零升阻力 CD0 拆分 (26 m/s，单位: 阻力计数 1e-4)", "零升阻力计数 (CD0 × 10⁴)", "")
    ax3.legend(prop=FONT_REG, fontsize=7.8, loc="lower right", frameon=True, framealpha=0.92)

    # 4. Optimization Summary Table Card
    ax4 = fig.add_subplot(gs[1, 1])
    ax4.set_facecolor("#FFFFFF")
    ax4.set_xticks([]); ax4.set_yticks([])
    for sp in ax4.spines.values():
        sp.set_edgecolor("#CBD5E1")
        sp.set_linewidth(1.0)
    ax4.text(0.03, 0.94, "MiG-15bis v5 最值得优先优化的 5 个地方（按重要度排序）",
             fontproperties=FONT_BOLD, fontsize=10.5, color=C_DARK, va="top")

    items = [
        ("P0  重心后移至 455–465 mm (黄金 461 mm)",
         "当前 385 mm 静裕度高达 48%(在MAC前缘之前!), 进近升降舵 -25° 饱和;\n后移至 461 mm (SM=11.5%) 后巡航升阻比 +30%、拉平轻盈! 设备舱同步后移。"),
        ("P1  主翼负扭转增至 -4.2° + 翼尖增厚至 12%",
         "治愈 35° 后掠翼 83% 翼尖先失速掉翼尖! 首发失速点内移至 53.5% 翼中段,\n失速边缘副翼仍保有充分滚转操控力。"),
        ("P2  高置平尾安装角调至 -0.35° (并可选展长 +9%)",
         "配合新重心实现 26 m/s 巡航 δe ≈ +0.1° 零配平阻力; 当前尾容积 VH=0.282 略偏小,\n后续可将平尾由 316 mm 略扩至 345 mm 增强大攻角俯仰阻尼。"),
        ("P3  减阻精修 (翼身圆角 + 密封合页缝 + 整流舵角)",
         "零升阻力 CD0 下降 12%, 巡航 L/D_max 9.65 → 10.49, 极速 42.4 → 44.2 m/s,\n持续盘旋过载 7.24 G → 7.89 G。"),
        ("P4  遥控器混控与副翼差动建议 (免改模立效)",
         "副翼 15° 偏角 26 m/s 滚转速率达 353°/s! 建议 35% Expo + 25% 副翼差动\n抵消逆偏航; 放下 25° 襟翼同步混控约 3–4° 下偏升降舵抑抬头。"),
    ]
    y_cur = 0.84
    badge_colors = ["#DC2626", "#EA580C", "#D97706", "#059669", "#2563EB"]
    for idx, (head, desc) in enumerate(items):
        ax4.text(0.03, y_cur, head, fontproperties=FONT_BOLD, fontsize=8.8, color=badge_colors[idx], va="top")
        ax4.text(0.05, y_cur - 0.048, desc, fontproperties=FONT_REG, fontsize=7.7, color="#334155", va="top", linespacing=1.32)
        y_cur -= 0.168

    out2 = os.path.join(OUT_DIR, "MiG15_v5_Aero_Page2_Optimization.png")
    fig.savefig(out2, dpi=180)
    plt.close(fig)
    print(f"Rendered: {out2}")
    return out2


def build_pdf(pages):
    pdf_path = os.path.join(OUT_DIR, "MiG15_v5_Aero_Optimization_Report.pdf")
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
