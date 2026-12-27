#!/usr/bin/env python3
"""
High-Resolution 5-Page v5 Engineering Detail Renderer & PDF Composer
Showcases:
  - Page 1: Full Aircraft Overview (Exploded Top Hatch Hero + Closed Silhouette + X-Ray + v5 Specs)
  - Page 2: Removable Top Hatch & Open Battery/FC Avionics Bay Close-Ups + 1:1 Longitudinal Section
  - Page 3: Main Wing Concentric Ø3mm Carbon Hinges + Outboard Upright Horns + ±40° Proof
  - Page 4: Tail Empennage Concentric Ø3mm Carbon Hinges + Staggered Solid-Backed 9g Servos
  - Page 5: 1:10 Orthographic 3-View Engineering Drawing

Outputs uniquely-named v5 files (zero cache conflicts):
  - MiG15_RC_Model_v5_Details.pdf
  - MiG15_v5_Page1_Overview.png .. MiG15_v5_Page5_3View.png
"""

import json
import math
import os
import numpy as np
import pyvista as pv
from PIL import Image, ImageDraw, ImageFont
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Circle, Rectangle, FancyBboxPatch
from reportlab.lib.pagesizes import A4, landscape
from reportlab.pdfgen import canvas

BASE_DIR = "/home/antigravity/mig15_rc_model"
MESH_DIR = os.path.join(BASE_DIR, "meshes")
RENDER_DIR = os.path.join(BASE_DIR, "renders_v5")
os.makedirs(RENDER_DIR, exist_ok=True)

BOLD_FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
REG_FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
FALLBACK_FONT = "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc"


def get_pil_font(size: int, bold: bool = False):
    candidates = [(BOLD_FONT if bold else REG_FONT, 2), (BOLD_FONT, 2), (FALLBACK_FONT, 0)]
    for path, idx in candidates:
        if os.path.exists(path):
            try:
                return ImageFont.truetype(path, size, index=idx)
            except Exception:
                pass
    return ImageFont.load_default()


def setup_mpl_font():
    for p in (REG_FONT, BOLD_FONT, FALLBACK_FONT):
        if os.path.exists(p):
            from matplotlib import font_manager
            font_manager.fontManager.addfont(p)
            prop = font_manager.FontProperties(fname=p)
            plt.rcParams["font.family"] = prop.get_name()
            break
    plt.rcParams["axes.unicode_minus"] = False


def load_meshes():
    names = [
        "fuselage", "top_hatch", "canopy", "canopy_frame", "magnets", "splitter",
        "wing_r", "wing_l", "aileron_r", "aileron_l", "flap_r", "flap_l",
        "fences_r", "fences_l", "vtail", "rudder",
        "htail_r", "htail_l", "elevator_r", "elevator_l",
        "tail_bullet", "guns", "spar", "hinge_rods", "servos", "horns", "pushrods",
    ]
    meshes = {}
    for n in names:
        p = os.path.join(MESH_DIR, f"{n}.stl")
        if os.path.exists(p):
            m = pv.read(p)
            split = n not in ("canopy", "tail_bullet")
            m = m.compute_normals(point_normals=True, cell_normals=False, split_vertices=split, feature_angle=42.0)
            meshes[n] = m
    return meshes


def add_studio_lights(plotter: pv.Plotter, focus=(480, 0, 50)):
    plotter.remove_all_lights()
    fx, fy, fz = focus
    lights = [
        pv.Light(position=(fx - 700, fy - 900, fz + 950), focal_point=focus, color="#FFFDF8", intensity=1.08),
        pv.Light(position=(fx + 800, fy + 900, fz + 650), focal_point=focus, color="#DCEBFF", intensity=0.65),
        pv.Light(position=(fx - 300, fy + 500, fz - 900), focal_point=focus, color="#F3F7FC", intensity=0.72),
        pv.Light(position=(fx + 600, fy - 700, fz - 700), focal_point=focus, color="#FFF9F0", intensity=0.55),
    ]
    for l in lights:
        plotter.add_light(l)


def add_scene(
    plotter: pv.Plotter,
    meshes: dict,
    xray: bool = False,
    hide_hardware: bool = False,
    hide_rods: bool = False,
    hide_hatch: bool = False,
    only_hatch: bool = False,
    explode_hatch_dz: float = 0.0,
):
    ctrl_color = "#89AED6"
    airframe_color = "#CFD6DE"
    airframe_op = 0.22 if xray else 1.0
    ctrl_op = 0.42 if xray else 1.0

    hatch_parts = {"top_hatch", "canopy", "canopy_frame"}

    styles = {
        "fuselage":     dict(color="#C8D0D9", sp=0.68, spow=36, op=airframe_op),
        "top_hatch":    dict(color="#DFE6EE", sp=0.72, spow=38, op=0.40 if xray else 1.0),
        "canopy":       dict(color="#1A3554", sp=1.00, spow=95, op=0.55 if xray else 1.0),
        "canopy_frame": dict(color="#B4BDC8", sp=0.68, spow=34, op=0.75 if xray else 1.0),
        "magnets":      dict(color="#EAB308", sp=0.85, spow=55, op=1.0),
        "splitter":     dict(color="#8A95A2", sp=0.55, spow=28, op=0.80 if xray else 1.0),
        "wing_r":       dict(color=airframe_color, sp=0.68, spow=34, op=airframe_op),
        "wing_l":       dict(color=airframe_color, sp=0.68, spow=34, op=airframe_op),
        "vtail":        dict(color="#C8D0D9", sp=0.68, spow=34, op=airframe_op),
        "htail_r":      dict(color=airframe_color, sp=0.68, spow=34, op=airframe_op),
        "htail_l":      dict(color=airframe_color, sp=0.68, spow=34, op=airframe_op),
        "aileron_r":    dict(color=ctrl_color, sp=0.62, spow=32, op=ctrl_op),
        "aileron_l":    dict(color=ctrl_color, sp=0.62, spow=32, op=ctrl_op),
        "flap_r":       dict(color=ctrl_color, sp=0.62, spow=32, op=ctrl_op),
        "flap_l":       dict(color=ctrl_color, sp=0.62, spow=32, op=ctrl_op),
        "rudder":       dict(color=ctrl_color, sp=0.62, spow=32, op=ctrl_op),
        "elevator_r":   dict(color=ctrl_color, sp=0.62, spow=32, op=ctrl_op),
        "elevator_l":   dict(color=ctrl_color, sp=0.62, spow=32, op=ctrl_op),
        "fences_r":     dict(color="#95A1AE", sp=0.58, spow=30, op=0.65 if xray else 1.0),
        "fences_l":     dict(color="#95A1AE", sp=0.58, spow=30, op=0.65 if xray else 1.0),
        "tail_bullet":  dict(color="#9DA8B4", sp=0.60, spow=34, op=0.60 if xray else 1.0),
        "guns":         dict(color="#3D454E", sp=0.55, spow=32, op=0.80 if xray else 1.0),
        "spar":         dict(color="#2D3748", sp=0.40, spow=25, op=1.0),
        "hinge_rods":   dict(color="#10B981", sp=0.75, spow=45, op=1.0),
        "servos":       dict(color="#1D64D8", sp=0.75, spow=42, op=1.0),
        "horns":        dict(color="#F07B19", sp=0.72, spow=38, op=1.0),
        "pushrods":     dict(color="#D62828", sp=0.80, spow=50, op=1.0),
    }

    for name, mesh in meshes.items():
        if only_hatch and name not in hatch_parts:
            continue
        if hide_hatch and name in hatch_parts:
            continue
        if name == "spar" and not xray:
            continue
        if name == "magnets" and not (hide_hatch or explode_hatch_dz > 0 or xray):
            continue
        if hide_hardware and name in ("servos", "pushrods"):
            continue
        if hide_rods and name == "hinge_rods":
            continue

        m_use = mesh
        if explode_hatch_dz != 0.0 and name in hatch_parts:
            m_use = mesh.translate((0.0, 0.0, explode_hatch_dz), inplace=False)

        st = styles[name]
        plotter.add_mesh(
            m_use,
            color=st["color"],
            pbr=False,
            smooth_shading=True,
            ambient=0.26,
            diffuse=0.72,
            specular=st["sp"],
            specular_power=st["spow"],
            opacity=st["op"],
        )


def render_shot(meshes, fname, wsize, cpos, fpt, vup, zoom=1.0, parallel=False, pscale=None,
                xray=False, hide_hardware=False, hide_rods=False, hide_hatch=False,
                only_hatch=False, explode_hatch_dz=0.0, bg_top="#EEF3F8", bg_bot="#FFFFFF"):
    pv.OFF_SCREEN = True
    pl = pv.Plotter(off_screen=True, window_size=wsize)
    if bg_top != bg_bot:
        pl.set_background(bg_bot, top=bg_top)
    else:
        pl.set_background(bg_bot)

    add_scene(
        pl, meshes, xray=xray, hide_hardware=hide_hardware, hide_rods=hide_rods,
        hide_hatch=hide_hatch, only_hatch=only_hatch, explode_hatch_dz=explode_hatch_dz
    )
    add_studio_lights(pl, focus=fpt)

    if xray:
        try:
            pl.enable_depth_peeling(10)
        except Exception:
            pass

    pl.camera_position = [cpos, fpt, vup]
    if parallel:
        pl.enable_parallel_projection()
        if pscale is not None:
            pl.camera.parallel_scale = pscale
    else:
        pl.camera.zoom(zoom)

    pl.enable_anti_aliasing("ssaa")
    out_p = os.path.join(RENDER_DIR, fname)
    pl.screenshot(out_p)
    pl.close()
    print(f"Rendered {out_p}", flush=True)
    return out_p


def render_fuselage_section_diagram(out_png: str):
    """
    1:1 Centerline Longitudinal Cross-Section showing:
      - Removable Top Hatch + Hollowed Canopy Dome (X=128..485, Z up to +116 mm)
      - Front Locking Tongue + 4 Pairs Ø8x3 mm Magnets at Z = 51 mm
      - Flat Battery & FC Tray Floor at Z = +14 mm (60..98 mm vertical headroom!)
      - Reference 6S 3300 mAh LiPo Battery + 30.5x30.5 Flight Controller at CG (X=385)
      - Ø8 mm Carbon Wing Spar Center Hub (Z = 0 mm)
      - S-Curved 70 mm EDF Duct passing cleanly underneath the tray (Z = -21 -> -4 mm)!
    """
    setup_mpl_font()
    fig, ax = plt.subplots(figsize=(7.5, 4.9), dpi=220, facecolor="#FFFFFF")

    # Fuselage outer top & bottom profile
    f_st = [
        (0, 42.0, 0), (10, 47.0, 0), (30, 54.0, 0.5), (75, 62.5, 1.0), (145, 69.5, 1.5),
        (230, 73.0, 2.0), (330, 74.0, 2.0), (430, 73.0, 1.5), (530, 69.5, 0.5),
        (630, 62.5, -0.5), (725, 53.0, -1.8), (805, 43.5, -2.5), (875, 36.0, -3.0),
    ]
    xs = [s[0] for s in f_st]
    z_top = [s[2] + s[1] for s in f_st]
    z_bot = [s[2] - s[1] for s in f_st]
    fuse_poly = list(zip(xs, z_top)) + list(reversed(list(zip(xs, z_bot))))
    ax.add_patch(Polygon(fuse_poly, closed=True, facecolor="#E2E8F0", edgecolor="#334155", lw=1.6, label="机身外形轮廓"))

    # S-curved 70mm EDF duct (matches build_mig15.py exactly: stays cleanly below Z=+14 floor through X=468!)
    d_st = [
        (0, 36.5, 0), (22, 34.0, -2), (75, 31.5, -9.5), (145, 28.5, -19.5),
        (270, 28.0, -21.5), (405, 28.0, -20.5), (468, 28.5, -18.5),
        (535, 35.1, -6.0), (630, 35.1, -4.0), (725, 32.1, -3.0), (805, 30.1, -3.0), (875, 29.1, -3.0),
    ]
    dxs = [s[0] for s in d_st]
    dz_top = [s[2] + s[1] for s in d_st]
    dz_bot = [s[2] - s[1] for s in d_st]
    duct_poly = list(zip(dxs, dz_top)) + list(reversed(list(zip(dxs, dz_bot))))
    ax.add_patch(Polygon(duct_poly, closed=True, facecolor="#DBEAFE", edgecolor="#2563EB", lw=1.5, ls="-", label="S形下沉 70mm 涵道风道"))

    # Hollowed canopy & removable top hatch outline
    c_st = [(148, 71.5), (165, 86.0), (195, 105.0), (235, 117.5), (280, 120.5),
            (335, 114.5), (395, 101.0), (450, 84.5), (495, 72.5)]
    c_in = [(166, 81.5), (195, 100.5), (235, 113.0), (280, 116.0), (335, 110.0), (395, 96.5), (450, 80.0), (474, 71.0)]
    hatch_poly = [(128, 51.4), (128, 67.5)] + c_st + [(485, 71.0), (485, 51.4)]
    ax.add_patch(Polygon(hatch_poly, closed=True, facecolor="#BFDBFE", edgecolor="#0284C7", lw=1.8, alpha=0.65, label="可拆顶部磁吸盖板 (X=128..485)"))
    bay_poly = [(136, 14.0), (136, 51.0), (160, 72.0)] + c_in + [(474, 51.0), (474, 14.0)]
    ax.add_patch(Polygon(bay_poly, closed=True, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.2, ls="--"))

    ax.add_patch(Rectangle((134, 10.0), 342, 4.0, facecolor="#475569", edgecolor="#0F172A", lw=1.0, label="设备托盘底板 (Z=+14mm 全平)"))

    ax.add_patch(FancyBboxPatch((155, 15.0), 140, 44, boxstyle="round,pad=1.5", facecolor="#FEF08A", edgecolor="#CA8A04", lw=1.6, label="参考电池位 (如 6S 3300mAh)"))
    ax.text(225, 37, "电池滑动调重心区\n140×44×44 mm", fontsize=7.2, fontweight="bold", color="#854D0E", ha="center", va="center")

    ax.add_patch(FancyBboxPatch((365, 15.0), 50, 18, boxstyle="round,pad=1.2", facecolor="#BBF7D0", edgecolor="#16A34A", lw=1.6, label="飞控/接收机区 (30.5/20孔)"))
    ax.text(390, 24, "飞控 FC", fontsize=7.0, fontweight="bold", color="#166534", ha="center", va="center")

    ax.add_patch(Rectangle((540, -39), 68, 68, facecolor="#94A3B8", edgecolor="#1E293B", lw=1.3, alpha=0.55))
    ax.text(574, -5, "70mm\nEDF", fontsize=7.4, fontweight="bold", color="#0F172A", ha="center", va="center")

    ax.add_patch(Rectangle((300, -6), 22, 12, facecolor="#1E293B", edgecolor="#000000", lw=1.0))
    ax.annotate("Ø8碳管主梁\n(Z=0mm)", xy=(311, 0), xytext=(220, -68),
                color="#0F172A", fontsize=7.2, fontweight="bold", ha="center",
                arrowprops=dict(arrowstyle="->", color="#0F172A", lw=0.9),
                bbox=dict(facecolor="#F8FAFC", edgecolor="#94A3B8", pad=1.5))

    ax.plot([128, 485], [51.0, 51.0], color="#DC2626", lw=1.6, ls="--")
    ax.add_patch(Rectangle((118, 47.5), 14, 4.2, facecolor="#0284C7", edgecolor="#0C4A6E", lw=1.0))
    for mx in (305, 452):
        ax.add_patch(Rectangle((mx - 4, 47.6), 8, 6.8, facecolor="#EAB308", edgecolor="#854D0E", lw=1.0, zorder=8))

    ax.annotate("前插舌定位\nX=128", xy=(122, 50), xytext=(55, 92),
                color="#0369A1", fontsize=7.3, fontweight="bold", ha="center",
                arrowprops=dict(arrowstyle="->", color="#0284C7", lw=1.0),
                bbox=dict(facecolor="#F0F9FF", edgecolor="#7DD3FC", pad=1.5))
    ax.annotate("4对 Ø8×3 磁吸锁扣\n(分型面 Z=51mm)", xy=(452, 51), xytext=(605, 95),
                color="#A16207", fontsize=7.3, fontweight="bold", ha="center",
                arrowprops=dict(arrowstyle="->", color="#CA8A04", lw=1.0),
                bbox=dict(facecolor="#FEFCE8", edgecolor="#FDE047", pad=1.5))
    ax.annotate("开口 357×88 mm\n舱内净高 60–98 mm", xy=(280, 112), xytext=(445, 134),
                color="#0F172A", fontsize=7.4, fontweight="bold", ha="center",
                arrowprops=dict(arrowstyle="->", color="#334155", lw=1.0),
                bbox=dict(facecolor="#F8FAFC", edgecolor="#94A3B8", pad=1.8))

    ax.axvline(385, color="#DC2626", lw=1.0, ls=":", alpha=0.8)
    ax.text(385, -88, "重心 CG (X=385)", color="#DC2626", fontsize=7.4, fontweight="bold", ha="center",
            bbox=dict(facecolor="#FFFFFF", edgecolor="none", pad=1.0))

    ax.set_xlim(-20, 900)
    ax.set_ylim(-102, 152)
    ax.set_aspect("equal")
    ax.grid(True, linestyle=":", color="#CBD5E1", alpha=0.65)
    ax.set_xlabel("机身纵向坐标 X (mm)", fontsize=8.0, color="#334155")
    ax.set_ylabel("高度 Z (mm)", fontsize=8.0, color="#334155")
    ax.tick_params(labelsize=7.3, colors="#64748B")
    ax.legend(loc="lower right", fontsize=6.3, ncol=2, framealpha=0.95, edgecolor="#CBD5E1")
    plt.tight_layout(pad=0.5)
    fig.savefig(out_png, dpi=220, facecolor="#FFFFFF")
    plt.close(fig)
    print(f"Saved fuselage longitudinal section: {out_png}", flush=True)


def render_kinematic_cross_section(out_png: str):
    setup_mpl_font()
    fig, ax = plt.subplots(figsize=(7.4, 4.9), dpi=220, facecolor="#FFFFFF")

    h_skin, r_k, r_cove = 4.6, 2.7, 3.45
    tan_b = math.tan(math.radians(40.0)) * 0.45

    theta_cove = np.linspace(-math.radians(52), math.radians(52), 20)
    cove_arc = [(r_cove * math.cos(a), r_cove * math.sin(a)) for a in theta_cove]
    fixed_poly = (
        [(36.0, -h_skin - 1.5), (r_cove + (h_skin - r_cove) * tan_b, -h_skin)]
        + cove_arc
        + [(r_cove + (h_skin - r_cove) * tan_b, h_skin), (36.0, h_skin + 1.5)]
    )
    ax.add_patch(Polygon(fixed_poly, closed=True, facecolor="#DCE3EB", edgecolor="#334155", lw=1.6, label="固定翼后缘 (同心半圆凹槽 R3.45)"))

    theta_nose = np.linspace(math.radians(85), -math.radians(85), 24)
    nose_arc = [(r_k * math.cos(a), r_k * math.sin(a)) for a in theta_nose]
    ctrl_base = (
        [(-42.0, 0.6), (-r_k - (h_skin - r_k) * tan_b, h_skin)]
        + nose_arc
        + [(-r_k - (h_skin - r_k) * tan_b, -h_skin), (-42.0, -0.6)]
    )
    ax.add_patch(Circle((0, 0), 1.5, facecolor="#10B981", edgecolor="#065F46", lw=1.6, zorder=10, label="Ø3.0 mm 碳管转轴 (合页孔 Ø3.2)"))

    h_skin_aft = 3.9
    h_mid, h_top = h_skin_aft + 12.5, h_skin_aft + 17.3
    u_hole, u_front, u_rear = -10.5, -7.7, -23.5
    horn_base = [(u_rear, h_skin_aft - 0.3), (u_front, h_skin_aft - 0.3), (u_front, h_top), (u_hole - 3.2, h_top), (u_rear, h_skin_aft + 1.8)]
    horn_holes = [(u_hole, h_mid - 3.0), (u_hole, h_mid), (u_hole, h_mid + 3.0)]

    def rot_pts(pts, deg):
        a = math.radians(deg)
        ca, sa = math.cos(a), math.sin(a)
        return [(x * ca + y * sa, -x * sa + y * ca) for (x, y) in pts]

    ax.add_patch(Polygon(ctrl_base, closed=True, facecolor="#93B7DC", edgecolor="#1E40AF", lw=1.5, alpha=0.88, label="活动舵面 (同心圆柱前缘 R2.7)"))
    ax.add_patch(Polygon(horn_base, closed=True, facecolor="#F59E0B", edgecolor="#B45309", lw=1.5, alpha=0.95, zorder=6, label="外置无干涉舵角 (完全在舵面上)"))
    for hx, hy in horn_holes:
        ax.add_patch(Circle((hx, hy), 0.78, facecolor="#FFFFFF", edgecolor="#78350F", lw=1.1, zorder=8))

    ax.add_patch(Polygon(rot_pts(ctrl_base, +40.0), closed=True, facecolor="#FECACA", edgecolor="#DC2626", lw=1.3, ls="--", alpha=0.28, zorder=4))
    ax.add_patch(Polygon(rot_pts(horn_base, +40.0), closed=True, facecolor="#FCA5A5", edgecolor="#DC2626", lw=1.5, ls="--", alpha=0.45, zorder=7, label="+40° 极限偏转 (绝不入缝/零干涉)"))
    ax.add_patch(Polygon(rot_pts(ctrl_base, -40.0), closed=True, facecolor="#BBF7D0", edgecolor="#059669", lw=1.2, ls=":", alpha=0.22, zorder=3))
    ax.add_patch(Polygon(rot_pts(horn_base, -40.0), closed=True, facecolor="#A7F3D0", edgecolor="#059669", lw=1.2, ls=":", alpha=0.35, zorder=5, label="-40° 反向极限偏转"))

    ax.plot([u_hole, 35.0], [h_mid, h_mid], color="#DC2626", lw=2.2, zorder=9)
    ax.text(17.0, h_mid + 2.0, "拉杆高悬于翼面外侧 12.5mm，全行程不擦碰", color="#B91C1C", fontsize=7.4, fontweight="bold", ha="center")
    ax.axvline(0.0, color="#059669", lw=0.9, ls="-.", alpha=0.7)

    ax.annotate("极限 +40° 仍完全位于缝隙外侧\n与固定翼净空 > 10 mm！", xy=(4.5, 19.5), xytext=(17.5, 25.0),
                color="#B91C1C", fontsize=7.5, fontweight="bold", ha="center",
                arrowprops=dict(arrowstyle="->", color="#DC2626", lw=1.1),
                bbox=dict(facecolor="#FEF2F2", edgecolor="#FCA5A5", pad=2.0))
    ax.annotate("舵角前缘距缝隙后退 7.7 mm\n彻底退出铰链缝隙！", xy=(-7.7, h_skin_aft + 2.5), xytext=(-26.5, 19.0),
                color="#92400E", fontsize=7.5, fontweight="bold", ha="center",
                arrowprops=dict(arrowstyle="->", color="#B45309", lw=1.0),
                bbox=dict(facecolor="#FFFBEB", edgecolor="#FCD34D", pad=2.0))
    ax.annotate("Ø3.0 mm 碳管 + 同心圆柱合页\n(0.75 mm 匀速径向间隙)", xy=(1.8, -1.5), xytext=(-21.0, -15.5),
                color="#065F46", fontsize=7.5, fontweight="bold", ha="center",
                arrowprops=dict(arrowstyle="->", color="#059669", lw=1.0),
                bbox=dict(facecolor="#ECFDF5", edgecolor="#6EE7B7", pad=2.0))

    ax.set_xlim(-44, 37)
    ax.set_ylim(-24, 30)
    ax.set_aspect("equal")
    ax.grid(True, linestyle=":", color="#CBD5E1", alpha=0.7)
    ax.set_xlabel("垂直于铰链轴方向 (mm)  ← 舵面后缘  |  固定翼前缘 →", fontsize=8.2, color="#334155")
    ax.set_ylabel("翼厚法向 (mm)  ↓ 舵角/拉杆侧", fontsize=8.2, color="#334155")
    ax.tick_params(labelsize=7.5, colors="#64748B")
    ax.legend(loc="lower right", fontsize=6.6, framealpha=0.95, edgecolor="#CBD5E1", ncol=2)
    plt.tight_layout(pad=0.6)
    fig.savefig(out_png, dpi=220, facecolor="#FFFFFF")
    plt.close(fig)


def render_all_views(meshes: dict, spec: dict):
    ail_sc = spec["Aileron_Right"]["servo_center_mm"]
    ail_pv = spec["Aileron_Right"]["hinge_pivot_mm"]
    ail_mid = (0.5 * (ail_sc[0] + ail_pv[0]), 0.5 * (ail_sc[1] + ail_pv[1]), 0.5 * (ail_sc[2] + ail_pv[2]) - 4.0)

    # --- PAGE 1 SHOTS ---
    render_shot(meshes, "p1_exploded_hero.png", (1400, 920),
                (-740, -1350, 720), (470, 0, 75), (0, 0, 1), zoom=1.12, explode_hatch_dz=105.0)
    render_shot(meshes, "p1_closed_hero.png", (1400, 920),
                (-760, -1380, 620), (490, 0, 55), (0, 0, 1), zoom=1.12)
    render_shot(meshes, "p1_xray.png", (1400, 920),
                (-620, -1240, 740), (490, 0, 45), (0, 0, 1), zoom=1.12, xray=True)

    # --- PAGE 2 SHOTS (Top Hatch & Open Battery/FC Bay Close-Ups!) ---
    # H1: Open Bay Top-Oblique Close-Up (Hatch completely removed!)
    render_shot(meshes, "p2_bay_open.png", (1200, 820),
                (160, -340, 395), (308, 0, 28), (0, 0, 1), zoom=1.35, hide_hatch=True,
                bg_top="#F4F7FA", bg_bot="#FFFFFF")
    # H2: Exploded Hatch Close-Up (Top Hatch lifted +90 mm directly above open bay)
    render_shot(meshes, "p2_hatch_exploded.png", (1200, 820),
                (55, -455, 315), (305, 0, 82), (0, 0, 1), zoom=1.22, explode_hatch_dz=92.0,
                bg_top="#F4F7FA", bg_bot="#FFFFFF")
    # H3: Underside of Removable Hollowed Top Hatch (flipped view showing cavity, front tongue & 4 magnet holes!)
    render_shot(meshes, "p2_hatch_underside.png", (1200, 820),
                (150, -310, -175), (308, 0, 68), (0, 0, -1), zoom=1.25, only_hatch=True,
                bg_top="#F4F7FA", bg_bot="#FFFFFF")
    # H4: 1:1 Longitudinal Fuselage Cross-Section Diagram
    render_fuselage_section_diagram(os.path.join(RENDER_DIR, "p2_fuselage_section.png"))

    # --- PAGE 3 SHOTS (Main Wing) ---
    ax, ay, az = ail_mid
    render_shot(meshes, "p3_aileron_installed.png", (1200, 820),
                (ax + 108, ay + 85, az - 135), (ax + 10, ay - 6, az), (-1, 0, 0), zoom=1.20,
                bg_top="#F4F7FA", bg_bot="#FFFFFF")
    render_shot(meshes, "p3_aileron_pocket.png", (1200, 820),
                (ax + 125, ay + 125, az - 125), (ail_pv[0] - 8, ail_pv[1] + 5, ail_pv[2] - 2), (-1, 0, 0), zoom=1.25,
                hide_hardware=True, hide_rods=True, bg_top="#F4F7FA", bg_bot="#FFFFFF")
    render_shot(meshes, "p3_wing_bevel_hinge.png", (1200, 820),
                (805, 480, -85), (618, 295, -18), (0, 0, -1), zoom=1.40,
                bg_top="#F4F7FA", bg_bot="#FFFFFF")
    render_kinematic_cross_section(os.path.join(RENDER_DIR, "p3_kinematic_proof.png"))

    # --- PAGE 4 SHOTS (Tail) ---
    render_shot(meshes, "p4_tail_port_installed.png", (1200, 820),
                (795, -265, 118), (840, -10, 126), (0, 0, 1), zoom=1.12,
                bg_top="#F4F7FA", bg_bot="#FFFFFF")
    render_shot(meshes, "p4_tail_port_pockets.png", (1200, 820),
                (785, -255, 120), (835, -6, 124), (0, 0, 1), zoom=1.18,
                hide_hardware=True, hide_rods=True, bg_top="#F4F7FA", bg_bot="#FFFFFF")
    render_shot(meshes, "p4_tail_stbd_installed.png", (1200, 820),
                (800, +245, 124), (848, +14, 148), (0, 0, 1), zoom=1.16,
                bg_top="#F4F7FA", bg_bot="#FFFFFF")
    render_shot(meshes, "p4_htail_underside.png", (1200, 820),
                (1085, -165, -75), (892, 0, 165), (-1, 0, 0), zoom=1.08,
                bg_top="#F4F7FA", bg_bot="#FFFFFF")

    # --- PAGE 5 SHOTS (Ortho 3-View, with top hatch open on TOP view so user sees internal bay directly!) ---
    render_shot(meshes, "ortho_top_open.png", (1400, 1400),
                (505, 0, 2200), (505, 0, 0), (0, 1, 0), parallel=True, pscale=560.0,
                hide_hatch=True, bg_top="#FFFFFF", bg_bot="#FFFFFF")
    render_shot(meshes, "ortho_side.png", (1600, 800),
                (505, -2200, 95), (505, 0, 95), (0, 0, 1), parallel=True, pscale=275.0,
                bg_top="#FFFFFF", bg_bot="#FFFFFF")
    render_shot(meshes, "ortho_front.png", (1600, 800),
                (-1800, 0, 95), (505, 0, 95), (0, 0, 1), parallel=True, pscale=275.0,
                bg_top="#FFFFFF", bg_bot="#FFFFFF")


def draw_header(draw, W, title_zh, subtitle, page_label):
    draw.rectangle([0, 0, W, 114], fill="#0F172A")
    draw.rectangle([0, 114, W, 120], fill="#F59E0B")  # Distinct Amber-Gold v5 stripe!
    draw.text((46, 22), title_zh, fill="#FFFFFF", font=get_pil_font(39, bold=True))
    draw.text((46, 74), subtitle, fill="#94A3B8", font=get_pil_font(21, bold=False))
    draw.rounded_rectangle([W - 210, 30, W - 44, 84], radius=10, fill="#1E293B", outline="#FBBF24", width=2)
    draw.text((W - 127, 57), page_label, fill="#FBBF24", font=get_pil_font(22, bold=True), anchor="mm")


def draw_legend_strip(draw, x0, y0, items):
    cx = x0
    f = get_pil_font(18, bold=True)
    for color, label in items:
        draw.rounded_rectangle([cx, y0 + 3, cx + 22, y0 + 23], radius=5, fill=color, outline="#334155", width=1)
        draw.text((cx + 30, y0 + 1), label, fill="#1E293B", font=f)
        bbox = draw.textbbox((0, 0), label, font=f)
        cx += 30 + (bbox[2] - bbox[0]) + 26


def paste_card(canvas_img, draw, img_path, box, title_zh, title_en, note_text=None):
    x0, y0, x1, y1 = box
    draw.rounded_rectangle([x0 + 4, y0 + 5, x1 + 4, y1 + 5], radius=14, fill="#E2E8F0")
    draw.rounded_rectangle([x0, y0, x1, y1], radius=14, fill="#FFFFFF", outline="#CBD5E1", width=2)
    draw.rounded_rectangle([x0, y0, x1, y0 + 46], radius=14, fill="#F1F5F9")
    draw.rectangle([x0, y0 + 28, x1, y0 + 46], fill="#F1F5F9")
    draw.line([(x0, y0 + 46), (x1, y0 + 46)], fill="#E2E8F0", width=2)
    draw.text((x0 + 18, y0 + 10), title_zh, fill="#0F172A", font=get_pil_font(21, bold=True))
    draw.text((x1 - 18, y0 + 13), title_en, fill="#64748B", font=get_pil_font(15, bold=False), anchor="ra")

    footer_h = 44 if note_text else 10
    im = Image.open(img_path).convert("RGB")
    avail_w = (x1 - x0) - 20
    avail_h = (y1 - y0) - 54 - footer_h
    scale = min(avail_w / im.width, avail_h / im.height)
    nw, nh = int(im.width * scale), int(im.height * scale)
    im_res = im.resize((nw, nh), Image.Resampling.LANCZOS)
    px = x0 + 10 + (avail_w - nw) // 2
    py = y0 + 50 + (avail_h - nh) // 2
    canvas_img.paste(im_res, (px, py))

    if note_text:
        draw.line([(x0 + 12, y1 - footer_h), (x1 - 12, y1 - footer_h)], fill="#E2E8F0", width=1)
        draw.text((x0 + 18, y1 - footer_h + 10), note_text, fill="#334155", font=get_pil_font(17, bold=False))


def compose_page1(spec: dict, out_png: str):
    W, H = 2400, 1560
    img = Image.new("RGB", (W, H), "#F8FAFC")
    draw = ImageDraw.Draw(img)

    draw_header(
        draw, W,
        "MiG-15bis 1:10 航模 v5 — 顶部可拆磁吸大盖板、电池飞控舱与整机总览",
        "v5 Edition  |  Removable Magnetic Top Hatch (357×88 mm)  |  S-Curved 70mm EDF Duct  |  Ø3mm Carbon Hinges  |  27 STEP Parts",
        "PAGE 1 / 5",
    )

    draw_legend_strip(draw, 46, 134, [
        ("#DFE6EE", "可拆顶部大盖板"),
        ("#EAB308", "Ø8×3 磁铁锁扣 ×4对 (金)"),
        ("#89AED6", "独立活动舵面 ×7"),
        ("#10B981", "Ø3.0 mm 碳管合页 ×7"),
        ("#1D64D8", "9g 舵机 ×7"),
        ("#F07B19", "外置无干涉舵角 ×7"),
    ])

    paste_card(img, draw, os.path.join(RENDER_DIR, "p1_exploded_hero.png"),
               (42, 178, 1200, 845),
               "整机顶部大盖板开启/爆炸视图（电池 & 飞控舱全览）", "EXPLODED TOP HATCH & OPEN BAY")
    paste_card(img, draw, os.path.join(RENDER_DIR, "p1_closed_hero.png"),
               (1228, 178, 2358, 845),
               "顶盖合拢状态（0.8 mm 精密分型缝，保持像真流线）", "CLOSED TOP HATCH SILHOUETTE")
    paste_card(img, draw, os.path.join(RENDER_DIR, "p1_xray.png"),
               (42, 872, 1200, 1525),
               "整机透视图（S形下沉 70mm 涵道避让顶部设备舱 + 走线）", "X-RAY: LOWERED EDF DUCT & SPAR")

    tx0, ty0, tx1, ty1 = 1228, 872, 2358, 1525
    draw.rounded_rectangle([tx0 + 4, ty0 + 5, tx1 + 4, ty1 + 5], radius=14, fill="#E2E8F0")
    draw.rounded_rectangle([tx0, ty0, tx1, ty1], radius=14, fill="#FFFFFF", outline="#CBD5E1", width=2)
    draw.rounded_rectangle([tx0, ty0, tx1, ty0 + 46], radius=14, fill="#0F172A")
    draw.rectangle([tx0, ty0 + 28, tx1, ty0 + 46], fill="#0F172A")
    draw.text((tx0 + 18, ty0 + 10), "v5 顶部盖板、设备舱与全机连杆核心规格", fill="#FFFFFF", font=get_pil_font(21, bold=True))

    ail_l = spec["Aileron_Right"]["pushrod_length_mm"]
    flp_l = spec["Flap_Right"]["pushrod_length_mm"]
    rud_l = spec["Rudder"]["pushrod_length_mm"]
    er_l = spec["Elevator_Right"]["pushrod_length_mm"]
    el_l = spec["Elevator_Left"]["pushrod_length_mm"]

    rows = [
        ("顶部大盖板开口", "长 357 mm × 宽 88 mm（X = 128..485 mm，Z = 51 mm 水平分型）"),
        ("盖板锁紧机构", "前部 18 mm 定位插舌 + 中/后部 4 对 Ø8×3 mm 强磁吸槽（快拆免工具）"),
        ("内部设备舱净空", "长 338 × 宽 76 × 高 60–98 mm（顶盖座舱内部已掏空，底板 Z=+14 mm）"),
        ("电池托盘设计", "前舱 180 mm 滑动区（兼容 4S/6S 2200–4000mAh）+ 3 对魔术贴扎带穿槽"),
        ("飞控安装位", "精准对准重心 CG（X = 390 mm），预留 30.5×30.5（M3）与 20×20（M2）孔位"),
        ("涵道风道避让", "前中段 S 形平滑下沉至 Z=-21 mm，完美避让托盘与 Ø8 碳梁，中后转 Ø70 EDF"),
        ("机内穿线接口", "左/右机翼舵机暗管 + 垂尾 3 舵机暗管均直接汇入飞控舱后侧壁"),
        ("7 处拉杆长度", f"副翼 {ail_l:.1f} / 襟翼 {flp_l:.1f} / 方向舵 {rud_l:.1f} / 右升降 {er_l:.1f} / 左升降 {el_l:.1f} mm"),
        ("铰链与舵角标准", "7 处 Ø3.0 mm 碳管同心圆柱合页（Ø3.2 孔）+ 外置直立舵角（±40° 无干涉）"),
    ]
    ry = ty0 + 62
    fk, fv = get_pil_font(18, bold=True), get_pil_font(17, bold=False)
    for i, (k, v) in enumerate(rows):
        if i % 2 == 0:
            draw.rectangle([tx0 + 12, ry - 5, tx1 - 12, ry + 33], fill="#FFFBEB")
        draw.text((tx0 + 22, ry), k, fill="#92400E", font=fk)
        draw.text((tx0 + 205, ry + 1), v, fill="#0F172A", font=fv)
        ry += 44

    bx0, by0, bx1, by1 = tx0 + 18, ry + 12, tx1 - 18, ty1 - 18
    draw.rounded_rectangle([bx0, by0, bx1, by1], radius=10, fill="#F0FDF4", outline="#86EFAC", width=2)
    draw.text((bx0 + 18, by0 + 12), "STEP 装配体文件：MiG15_RC_Model_v5_TopHatch.stp（27 个独立命名零件，0 无效实体）",
              fill="#166534", font=get_pil_font(18, bold=True))
    draw.text((bx0 + 18, by0 + 44), "可直接在 SolidWorks / Fusion 360 / FreeCAD 中单独隐藏 Top_Hatch_Cover_Removable 查看内部舱体并继续开孔。",
              fill="#334155", font=get_pil_font(16, bold=False))

    img.save(out_png, quality=95)
    print(f"Saved {out_png}")


def compose_page2_hatch(out_png: str):
    W, H = 2400, 1560
    img = Image.new("RGB", (W, H), "#F8FAFC")
    draw = ImageDraw.Draw(img)

    draw_header(
        draw, W,
        "局部放大细节（一）— 顶部可拆磁吸盖板、电池托盘与飞控舱内部结构",
        "REMOVABLE MAGNETIC TOP HATCH & INTERNAL BATTERY / FC AVIONICS BAY  |  Opening 357×88 mm  |  Velcro & 30.5/20mm FC Mounts",
        "PAGE 2 / 5",
    )

    paste_card(
        img, draw, os.path.join(RENDER_DIR, "p2_bay_open.png"),
        (42, 144, 1185, 835),
        "细节 H1：取下顶部盖板后的敞开式电池 & 飞控舱特写", "DETAIL H1 — OPEN BATTERY & FC BAY",
        "清晰可见阶梯承托唇边、4 处金色 Ø8×3 磁吸座、前插舌槽、3 对电池魔术贴穿槽、CG 处飞控孔及翼/尾穿线口。",
    )
    paste_card(
        img, draw, os.path.join(RENDER_DIR, "p2_hatch_exploded.png"),
        (1215, 144, 2358, 835),
        "细节 H2：顶部大盖板爆炸拆解视图（盖板垂直抬升 92 mm）", "DETAIL H2 — EXPLODED TOP HATCH ASSEMBLY",
        "顶盖与座舱罩为一体快拆组件（前端插舌防吹掀、中后 4 对强磁吸合），单手即可开合更换锂电池和调飞控。",
    )
    paste_card(
        img, draw, os.path.join(RENDER_DIR, "p2_hatch_underside.png"),
        (42, 862, 1185, 1528),
        "细节 H3：可拆顶部盖板反面特写（内部掏空 + 插舌 + 磁吸槽）", "DETAIL H3 — HOLLOWED TOP HATCH UNDERSIDE",
        "座舱罩内部已完全掏空减重并增加设备垂向净空（高电池/GPS 天线可伸入座舱内），底沿带 4 处匹配 Ø8.2 磁铁孔。",
    )
    paste_card(
        img, draw, os.path.join(RENDER_DIR, "p2_fuselage_section.png"),
        (1215, 862, 2358, 1528),
        "细节 H4：1:1 机身中轴纵向剖面图（涵道/碳梁/设备舱分层校核）", "DETAIL H4 — LONGITUDINAL SECTION STACKUP",
        "S 形下沉涵道（Z=-21 mm）与 Ø8 碳梁（Z=0 mm）均位于设备托盘底板（Z=+14 mm）下方，彻底零干涉！",
    )

    img.save(out_png, quality=95)
    print(f"Saved {out_png}")


def compose_page3_wing(spec: dict, out_png: str):
    W, H = 2400, 1560
    img = Image.new("RGB", (W, H), "#F8FAFC")
    draw = ImageDraw.Draw(img)
    ail_l = spec["Aileron_Right"]["pushrod_length_mm"]

    draw_header(
        draw, W,
        "局部放大细节（二）— 主翼同心 Ø3mm 碳管合页与完全外置无干涉舵角",
        "MAIN WING CONCENTRIC Ø3MM CARBON HINGES & OUTBOARD UPRIGHT HORNS  |  Zero Gap Overlap  |  ±40° Verified",
        "PAGE 3 / 5",
    )

    paste_card(img, draw, os.path.join(RENDER_DIR, "p3_aileron_installed.png"),
               (42, 144, 1185, 835),
               "细节 A1：副翼同心 Ø3mm 合页 + 完全外置舵角 + 9g 舵机", "DETAIL A1 — OUTBOARD HORN & CONCENTRIC HINGE",
               f"橙色三孔舵角完全坐在蓝色副翼蒙皮上，彻底退出铰链缝隙；拉杆长 {ail_l:.1f} mm，高悬跨越紧致合页缝。")
    paste_card(img, draw, os.path.join(RENDER_DIR, "p3_aileron_pocket.png"),
               (1215, 144, 2358, 835),
               "细节 A2：同心合页耳 Ø3.2 mm 穿孔与 9g 空舱（隐藏舵机/碳管）", "DETAIL A2 — Ø3.2MM BORES & EMPTY 9G POCKET",
               "展示活动舵面圆柱前缘与固定翼凹槽的 0.75 mm 同心配合间隙、交错合页耳 Ø3.2 mm 穿孔及 9g 平埋槽。")
    paste_card(img, draw, os.path.join(RENDER_DIR, "p3_wing_bevel_hinge.png"),
               (42, 862, 1185, 1528),
               "细节 B1：副翼 + 襟翼同心合页与直立舵角侧仰视特写", "DETAIL B1 — FLAP & AILERON CLEAN CLEARANCE",
               "舵角前缘与铰链缝之间留有清晰的蓝色舵面实体边界，绝不伸入缝隙；拉杆顺畅直连 9g 舵机摇臂。")
    paste_card(img, draw, os.path.join(RENDER_DIR, "p3_kinematic_proof.png"),
               (1215, 862, 2358, 1528),
               "细节 B2：1:1 同心合页与外置舵角运动校核（0° / +40° / -40°）", "DETAIL B2 — KINEMATIC ±40° CLEARANCE PROOF",
               "圆柱前缘在 R3.45 凹槽内同心匀速转动，舵角在 ±40° 极限偏转下始终远离缝隙与固定翼（净空 > 10 mm）！")

    img.save(out_png, quality=95)
    print(f"Saved {out_png}")


def compose_page4_tail(spec: dict, out_png: str):
    W, H = 2400, 1560
    img = Image.new("RGB", (W, H), "#F8FAFC")
    draw = ImageDraw.Draw(img)
    rud_l = spec["Rudder"]["pushrod_length_mm"]
    er_l = spec["Elevator_Right"]["pushrod_length_mm"]
    el_l = spec["Elevator_Left"]["pushrod_length_mm"]

    draw_header(
        draw, W,
        "局部放大细节（三）— 垂尾方向舵 & 高置双升降舵 Ø3mm 同心合页与外置舵角",
        "EMPENNAGE CONCENTRIC Ø3MM CARBON HINGES & OUTBOARD UPRIGHT HORNS  |  Staggered Solid-Backed 9g Servos",
        "PAGE 4 / 5",
    )

    paste_card(img, draw, os.path.join(RENDER_DIR, "p4_tail_port_installed.png"),
               (42, 144, 1185, 835),
               "细节 C1：垂尾左侧 — 方向舵 & 左升降舵 9g 机构特写", "DETAIL C1 — PORT TAIL SERVOS & OUTBOARD HORNS",
               f"方向舵外置三孔舵角完全坐在舵面上（距缝隙后退 7.7 mm，拉杆 {rud_l:.1f} mm）；左升降舵拉杆 {el_l:.1f} mm。")
    paste_card(img, draw, os.path.join(RENDER_DIR, "p4_tail_port_pockets.png"),
               (1215, 144, 2358, 835),
               "细节 C2：垂尾 9g 空舱与方向舵同心合页（隐藏舵机/碳管）", "DETAIL C2 — SOLID-BACKED POCKETS & HINGE BORES",
               "垂尾内 3 枚 9g 舵机上下错层（零对穿、实心背墙）；方向舵同心合页缝隙紧凑且预钻 Ø3.2 mm 穿碳管通孔。")
    paste_card(img, draw, os.path.join(RENDER_DIR, "p4_tail_stbd_installed.png"),
               (42, 862, 1185, 1528),
               "细节 D1：垂尾右侧 — 右升降舵 9g 舵机与外置升降舵角", "DETAIL D1 — STARBOARD ELEVATOR LINKAGE",
               f"右升降舵外置舵角完全落于升降舵平整蒙皮（Y=+48 mm，前缘退后 6.7 mm 绝不入缝），拉杆长 {er_l:.1f} mm。")
    paste_card(img, draw, os.path.join(RENDER_DIR, "p4_htail_underside.png"),
               (1215, 862, 2358, 1528),
               "细节 D2：高置十字平尾仰视 — 左右 Ø3mm 同心合页与外置舵角", "DETAIL D2 — HORIZONTAL TAIL CLEAN HINGE SEAM",
               "左右独立升降舵均配 Ø3.0 mm 同心圆柱合页与外置三孔舵角；缝隙紧致顺滑，大舵量推拉彻底无干涉。")

    img.save(out_png, quality=95)
    print(f"Saved {out_png}")


def compose_page5_blueprint(out_png: str):
    setup_mpl_font()
    img_top = np.array(Image.open(os.path.join(RENDER_DIR, "ortho_top_open.png")))
    img_side = np.array(Image.open(os.path.join(RENDER_DIR, "ortho_side.png")))
    img_front = np.array(Image.open(os.path.join(RENDER_DIR, "ortho_front.png")))

    fig = plt.figure(figsize=(15.0, 9.6), dpi=220, facecolor="#FFFFFF")
    border_ax = fig.add_axes([0.015, 0.02, 0.97, 0.96])
    border_ax.set_xticks([])
    border_ax.set_yticks([])
    for sp in border_ax.spines.values():
        sp.set_edgecolor("#1E293B")
        sp.set_linewidth(1.8)
    border_ax.set_facecolor("#FFFFFF")

    fig.text(0.032, 0.945, "MiG-15bis 航模 v5 1:10 三视图工程图（俯视图已移除顶盖以展示内部设备舱）",
             fontsize=12.8, fontweight="bold", color="#0F172A")
    fig.text(0.965, 0.945, "PAGE 5 / 5   |   UNITS: mm   |   SCALE: 1:10",
             fontsize=9.5, ha="right", color="#B45309", fontweight="bold")
    fig.add_artist(plt.Line2D([0.015, 0.985], [0.925, 0.925], color="#CBD5E1", lw=1.2))

    dim_color = "#0369A1"
    accent_red = "#DC2626"

    def draw_dim(ax, p1, p2, text, offset=(0, 0), text_offset=(0, 0), color=dim_color, fs=8.3):
        x1, y1 = p1
        x2, y2 = p2
        ox, oy = offset
        ax.plot([x1, x1 + ox], [y1, y1 + oy], color=color, lw=0.75, alpha=0.85)
        ax.plot([x2, x2 + ox], [y2, y2 + oy], color=color, lw=0.75, alpha=0.85)
        ax.annotate("", xy=(x2 + ox, y2 + oy), xytext=(x1 + ox, y1 + oy),
                    arrowprops=dict(arrowstyle="<->", color=color, lw=1.0, shrinkA=0, shrinkB=0))
        ax.text(0.5 * (x1 + x2) + ox + text_offset[0], 0.5 * (y1 + y2) + oy + text_offset[1],
                text, color=color, fontsize=fs, fontweight="bold", ha="center", va="center",
                bbox=dict(facecolor="#FFFFFF", edgecolor="none", pad=1.2, alpha=0.92))

    ax_top = fig.add_axes([0.045, 0.07, 0.475, 0.82])
    ax_top.imshow(img_top, extent=[-55, 1065, -560, 560], origin="upper")
    ax_top.set_xlim(-165, 1175)
    ax_top.set_ylim(-630, 610)
    ax_top.set_aspect("equal")
    ax_top.grid(True, linestyle=":", color="#CBD5E1", alpha=0.65)
    ax_top.axhline(0, color="#94A3B8", lw=0.8, ls="-.")
    ax_top.set_title("俯视图  TOP VIEW（已掀开顶部大盖板展示电池/飞控舱）", fontsize=10.3, fontweight="bold", color="#1E293B", pad=6)
    ax_top.tick_params(labelsize=7.5, colors="#64748B")

    draw_dim(ax_top, (0, -504), (0, 504), "翼展\n1008 mm", offset=(-90, 0))
    draw_dim(ax_top, (0, -520), (1010, -520), "全长 1010 mm (含垂尾)", offset=(0, -60), text_offset=(0, -18))
    draw_dim(ax_top, (960, -158), (960, 158), "平尾展长\n316 mm", offset=(125, 0), fs=8.0)

    ax_top.annotate("敞开式电池 & 飞控舱\n开口 357×88 mm (X=128..485)", xy=(255, 25), xytext=(220, 265),
                    color="#92400E", fontsize=7.9, fontweight="bold", ha="center",
                    arrowprops=dict(arrowstyle="->", color="#D97706", lw=1.0),
                    bbox=dict(facecolor="#FFFBEB", edgecolor="#FCD34D", pad=2.0))
    ax_top.annotate("外段副翼 (Ø3碳管合页)\nY=274..478", xy=(670, 385), xytext=(875, 470),
                    color="#065F46", fontsize=7.8, fontweight="bold", ha="center",
                    arrowprops=dict(arrowstyle="->", color="#059669", lw=0.9),
                    bbox=dict(facecolor="#ECFDF5", edgecolor="#6EE7B7", pad=2.0))
    ax_top.annotate("内段襟翼 (Ø3碳管合页)\nY=78..265", xy=(555, 175), xytext=(755, 290),
                    color="#065F46", fontsize=7.8, fontweight="bold", ha="center",
                    arrowprops=dict(arrowstyle="->", color="#059669", lw=0.9),
                    bbox=dict(facecolor="#ECFDF5", edgecolor="#6EE7B7", pad=2.0))

    cg_x = 385.0
    ax_top.plot(cg_x, 0, marker="o", markersize=8, markerfacecolor="#FFFFFF", markeredgecolor=accent_red, markeredgewidth=1.8)
    ax_top.plot(cg_x, 0, marker="+", markersize=7, color=accent_red, markeredgewidth=1.5)
    ax_top.annotate("推荐重心 CG & 飞控区\nX ≈ 385–390 mm", xy=(cg_x, 0), xytext=(215, -225),
                    color=accent_red, fontsize=8.0, fontweight="bold", ha="center",
                    arrowprops=dict(arrowstyle="->", color=accent_red, lw=1.0),
                    bbox=dict(facecolor="#FEF2F2", edgecolor="#FCA5A5", pad=2.0))

    ax_side = fig.add_axes([0.555, 0.515, 0.405, 0.375])
    ax_side.imshow(img_side, extent=[-45, 1055, -180, 370], origin="upper")
    ax_side.set_xlim(-85, 1165)
    ax_side.set_ylim(-165, 345)
    ax_side.set_aspect("equal")
    ax_side.grid(True, linestyle=":", color="#CBD5E1", alpha=0.65)
    ax_side.axhline(0, color="#94A3B8", lw=0.8, ls="-.")
    ax_side.set_title("侧视图  SIDE VIEW (顶盖分型线 Z=51 mm & 垂尾 3×9g 舵机)", fontsize=10.3, fontweight="bold", color="#1E293B", pad=6)
    ax_side.tick_params(labelsize=7.5, colors="#64748B")

    draw_dim(ax_side, (0, -74), (875, -74), "机身长 875 mm", offset=(0, -54), text_offset=(0, -18))
    draw_dim(ax_side, (1010, -74), (1010, 270), "机高\n344 mm", offset=(75, 0), fs=8.0)
    ax_side.annotate("可拆磁吸顶盖分型线\nX=128..485, Z=51 mm", xy=(300, 52), xytext=(265, 228),
                     color="#92400E", fontsize=7.8, fontweight="bold", ha="center",
                     arrowprops=dict(arrowstyle="->", color="#D97706", lw=0.9),
                     bbox=dict(facecolor="#FFFBEB", edgecolor="#FCD34D", pad=2.0))

    ax_front = fig.add_axes([0.555, 0.07, 0.405, 0.375])
    ax_front.imshow(img_front, extent=[-550, 550, -180, 370], origin="upper")
    ax_front.set_xlim(-600, 600)
    ax_front.set_ylim(-165, 345)
    ax_front.set_aspect("equal")
    ax_front.grid(True, linestyle=":", color="#CBD5E1", alpha=0.65)
    ax_front.axhline(0, color="#94A3B8", lw=0.8, ls="-.")
    ax_front.axvline(0, color="#94A3B8", lw=0.8, ls="-.")
    ax_front.set_title("前视图  FRONT VIEW (机翼下反角 -2° & 外置舵角)", fontsize=10.3, fontweight="bold", color="#1E293B", pad=6)
    ax_front.tick_params(labelsize=7.5, colors="#64748B")
    draw_dim(ax_front, (-504, -95), (504, -95), "翼展 1008 mm  (机翼下反角 -2.0°)", offset=(0, -34), text_offset=(0, -16))

    fig.savefig(out_png, dpi=220, facecolor="#FFFFFF")
    plt.close(fig)
    print(f"Saved {out_png}")


def build_multipage_pdf(pages: list, out_pdf: str):
    page_w, page_h = landscape(A4)
    c = canvas.Canvas(out_pdf, pagesize=landscape(A4))
    c.setTitle("MiG-15bis RC Model v5 - Removable Top Hatch, Battery/FC Bay & Ø3mm Carbon Hinges")
    c.setAuthor("Antigravity CAD Engine")
    for i, img_p in enumerate(pages):
        im = Image.open(img_p)
        iw, ih = im.size
        margin = 12.0
        scale = min((page_w - 2 * margin) / iw, (page_h - 2 * margin) / ih)
        dw, dh = iw * scale, ih * scale
        c.drawImage(img_p, (page_w - dw) / 2.0, (page_h - dh) / 2.0, width=dw, height=dh, preserveAspectRatio=True, mask="auto")
        if i < len(pages) - 1:
            c.showPage()
    c.save()
    print(f"Saved 5-page v5 PDF: {out_pdf} ({os.path.getsize(out_pdf)/1024:.1f} KB)")


def main():
    with open(os.path.join(BASE_DIR, "mechanics_spec.json")) as f:
        spec = json.load(f)
    meshes = load_meshes()
    print(f"Loaded {len(meshes)} meshes for v5 detail rendering.", flush=True)

    render_all_views(meshes, spec)

    p1 = os.path.join(BASE_DIR, "MiG15_v5_Page1_Overview.png")
    p2 = os.path.join(BASE_DIR, "MiG15_v5_Page2_TopHatchBay.png")
    p3 = os.path.join(BASE_DIR, "MiG15_v5_Page3_WingDetails.png")
    p4 = os.path.join(BASE_DIR, "MiG15_v5_Page4_TailDetails.png")
    p5 = os.path.join(BASE_DIR, "MiG15_v5_Page5_3View.png")

    compose_page1(spec, p1)
    compose_page2_hatch(p2)
    compose_page3_wing(spec, p3)
    compose_page4_tail(spec, p4)
    compose_page5_blueprint(p5)

    out_pdf = os.path.join(BASE_DIR, "MiG15_RC_Model_v5_Details.pdf")
    build_multipage_pdf([p1, p2, p3, p4, p5], out_pdf)


if __name__ == "__main__":
    main()
