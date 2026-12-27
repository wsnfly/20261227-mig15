#!/usr/bin/env python3
"""
3D Vortex Lattice Method (VLM) + Low-Re Viscous + Optimal Efficiency & Maneuver Solver
for the 1.30 m (1300 mm) Wingspan MiG-15bis RC EDF Jet.

Evaluates BOTH engineering interpretations of "1.3 m wingspan" with exact 3D VLM physics:
  1) Case A — Span-Extended High-AR Variant ("1.3m 仅加长机翼 / 高展弦比长航版"):
       - Wingspan b = 1300 mm (AR = 6.51, S = 0.2595 m^2), original 875 mm fuselage & 70 mm 6S EDF, AUW = 1.65 kg
       - Baseline (v5 twist -1.5°, htail 0°) vs Optimized (washout -4.5°, 12% tip, tuned CG & H-tail)
  2) Case B — Uniformly Scaled 1:7.75 Scale Variant ("1.3m 等比例放大整机 / 90mm涵道版"):
       - All dimensions scaled ×1.2897 (b = 1300 mm, L_fuse = 1128.5 mm, AR = 5.05, S = 0.3347 m^2)
       - 90 mm 6S/8S EDF (T0 = 36 N, V_jet = 74 m/s, Ø75 mm exit), AUW = 2.80 kg
       - Baseline (v5 scaled) vs Optimized (v6 aero package scaled)

Exports:
  - /home/antigravity/mig15_rc_model/aero_results_1300.json
  - /home/antigravity/mig15_rc_model/aero_summary_1300.csv
"""

import csv
import json
import math
import os
import sys
import numpy as np

sys.path.insert(0, "/home/antigravity/mig15_rc_model")
import aero_solver as A

OUT_DIR = "/home/antigravity/mig15_rc_model"
RHO = A.RHO
MU = A.MU
A_SOUND = A.A_SOUND
G_ACCEL = A.G_ACCEL
SCALE_1300 = 1300.0 / 1008.0  # 1.28968254


def make_geom_functions(variant: str, washout_deg: float, root_inc_deg: float, htail_inc_deg: float,
                        htail_span_mult: float = 1.0):
    """
    Return (wing_fn, htail_fn, vtail_fn, params_dict) for either:
      - 'stretch': b = 1300 mm wing on original 875 mm fuselage (high-AR efficiency mod)
      - 'scale':   uniformly scaled ×1.2897 whole aircraft (b = 1300 mm, L_fuse = 1128.5 mm)
    """
    if variant == "stretch":
        s_w = 1.0
        y_tip_start = 626.0
        y_tip_end = 650.0
        c_root, c_tip = 270.0, 136.0
        x_qc_root = 298.0
        z_wing_root = -4.0
        # Fuselage & tails stay at 1:10 scale (with optional htail_span_mult for optimized stretch!)
        s_body = 1.0
        h_tip_start = 148.0 * htail_span_mult
        h_tip_end = 158.0 * htail_span_mult
        h_c_root = 124.0 * (0.5 + 0.5 * htail_span_mult)
        h_c_tip = 64.0 * (0.5 + 0.5 * htail_span_mult)
        h_x_le_root = 780.0
        h_z = 174.0
        v_z0, v_z1, v_ztop = 35.0, 256.0, 270.0
        v_x0, v_x1 = 595.0, 902.0
        v_c0, v_c1 = 275.0, 108.0
        flap_span = (78.0, 320.0)
        ail_span = (330.0, 616.0)
        ele_span = (16.0, 146.0 * htail_span_mult)
        rud_span = (68.0, 252.0)
        fuse_exp_y = 0.068
    else:  # 'scale'
        s = SCALE_1300
        y_tip_start = 485.0 * s
        y_tip_end = 504.0 * s  # = 650.0 mm
        c_root, c_tip = 270.0 * s, 136.0 * s
        x_qc_root = 298.0 * s
        z_wing_root = -4.0 * s
        s_body = s
        h_tip_start = 148.0 * s * htail_span_mult
        h_tip_end = 158.0 * s * htail_span_mult
        h_c_root = 124.0 * s
        h_c_tip = 64.0 * s
        h_x_le_root = 780.0 * s
        h_z = 174.0 * s
        v_z0, v_z1, v_ztop = 35.0 * s, 256.0 * s, 270.0 * s
        v_x0, v_x1 = 595.0 * s, 902.0 * s
        v_c0, v_c1 = 275.0 * s, 108.0 * s
        flap_span = (78.0 * s, 265.0 * s)
        ail_span = (274.0 * s, 478.0 * s)
        ele_span = (16.0 * s, 146.0 * s * htail_span_mult)
        rud_span = (68.0 * s, 252.0 * s)
        fuse_exp_y = 0.068 * s

    def wing_fn(y_abs_m: float):
        y_abs = y_abs_m * 1000.0
        anhedral_rad = math.radians(-2.0)
        sweep_qc_rad = math.radians(35.0)
        if y_abs <= y_tip_start:
            frac = y_abs / y_tip_start
            chord = c_root + (c_tip - c_root) * frac
            x_qc = x_qc_root + y_abs * math.tan(sweep_qc_rad)
            x_le = x_qc - 0.25 * chord
            z_le = z_wing_root + y_abs * math.tan(anhedral_rad)
            t = 0.115 - 0.015 * frac
            m = 0.020
            inc = root_inc_deg + washout_deg * frac
        else:
            u = min((y_abs - y_tip_start) / max(y_tip_end - y_tip_start, 1e-6), 1.0)
            scale = math.sqrt(max(1.0 - 0.82 * u * u, 0.18))
            x_qc_base = x_qc_root + y_tip_start * math.tan(sweep_qc_rad)
            x_qc = x_qc_base + (y_abs - y_tip_start) * math.tan(sweep_qc_rad) * 0.55
            chord = c_tip * scale
            x_le = x_qc - 0.25 * chord
            z_le = z_wing_root + y_abs * math.tan(anhedral_rad)
            t = 0.100 * (0.65 + 0.35 * scale)
            m = 0.020 * scale
            inc = root_inc_deg + washout_deg
        return x_le / 1000.0, z_le / 1000.0, chord / 1000.0, m, 0.40, t, inc

    def htail_fn(y_abs_m: float):
        y_abs = y_abs_m * 1000.0
        sweep_le_rad = math.radians(40.0)
        if y_abs <= h_tip_start:
            frac = y_abs / h_tip_start
            chord = h_c_root + (h_c_tip - h_c_root) * frac
            x_le = h_x_le_root + y_abs * math.tan(sweep_le_rad)
            t = 0.095 - 0.010 * frac
        else:
            u = min((y_abs - h_tip_start) / max(h_tip_end - h_tip_start, 1e-6), 1.0)
            scale = math.sqrt(max(1.0 - 0.80 * u * u, 0.20))
            x_qc_base = h_x_le_root + h_tip_start * math.tan(sweep_le_rad) + 0.25 * h_c_tip
            x_qc = x_qc_base + (y_abs - h_tip_start) * math.tan(sweep_le_rad) * 0.55
            chord = h_c_tip * scale
            x_le = x_qc - 0.25 * chord
            t = 0.085 * (0.70 + 0.30 * scale)
        return x_le / 1000.0, h_z / 1000.0, chord / 1000.0, 0.0, 0.40, t, htail_inc_deg

    def vtail_fn(z_m: float):
        z = z_m * 1000.0
        frac = max(0.0, min(1.0, (z - v_z0) / (v_z1 - v_z0)))
        x_le = v_x0 + (v_x1 - v_x0) * frac
        chord = v_c0 + (v_c1 - v_c0) * frac
        t = 0.095 + (0.085 - 0.095) * frac
        return x_le / 1000.0, chord / 1000.0, t

    params = {
        "variant": variant,
        "s_body": s_body,
        "b_half_m": y_tip_end / 1000.0,
        "y_tip_start_m": y_tip_start / 1000.0,
        "c_root_m": c_root / 1000.0,
        "c_tip_m": c_tip / 1000.0,
        "x_qc_root_m": x_qc_root / 1000.0,
        "h_half_m": h_tip_end / 1000.0,
        "h_tip_start_m": h_tip_start / 1000.0,
        "h_z_m": h_z / 1000.0,
        "v_z0_m": v_z0 / 1000.0,
        "v_ztop_m": v_ztop / 1000.0,
        "flap_span_m": (flap_span[0] / 1000.0, flap_span[1] / 1000.0),
        "ail_span_m": (ail_span[0] / 1000.0, ail_span[1] / 1000.0),
        "ele_span_m": (ele_span[0] / 1000.0, ele_span[1] / 1000.0),
        "rud_span_m": (rud_span[0] / 1000.0, rud_span[1] / 1000.0),
        "fuse_exp_y_m": fuse_exp_y,
    }
    return wing_fn, htail_fn, vtail_fn, params


def compute_ref_geom_1300(wing_fn, htail_fn, vtail_fn, params):
    b_half = params["b_half_m"]
    ys = np.linspace(0.0, b_half, 601)
    ch = np.array([wing_fn(y)[2] for y in ys])
    xle = np.array([wing_fn(y)[0] for y in ys])
    s_half = np.trapezoid(ch, ys)
    S_ref = 2.0 * s_half
    b_ref = 2.0 * b_half
    AR = b_ref ** 2 / S_ref
    mac = np.trapezoid(ch ** 2, ys) / s_half
    x_le_mac = np.trapezoid(xle * ch, ys) / s_half
    y_mac = np.trapezoid(ys * ch, ys) / s_half
    x_qc_mac = x_le_mac + 0.25 * mac

    ys_exp = np.linspace(params["fuse_exp_y_m"], b_half, 400)
    S_wing_exp = 2.0 * np.trapezoid(np.array([wing_fn(y)[2] for y in ys_exp]), ys_exp)

    yh = np.linspace(0.0, params["h_half_m"], 200)
    ch_h = np.array([htail_fn(y)[2] for y in yh])
    xle_h = np.array([htail_fn(y)[0] for y in yh])
    S_h = 2.0 * np.trapezoid(ch_h, yh)
    mac_h = np.trapezoid(ch_h ** 2, yh) / np.trapezoid(ch_h, yh)
    x_qc_h = np.trapezoid((xle_h + 0.25 * ch_h) * ch_h, yh) / np.trapezoid(ch_h, yh)
    l_h = x_qc_h - x_qc_mac
    V_H = (S_h * l_h) / (S_ref * mac)

    zv = np.linspace(params["v_z0_m"], params["v_ztop_m"], 200)
    ch_v = np.array([vtail_fn(z)[1] for z in zv])
    xle_v = np.array([vtail_fn(z)[0] for z in zv])
    S_v = np.trapezoid(ch_v, zv)
    x_qc_v = np.trapezoid((xle_v + 0.25 * ch_v) * ch_v, zv) / S_v
    l_v = x_qc_v - x_qc_mac
    V_V = (S_v * l_v) / (S_ref * b_ref)

    s_b = params["s_body"]
    base_ref = A.compute_reference_geometry()
    fuse_st = (np.array(base_ref["fuse_stations"]) * s_b).tolist()
    return {
        "S_ref_m2": float(S_ref),
        "S_wing_exp_m2": float(S_wing_exp),
        "b_m": float(b_ref),
        "AR": float(AR),
        "MAC_m": float(mac),
        "x_le_MAC_m": float(x_le_mac),
        "x_qc_MAC_m": float(x_qc_mac),
        "y_MAC_m": float(y_mac),
        "S_h_m2": float(S_h),
        "MAC_h_m": float(mac_h),
        "x_qc_h_m": float(x_qc_h),
        "l_h_m": float(l_h),
        "V_H": float(V_H),
        "S_v_m2": float(S_v),
        "x_qc_v_m": float(x_qc_v),
        "l_v_m": float(l_v),
        "V_V": float(V_V),
        "L_fuse_m": float(base_ref["L_fuse_m"] * s_b),
        "D_fuse_max_m": float(base_ref["D_fuse_max_m"] * s_b),
        "fineness_ratio": float(base_ref["fineness_ratio"]),
        "S_wet_fuse_m2": float(base_ref["S_wet_fuse_m2"] * (s_b ** 2)),
        "fuse_stations": fuse_st,
    }


class VLM1300(A.VLMPanelModel):
    def __init__(self, wing_fn, htail_fn, vtail_fn, params):
        self.wing_fn = wing_fn
        self.htail_fn = htail_fn
        self.vtail_fn = vtail_fn
        self.params = params
        self.panels = []
        self._build_custom_mesh()
        self._precompute_aic()

    def _build_custom_mesh(self):
        p = self.params
        b_h = p["b_half_m"]
        f0, f1 = p["flap_span_m"]
        a0, a1 = p["ail_span_m"]
        y_pos = np.unique(np.round(np.array([
            0.0, 0.042 * p["s_body"], f0, 0.5 * (f0 + f1), f1, a0,
            a0 + 0.25 * (a1 - a0), a0 + 0.50 * (a1 - a0), a0 + 0.75 * (a1 - a0),
            a1, p["y_tip_start_m"], 0.5 * (p["y_tip_start_m"] + b_h), b_h
        ]), 5))
        y_wing = np.concatenate([-y_pos[:0:-1], y_pos])
        self._add_lifting_surface_custom("wing", y_wing, self.wing_fn, 4, False)

        e0, e1 = p["ele_span_m"]
        yh_pos = np.unique(np.round(np.array([
            0.0, e0, e0 + 0.33 * (e1 - e0), e0 + 0.67 * (e1 - e0), e1, p["h_half_m"]
        ]), 5))
        y_htail = np.concatenate([-yh_pos[:0:-1], yh_pos])
        self._add_lifting_surface_custom("htail", y_htail, self.htail_fn, 3, False)

        r0, r1 = p["rud_span_m"]
        z_vt = np.unique(np.round(np.array([
            p["v_z0_m"], r0, r0 + 0.28 * (r1 - r0), p["h_z_m"], r0 + 0.75 * (r1 - r0), r1, p["v_ztop_m"]
        ]), 5))
        self._add_lifting_surface_custom("vtail", z_vt, self.vtail_fn, 3, True)

        self.N = len(self.panels)
        self.A = np.array([q["A"] for q in self.panels])
        self.B = np.array([q["B"] for q in self.panels])
        self.C = np.array([q["C"] for q in self.panels])
        self.V_mid = np.array([q["V_mid"] for q in self.panels])
        self.n_hat = np.array([q["n_hat"] for q in self.panels])
        self.n_geom = np.array([q["n_geom"] for q in self.panels])
        self.t_ch = np.array([q["t_ch"] for q in self.panels])
        self.area = np.array([q["area"] for q in self.panels])
        self.dl = self.B - self.A

    def _add_lifting_surface_custom(self, surface_name, edges, section_fn, n_chord, is_vertical):
        p = self.params
        f0, f1 = p["flap_span_m"]
        a0, a1 = p["ail_span_m"]
        e0, e1 = p["ele_span_m"]
        r0, r1 = p["rud_span_m"]
        xc_edges = np.linspace(0.0, 1.0, n_chord + 1)
        for i in range(len(edges) - 1):
            s0, s1 = edges[i], edges[i + 1]
            sm = 0.5 * (s0 + s1)
            if not is_vertical:
                xle0, zle0, c0, m0, p0, t0, inc0 = section_fn(abs(s0))
                xle1, zle1, c1, m1, p1, t1, inc1 = section_fn(abs(s1))
                xlem, zlem, cm, mm, pm, tm, incm = section_fn(abs(sm))
                inc0_r, inc1_r = math.radians(inc0), math.radians(inc1)
                for j in range(n_chord):
                    xf0, xf1 = xc_edges[j], xc_edges[j + 1]
                    xf_v = xf0 + 0.25 * (xf1 - xf0)
                    xf_c = xf0 + 0.75 * (xf1 - xf0)

                    def pt(y_s, xle, zle, ch, inc_r, xf):
                        dx = (xf - 0.25) * ch
                        return np.array([xle + 0.25 * ch + dx * math.cos(inc_r), y_s, zle - dx * math.sin(inc_r)])

                    A_p = pt(s0, xle0, zle0, c0, inc0_r, xf_v)
                    B_p = pt(s1, xle1, zle1, c1, inc1_r, xf_v)
                    p00 = pt(s0, xle0, zle0, c0, inc0_r, xf0)
                    p10 = pt(s1, xle1, zle1, c1, inc1_r, xf0)
                    p01 = pt(s0, xle0, zle0, c0, inc0_r, xf1)
                    p11 = pt(s1, xle1, zle1, c1, inc1_r, xf1)
                    C_pt = 0.5 * (pt(s0, xle0, zle0, c0, inc0_r, xf_c) + pt(s1, xle1, zle1, c1, inc1_r, xf_c))
                    V_mid = 0.5 * (A_p + B_p)
                    t_span = B_p - A_p
                    t_chord = 0.5 * ((p01 - p00) + (p11 - p10))
                    n_geom = np.cross(t_chord, t_span)
                    area = np.linalg.norm(n_geom)
                    n_hat = n_geom / max(area, 1e-12)
                    if n_hat[2] < 0:
                        n_hat = -n_hat
                    dz_dx = A.naca4_camber_slope(xf_c, mm, pm)
                    t_ch_hat = t_chord / max(np.linalg.norm(t_chord), 1e-12)
                    n_camber = n_hat - dz_dx * t_ch_hat
                    n_camber /= np.linalg.norm(n_camber)
                    ctrl = "none"
                    if surface_name == "wing" and xf_c >= 0.74:
                        if f0 <= abs(sm) <= f1:
                            ctrl = "flap"
                        elif a0 <= abs(sm) <= a1:
                            ctrl = "aileron_r" if sm > 0 else "aileron_l"
                    elif surface_name == "htail" and xf_c >= 0.65 and e0 <= abs(sm) <= e1:
                        ctrl = "elevator"
                    self.panels.append({
                        "surface": surface_name, "strip_idx": i, "chord_idx": j,
                        "span_pos": float(sm), "chord": float(cm), "thickness": float(tm),
                        "camber": float(mm), "inc_deg": float(incm), "xf_v": float(xf_v), "xf_c": float(xf_c),
                        "A": A_p, "B": B_p, "C": C_pt, "V_mid": V_mid,
                        "n_hat": n_camber, "n_geom": n_hat, "t_ch": t_ch_hat, "area": float(area), "ctrl": ctrl,
                    })
            else:
                xle0, c0, t0 = section_fn(s0)
                xle1, c1, t1 = section_fn(s1)
                xlem, cm, tm = section_fn(sm)
                for j in range(n_chord):
                    xf0, xf1 = xc_edges[j], xc_edges[j + 1]
                    xf_v = xf0 + 0.25 * (xf1 - xf0)
                    xf_c = xf0 + 0.75 * (xf1 - xf0)
                    A_p = np.array([xle0 + xf_v * c0, 0.0, s0])
                    B_p = np.array([xle1 + xf_v * c1, 0.0, s1])
                    p00 = np.array([xle0 + xf0 * c0, 0.0, s0])
                    p10 = np.array([xle1 + xf0 * c1, 0.0, s1])
                    p01 = np.array([xle0 + xf1 * c0, 0.0, s0])
                    p11 = np.array([xle1 + xf1 * c1, 0.0, s1])
                    C_pt = np.array([xlem + xf_c * cm, 0.0, sm])
                    V_mid = 0.5 * (A_p + B_p)
                    t_span = B_p - A_p
                    t_chord = 0.5 * ((p01 - p00) + (p11 - p10))
                    n_geom = np.cross(t_chord, t_span)
                    area = np.linalg.norm(n_geom)
                    n_hat = n_geom / max(area, 1e-12)
                    t_ch_hat = t_chord / max(np.linalg.norm(t_chord), 1e-12)
                    ctrl = "rudder" if (xf_c >= 0.74 and r0 <= sm <= r1) else "none"
                    self.panels.append({
                        "surface": surface_name, "strip_idx": i, "chord_idx": j,
                        "span_pos": float(sm), "chord": float(cm), "thickness": float(tm),
                        "camber": 0.0, "inc_deg": 0.0, "xf_v": float(xf_v), "xf_c": float(xf_c),
                        "A": A_p, "B": B_p, "C": C_pt, "V_mid": V_mid,
                        "n_hat": n_hat, "n_geom": n_hat, "t_ch": t_ch_hat, "area": float(area), "ctrl": ctrl,
                    })


def edf_thrust(V: float, edf_type: str):
    if edf_type == "90mm":
        T0, V_jet = 36.0, 74.0  # 90mm 6S/8S 12-blade (~3.67 kgf static)
    else:
        T0, V_jet = 18.5, 66.0  # 70mm 6S 12-blade (~1.89 kgf static)
    if V >= V_jet:
        return 0.0
    return float(T0 * (1.0 - 0.62 * (V / V_jet) - 0.38 * (V / V_jet) ** 2))


def run_case(label, variant, washout_deg, root_inc_deg, htail_inc_deg, cg_x_mm,
             optimized, auw_kg, edf_type, htail_span_mult=1.0):
    wing_fn, htail_fn, vtail_fn, params = make_geom_functions(
        variant, washout_deg, root_inc_deg, htail_inc_deg, htail_span_mult=htail_span_mult
    )
    ref = compute_ref_geom_1300(wing_fn, htail_fn, vtail_fn, params)
    vlm = VLM1300(wing_fn, htail_fn, vtail_fn, params)
    cm_a_fuse = A.fuselage_cm_alpha(ref)
    S = ref["S_ref_m2"]
    b = ref["b_m"]
    c_bar = ref["MAC_m"]
    W = auw_kg * G_ACCEL
    nu = MU / RHO
    A_exit = math.pi * ((0.0375 if edf_type == "90mm" else 0.029) ** 2)

    # First probe neutral point if cg_x_mm is None (auto-set to 11.5% MAC static margin!)
    xcg_probe = ref["x_qc_MAC_m"]
    def eval_pt(V, alpha_deg, de_deg=0.0, df_deg=0.0, da_deg=0.0, xcg=None):
        xc = xcg_probe if xcg is None else xcg
        mach = V / A_SOUND
        raw = vlm.solve(alpha_deg=alpha_deg, V=V, de_deg=de_deg, df_deg=df_deg, da_deg=da_deg,
                        x_cg=xc, ref_geom=ref, mach=mach)
        cd0_dict = A.compute_component_cd0(V, ref, optimized=optimized)
        # Scale fixed excrescence terms slightly by reference area ratio (0.2012 / S)
        area_scale = 0.2012 / S
        if variant == "stretch":
            # Same fuselage hardware & intake on larger wing -> lower CD0 contribution per wing area!
            cd0_dict["horns_hinges_seams"] *= area_scale
            cd0_dict["intake_duct"] *= area_scale
            cd0_dict["total"] = sum(v for k, v in cd0_dict.items() if k != "total")

        strips_out = []
        stall_ratios = []
        visc_num = visc_den = cd_prof = pitch_up = 0.0
        for st in raw["wing_strips"]:
            Re_s = V * st["chord_m"] / nu
            y_f = abs(st["y_frac"])
            t_eff = (0.115 + 0.007 * y_f) if optimized else st["thickness"]
            fb = 0.045 if (0.38 <= y_f <= 0.78) else 0.01
            if optimized and (0.55 <= y_f <= 0.92):
                fb += 0.055
            ap = A.airfoil_re_props(Re_s, t_eff, True, fb - 0.115 * (y_f ** 1.55))
            cl_max = ap["cl_max"]
            if params["flap_span_m"][0] <= abs(st["y_m"]) <= params["flap_span_m"][1] and df_deg > 0:
                cl_max += 0.022 * df_deg
            cl_inv = st["cl"] * ap["eta_visc"]
            ratio = cl_inv / max(cl_max, 0.3)
            if abs(ratio) <= 0.85:
                f_att, cl_v = 1.0, cl_inv
                cd_s = 0.008 * cl_v ** 2
            else:
                ex = abs(ratio) - 0.85
                f_att = max(0.18, math.exp(-3.6 * (ex ** 1.35)))
                cl_pk = cl_max * (0.85 + 0.18 * (1.0 - math.exp(-ex * 5.0)))
                cl_v = math.copysign(cl_pk * max(0.58, 1.0 - 0.58 * max(0.0, ex - 0.18)), cl_inv)
                cd_s = 0.008 * cl_v ** 2 + 0.24 * ((1.0 - f_att) ** 1.45)
            visc_num += cl_v * st["chord_m"]
            visc_den += (st["cl"] if abs(st["cl"]) > 1e-5 else 1e-5) * st["chord_m"]
            cd_prof += cd_s * (st["chord_m"] / c_bar) / len(raw["wing_strips"])
            if f_att < 0.96 and cl_inv > 0:
                x_qc = params["x_qc_root_m"] + abs(st["y_m"]) * math.tan(math.radians(35.0))
                pitch_up += max(0.0, cl_inv - cl_v) * ((x_qc - xc) / c_bar) / len(raw["wing_strips"])
            stall_ratios.append((y_f, ratio, 1.0 - f_att))
            strips_out.append({
                "y_mm": round(st["y_m"] * 1000.0, 1), "y_frac": round(st["y_frac"], 3),
                "chord_mm": round(st["chord_m"] * 1000.0, 1), "cl": round(cl_v, 4),
                "cl_max": round(cl_max, 4), "stall_ratio": round(ratio, 3),
                "c_cl": round(cl_v * st["chord_m"] / c_bar, 4), "Re_k": round(Re_s / 1000.0, 1)
            })
        ap_m = A.airfoil_re_props(V * c_bar / nu, 0.108, True)
        CL_w = raw["CL_wing_inv"] * (visc_num / visc_den if abs(visc_den) > 0.05 else ap_m["eta_visc"])
        ap_h = A.airfoil_re_props(V * ref["MAC_h_m"] / nu, 0.09, False)
        CL = CL_w + raw["CL_htail_inv"] * ap_h["eta_visc"]
        CDi = raw["CDi_inv"] * (1.06 if not optimized else 1.02)
        cd_fl = 0.00055 * (abs(df_deg) ** 1.35) if abs(df_deg) > 0.1 else 0.0
        cd_el = 0.00018 * (abs(de_deg) ** 1.4) if abs(de_deg) > 0.1 else 0.0
        CD = cd0_dict["total"] + CDi + cd_prof + cd_fl + cd_el
        Cm = raw["Cm_inv"] * ap_m["eta_visc"] + cm_a_fuse * math.radians(alpha_deg) + (-ap_m["dx_ac_c"]) * CL_w + pitch_up * 0.95
        idx_max = int(np.argmax([s[1] for s in stall_ratios]))
        return {
            "CL": float(CL), "CD": float(CD), "CD0": float(cd0_dict["total"]), "CDi": float(CDi),
            "LD": float(CL / max(CD, 1e-5)), "Cm": float(Cm),
            "max_stall_ratio": float(stall_ratios[idx_max][1]),
            "stall_onset_y_frac": float(stall_ratios[idx_max][0]),
            "strips": strips_out, "cd0_breakdown": cd0_dict,
        }

    # Find cruise NP to auto-set golden CG if requested
    p0 = eval_pt(26.0, 1.0)
    p1 = eval_pt(26.0, 5.0)
    x_NP_26 = xcg_probe - c_bar * ((p1["Cm"] - p0["Cm"]) / max(p1["CL"] - p0["CL"], 1e-5))
    x_cg = (x_NP_26 - 0.115 * c_bar) if cg_x_mm is None else (cg_x_mm / 1000.0)
    cg_mm_final = round(x_cg * 1000.0, 1)

    # Speed sweep
    speeds = [14.0, 18.0, 22.0, 26.0, 32.0, 40.0, 50.0, 60.0]
    speed_table = []
    for V in speeds:
        q0 = eval_pt(V, 1.0, xcg=x_cg)
        q1 = eval_pt(V, 5.0, xcg=x_cg)
        qe1 = eval_pt(V, 2.0, de_deg=5.0, xcg=x_cg)
        qe0 = eval_pt(V, 2.0, de_deg=0.0, xcg=x_cg)
        CLa = (q1["CL"] - q0["CL"]) / math.radians(4.0)
        Cma = (q1["Cm"] - q0["Cm"]) / math.radians(4.0)
        Cm_de = (qe1["Cm"] - qe0["Cm"]) / math.radians(5.0)
        CL_de = (qe1["CL"] - qe0["CL"]) / math.radians(5.0)
        x_NP = x_cg - c_bar * ((q1["Cm"] - q0["Cm"]) / max(q1["CL"] - q0["CL"], 1e-5))
        SM_pct = (x_NP - x_cg) / c_bar * 100.0
        ap_w = A.airfoil_re_props(V * c_bar / nu, 0.108, True)
        mach = V / A_SOUND
        x_AC = ref["x_qc_MAC_m"] + ap_w["dx_ac_c"] * c_bar + 0.012 * (mach ** 2) * c_bar

        # Lateral / roll
        lat0 = vlm.solve(alpha_deg=3.0, V=V, x_cg=x_cg, ref_geom=ref, mach=mach)
        latb = vlm.solve(alpha_deg=3.0, beta_deg=5.0, V=V, x_cg=x_cg, ref_geom=ref, mach=mach)
        Cl_b = (latb["Cl_roll"] - lat0["Cl_roll"]) / math.radians(5.0)
        Cn_b = (latb["Cn_yaw"] - lat0["Cn_yaw"]) / math.radians(5.0) - 0.045 * (0.2012 / S)
        latda = vlm.solve(alpha_deg=3.0, V=V, da_deg=10.0, x_cg=x_cg, ref_geom=ref, mach=mach)
        Cl_da = (latda["Cl_roll"] - lat0["Cl_roll"]) / math.radians(10.0)
        latp = vlm.solve(alpha_deg=3.0, V=V, p_rate=1.0, x_cg=x_cg, ref_geom=ref, mach=mach)
        Cl_p = (latp["Cl_roll"] - lat0["Cl_roll"]) / (1.0 * b / (2.0 * V))
        roll_dps = abs(math.degrees(-(Cl_da * math.radians(15.0) / min(Cl_p, -0.05)) * (2.0 * V / b)))

        # Trim 1G
        q_dyn = 0.5 * RHO * V * V
        CL_req = W / (q_dyn * S)
        a_tr, de_tr = 3.0, 0.0
        d1 = math.radians(1.0)
        J = np.array([[CLa * d1, CL_de * d1], [Cma * d1, Cm_de * d1]])
        for _ in range(7):
            st_t = eval_pt(V, a_tr, de_deg=de_tr, xcg=x_cg)
            step = np.linalg.solve(J, np.array([-(st_t["CL"] - CL_req), -st_t["Cm"]]))
            a_tr = max(-6.0, min(18.0, a_tr + float(step[0])))
            de_tr = max(-25.0, min(25.0, de_tr + float(step[1])))
        tr = eval_pt(V, a_tr, de_deg=de_tr, xcg=x_cg)
        D_1g = tr["CD"] * q_dyn * S
        T_max = edf_thrust(V, edf_type)
        cl_max_v = max(eval_pt(V, a, xcg=x_cg)["CL"] for a in np.linspace(6.0, 18.0, 13))
        n_inst = min(12.0, (q_dyn * S * cl_max_v) / W)
        n_sust = 1.0
        if T_max > D_1g:
            lo, hi = 1.0, min(n_inst, 10.0)
            for _ in range(10):
                mid = 0.5 * (lo + hi)
                a_n = min(16.0, a_tr + math.degrees(((mid - 1.0) * CL_req) / max(CLa, 1.0)))
                if eval_pt(V, a_n, de_deg=de_tr, xcg=x_cg)["CD"] * q_dyn * S <= T_max:
                    lo = mid
                else:
                    hi = mid
            n_sust = lo

        speed_table.append({
            "V_ms": V, "Re_mac_k": round(V * c_bar / nu / 1000.0, 1),
            "Re_tip_k": round(V * params["c_tip_m"] / nu / 1000.0, 1),
            "x_AC_wing_mm": round(x_AC * 1000.0, 1),
            "x_NP_mm": round(x_NP * 1000.0, 1),
            "x_NP_pct_MAC": round((x_NP - ref["x_le_MAC_m"]) / c_bar * 100.0, 1),
            "SM_pct": round(SM_pct, 1),
            "CL_alpha": round(CLa, 3), "Cm_alpha": round(Cma, 3), "Cm_de": round(Cm_de, 3),
            "Cl_beta": round(Cl_b, 3), "Cn_beta": round(Cn_b, 3),
            "roll_rate_15deg_dps": round(roll_dps, 1),
            "alpha_trim_deg": round(a_tr, 2), "de_trim_deg": round(de_tr, 2),
            "LD_trim": round(tr["LD"], 2), "drag_1g_N": round(D_1g, 2), "thrust_max_N": round(T_max, 2),
            "n_max_inst_G": round(n_inst, 2), "n_max_sust_G": round(n_sust, 2),
            "cd0_breakdown": {k: round(v, 5) for k, v in tr["cd0_breakdown"].items()},
        })

    # Fine-grid Trimmed Optimal Efficiency Sweep (V = 10.0 .. 34.0 step 0.5 m/s)
    eff_rows = []
    q0 = eval_pt(18.0, 1.0, xcg=x_cg)
    q1 = eval_pt(18.0, 5.0, xcg=x_cg)
    qe1 = eval_pt(18.0, 2.0, de_deg=5.0, xcg=x_cg)
    qe0 = eval_pt(18.0, 2.0, de_deg=0.0, xcg=x_cg)
    J_eff = np.array([
        [(q1["CL"] - q0["CL"]) / 4.0, (qe1["CL"] - qe0["CL"]) / 5.0],
        [(q1["Cm"] - q0["Cm"]) / 4.0, (qe1["Cm"] - qe0["Cm"]) / 5.0],
    ])
    for V in np.arange(10.0, 34.5, 0.5):
        q_dyn = 0.5 * RHO * V * V
        CL_req = W / (q_dyn * S)
        a_tr, de_tr = 5.0, 0.0
        for _ in range(7):
            st_t = eval_pt(V, a_tr, de_deg=de_tr, xcg=x_cg)
            step = np.linalg.solve(J_eff, np.array([-(st_t["CL"] - CL_req), -st_t["Cm"]]))
            a_tr = max(-4.0, min(16.0, a_tr + float(step[0])))
            de_tr = max(-25.0, min(25.0, de_tr + float(step[1])))
        tr = eval_pt(V, a_tr, de_deg=de_tr, xcg=x_cg)
        if abs(tr["CL"] - CL_req) > 0.04:
            continue
        D = tr["CD"] * q_dyn * S
        P_aero = D * V
        V_j = 0.5 * (V + math.sqrt(V * V + 4.0 * D / (RHO * A_exit)))
        eta_sys = 0.64 * (2.0 * V) / (V + V_j)
        P_elec = P_aero / max(eta_sys, 0.08)
        Wh_km = (P_elec / 3600.0) * (1000.0 / V)
        eff_rows.append({
            "V": float(V), "alpha": round(a_tr, 2), "de": round(de_tr, 2),
            "CL": round(tr["CL"], 3), "LD": round(tr["LD"], 2), "D_N": round(D, 2),
            "P_aero_W": round(P_aero, 1), "P_elec_W": round(P_elec, 1),
            "Wh_km": round(Wh_km, 2), "eta_sys_pct": round(eta_sys * 100.0, 1)
        })

    opt_ld = max(eff_rows, key=lambda r: r["LD"])
    opt_paero = min(eff_rows, key=lambda r: r["P_aero_W"])
    opt_pelec = min(eff_rows, key=lambda r: r["P_elec_W"])
    opt_whkm = min(eff_rows, key=lambda r: r["Wh_km"])

    # Polars at 28 m/s & 16 m/s (clean & flap25)
    alphas = [-4.0, -2.0, 0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0]
    polars = {}
    for pname, Vp, dfp in [("V28_clean", 28.0, 0.0), ("V16_clean", 16.0, 0.0), ("V16_flap25", 16.0, 25.0)]:
        polars[pname] = []
        for a in alphas:
            r = eval_pt(Vp, a, df_deg=dfp, xcg=x_cg)
            polars[pname].append({
                "alpha_deg": a, "CL": round(r["CL"], 4), "CD": round(r["CD"], 4),
                "LD": round(r["LD"], 2), "Cm": round(r["Cm"], 4),
                "max_stall_ratio": round(r["max_stall_ratio"], 3),
                "stall_onset_y_frac": round(r["stall_onset_y_frac"], 3),
            })

    # High-alpha span snapshot (a = 12 deg, V = 18 m/s)
    ha = eval_pt(18.0, 12.0, xcg=x_cg)
    cl_max_clean = max(p["CL"] for p in polars["V16_clean"])
    cl_max_flap = max(p["CL"] for p in polars["V16_flap25"])
    V_stall = math.sqrt(2.0 * W / (RHO * S * cl_max_clean))
    V_stall_fl = math.sqrt(2.0 * W / (RHO * S * cl_max_flap))
    LD_max_polar = max(p["LD"] for p in polars["V28_clean"])

    V_max = 60.0
    for i in range(len(speed_table) - 1):
        s0, s1 = speed_table[i], speed_table[i + 1]
        d0 = s0["thrust_max_N"] - s0["drag_1g_N"]
        d1 = s1["thrust_max_N"] - s1["drag_1g_N"]
        if d0 >= 0 and d1 < 0:
            V_max = s0["V_ms"] + (s1["V_ms"] - s0["V_ms"]) * (d0 / (d0 - d1))
            break

    v26 = [s for s in speed_table if s["V_ms"] == 26.0][0]
    kpis = {
        "label": label, "variant": variant, "auw_kg": auw_kg, "edf_type": edf_type,
        "b_mm": round(b * 1000.0, 1), "S_ref_m2": round(S, 4), "AR": round(ref["AR"], 2),
        "MAC_mm": round(c_bar * 1000.0, 1), "x_le_MAC_mm": round(ref["x_le_MAC_m"] * 1000.0, 1),
        "V_H": round(ref["V_H"], 3), "V_V": round(ref["V_V"], 3),
        "washout_deg": washout_deg, "htail_inc_deg": htail_inc_deg, "htail_span_mult": htail_span_mult,
        "cg_x_mm": cg_mm_final, "x_AC_26_mm": v26["x_AC_wing_mm"], "x_NP_26_mm": v26["x_NP_mm"],
        "SM_26_pct": v26["SM_pct"], "de_trim_26_deg": v26["de_trim_deg"],
        "LD_max_untrimmed": round(LD_max_polar, 2),
        "V_stall_clean_ms": round(V_stall, 2), "V_stall_flap25_ms": round(V_stall_fl, 2),
        "V_max_level_ms": round(V_max, 1), "n_max_sust_G": max(s["n_max_sust_G"] for s in speed_table),
        "stall_onset_y_frac_a12": round(ha["stall_onset_y_frac"], 3),
        "roll_rate_26_dps": v26["roll_rate_15deg_dps"],
        "CD0_26": v26["cd0_breakdown"]["total"],
        "opt_best_glide": opt_ld,
        "opt_min_paero": opt_paero,
        "opt_max_endurance_edf": opt_pelec,
        "opt_max_range_edf": opt_whkm,
    }
    print(f"\n=== {label} ===")
    print(f"  Geom: b={kpis['b_mm']}mm, S={kpis['S_ref_m2']}m², AR={kpis['AR']}, MAC={kpis['MAC_mm']}mm, VH={kpis['V_H']}, VV={kpis['V_V']}")
    print(f"  CG={kpis['cg_x_mm']}mm, AC={kpis['x_AC_26_mm']}mm, NP={kpis['x_NP_26_mm']}mm (SM={kpis['SM_26_pct']}%), de_trim(26)={kpis['de_trim_26_deg']}°")
    print(f"  L/D_max(polar)={kpis['LD_max_untrimmed']}, V_stall={kpis['V_stall_clean_ms']}/{kpis['V_stall_flap25_ms']}m/s, V_max={kpis['V_max_level_ms']}m/s, G_sust={kpis['n_max_sust_G']}G, peak_stall_y={kpis['stall_onset_y_frac_a12']*100:.1f}%")
    print(f"  Best Glide (L/D_max): V={opt_ld['V']}m/s, α={opt_ld['alpha']}°, L/D={opt_ld['LD']}, D={opt_ld['D_N']}N")
    print(f"  EDF Max Endurance:    V={opt_pelec['V']}m/s, α={opt_pelec['alpha']}°, P_elec={opt_pelec['P_elec_W']}W")
    print(f"  EDF Best Range:       V={opt_whkm['V']}m/s, α={opt_whkm['alpha']}°, {opt_whkm['Wh_km']} Wh/km (L/D={opt_whkm['LD']})")

    return {
        "ref_geom": ref, "kpis": kpis, "speed_table": speed_table,
        "polars": polars, "eff_curve": eff_rows, "ha_strips": ha["strips"]
    }


def main():
    # Case A1: 1.3m Span-Extended Baseline (same 875mm fuselage, 70mm EDF, AUW=1.65kg, v5 twist -1.5°, CG=495mm ~11.5%SM vs old 385mm)
    # Wait: let's test stretch baseline at auto-11.5% SM? No! Test stretch baseline at CG=461mm (from 1.0m v6!) to show how 35-deg swept wing extension shifts NP aft!
    stretch_base = run_case(
        "1.3m 加长翼展-基准 (AR=6.51, 原875机身+70涵道, -1.5°扭转)",
        "stretch", washout_deg=-1.5, root_inc_deg=1.0, htail_inc_deg=0.0,
        cg_x_mm=461.0, optimized=False, auw_kg=1.65, edf_type="70mm", htail_span_mult=1.0
    )
    # Case A2: 1.3m Span-Extended Optimized (washout -4.5°, 12% tip, H-tail +14% span to restore VH, golden 11.5% SM CG, H-tail inc +0.15°)
    stretch_opt = run_case(
        "1.3m 加长翼展-优化 (AR=6.51, -4.5°扭转+平尾扩14%+黄金CG)",
        "stretch", washout_deg=-4.5, root_inc_deg=2.0, htail_inc_deg=0.15,
        cg_x_mm=None, optimized=True, auw_kg=1.65, edf_type="70mm", htail_span_mult=1.14
    )
    # Case B1: 1.3m Uniformly Scaled Baseline (×1.29 whole aircraft, 1128mm fuselage, 90mm EDF, AUW=2.80kg, scaled v5 CG=385*1.29=496.5mm)
    scale_base = run_case(
        "1.3m 等比放大-基准 (1:7.75像真, 90涵道, -1.5°扭转)",
        "scale", washout_deg=-1.5, root_inc_deg=1.0, htail_inc_deg=0.0,
        cg_x_mm=round(385.0 * SCALE_1300, 1), optimized=False, auw_kg=2.80, edf_type="90mm", htail_span_mult=1.0
    )
    # Case B2: 1.3m Uniformly Scaled Optimized (×1.29 whole aircraft + v6 aero package: -4.2° washout, 12% tip, golden 11.5% SM CG, H-tail -0.35°)
    scale_opt = run_case(
        "1.3m 等比放大-优化 (1:7.75像真, 90涵道, -4.2°扭转+黄金CG)",
        "scale", washout_deg=-4.2, root_inc_deg=2.0, htail_inc_deg=-0.35,
        cg_x_mm=None, optimized=True, auw_kg=2.80, edf_type="90mm", htail_span_mult=1.0
    )

    out = {
        "stretch_base": stretch_base,
        "stretch_opt": stretch_opt,
        "scale_base": scale_base,
        "scale_opt": scale_opt,
    }
    jp = os.path.join(OUT_DIR, "aero_results_1300.json")
    with open(jp, "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=2)
    print(f"\nSaved: {jp}")

    cp = os.path.join(OUT_DIR, "aero_summary_1300.csv")
    fields = ["case", "V_ms", "Re_mac_k", "x_AC_wing_mm", "x_NP_mm", "x_NP_pct_MAC", "SM_pct",
              "CL_alpha", "Cm_alpha", "de_trim_deg", "LD_trim", "drag_1g_N", "thrust_max_N",
              "n_max_inst_G", "n_max_sust_G", "roll_rate_15deg_dps", "Cl_beta", "Cn_beta"]
    with open(cp, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for cname, cfg in out.items():
            for row in cfg["speed_table"]:
                r = {k: row[k] for k in fields if k != "case"}
                r["case"] = cname
                w.writerow(r)
    print(f"Saved: {cp}")


if __name__ == "__main__":
    main()
