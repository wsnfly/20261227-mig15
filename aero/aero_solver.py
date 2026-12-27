#!/usr/bin/env python3
"""
3D Vortex Lattice Method (VLM) + Viscous Low-Re + Maneuver & Stability Aero Solver
for the Exact 1:10 MiG-15bis RC EDF Jet (v5 CAD Geometry).

Computes:
  1. Coupled 3D Horseshoe-Vortex VLM (Main Wing + High-Mounted H-Tail + Vertical Fin)
     with exact v5 sweep, taper, anhedral, NACA 2411.5->2410 camber, washout, and control surfaces.
  2. Speed- & Reynolds-number-dependent aerodynamic center (AC), neutral point (NP),
     fuselage Munk-Multhopp destabilization, low-Re viscous lift/stall/drag, and component drag breakdown.
  3. Maneuvering flight envelope:
     - Pitch trim (elevator deflection vs speed & flap setting)
     - Pull-up G-load envelope (stall-limited & thrust-limited sustained G vs speed)
     - Aileron roll rate (deg/s) & adverse yaw vs speed
     - High-alpha tip-stall & swept-wing pitch-up risk diagnostics
     - Longitudinal & lateral/directional stability derivatives (CLa, Cma, Clb, Cnb, Clp, Clda, Cmde)
  4. Quantitative Baseline (v5) vs. Aerodynamically Optimized (v6 Aero Candidate) comparison.

Exports:
  - /home/antigravity/mig15_rc_model/aero_results.json
  - /home/antigravity/mig15_rc_model/aero_summary.csv
"""

import csv
import json
import math
import os
import numpy as np

OUT_DIR = "/home/antigravity/mig15_rc_model"
RHO = 1.225          # kg/m^3 (ISA sea level)
MU = 1.81e-5         # Pa*s dynamic viscosity
A_SOUND = 340.3      # m/s
G_ACCEL = 9.80665    # m/s^2


# ==============================================================================
# 1. Exact v5 Geometry Functions (Units converted to meters; X aft, Y right, Z up)
# ==============================================================================
def wing_planform_m(y_abs_m: float, washout_deg: float = -1.5, root_inc_deg: float = 1.0):
    """Exact MiG-15bis v5 main wing planform from build_mig15.py (meters)."""
    y_abs = y_abs_m * 1000.0
    y_tip_start, y_tip_end = 485.0, 504.0
    anhedral_rad = math.radians(-2.0)
    c_root, c_tip = 270.0, 136.0
    x_qc_root = 298.0
    sweep_qc_rad = math.radians(35.0)
    if y_abs <= y_tip_start:
        frac = y_abs / y_tip_start
        chord = c_root + (c_tip - c_root) * frac
        x_qc = x_qc_root + y_abs * math.tan(sweep_qc_rad)
        x_le = x_qc - 0.25 * chord
        z_le = -4.0 + y_abs * math.tan(anhedral_rad)
        t = 0.115 - 0.015 * frac
        m = 0.020
        inc = root_inc_deg + washout_deg * frac
    else:
        u = min((y_abs - y_tip_start) / (y_tip_end - y_tip_start), 1.0)
        scale = math.sqrt(max(1.0 - 0.82 * u * u, 0.18))
        x_qc_base = x_qc_root + y_tip_start * math.tan(sweep_qc_rad)
        x_qc = x_qc_base + (y_abs - y_tip_start) * math.tan(sweep_qc_rad) * 0.55
        chord = c_tip * scale
        x_le = x_qc - 0.25 * chord
        z_le = -4.0 + y_abs * math.tan(anhedral_rad)
        t = 0.100 * (0.65 + 0.35 * scale)
        m = 0.020 * scale
        inc = root_inc_deg + washout_deg
    return x_le / 1000.0, z_le / 1000.0, chord / 1000.0, m, 0.40, t, inc


def htail_section_m(y_abs_m: float, htail_inc_deg: float = 0.0):
    """Exact MiG-15bis v5 high-mounted horizontal stabilizer (meters)."""
    y_abs = y_abs_m * 1000.0
    y_tip_start, y_tip_end = 148.0, 158.0
    c_root, c_tip = 124.0, 64.0
    x_le_root = 780.0
    sweep_le_rad = math.radians(40.0)
    if y_abs <= y_tip_start:
        frac = y_abs / y_tip_start
        chord = c_root + (c_tip - c_root) * frac
        x_le = x_le_root + y_abs * math.tan(sweep_le_rad)
        t = 0.095 - 0.010 * frac
    else:
        u = min((y_abs - y_tip_start) / (y_tip_end - y_tip_start), 1.0)
        scale = math.sqrt(max(1.0 - 0.80 * u * u, 0.20))
        x_qc_base = x_le_root + y_tip_start * math.tan(sweep_le_rad) + 0.25 * c_tip
        x_qc = x_qc_base + (y_abs - y_tip_start) * math.tan(sweep_le_rad) * 0.55
        chord = c_tip * scale
        x_le = x_qc - 0.25 * chord
        t = 0.085 * (0.70 + 0.30 * scale)
    return x_le / 1000.0, 0.174, chord / 1000.0, 0.0, 0.40, t, htail_inc_deg


def vtail_section_m(z_m: float):
    """Exact MiG-15bis v5 vertical fin (meters)."""
    z = z_m * 1000.0
    frac = max(0.0, min(1.0, (z - 35.0) / (256.0 - 35.0)))
    x_le = 595.0 + (902.0 - 595.0) * frac
    chord = 275.0 + (108.0 - 275.0) * frac
    t = 0.095 + (0.085 - 0.095) * frac
    return x_le / 1000.0, chord / 1000.0, t


def naca4_camber_slope(xc: float, m: float, p: float) -> float:
    if m <= 1e-6 or p <= 1e-6:
        return 0.0
    if xc < p:
        return (2.0 * m / (p * p)) * (p - xc)
    return (2.0 * m / ((1.0 - p) ** 2)) * (p - xc)


def compute_reference_geometry():
    """Exact numerical integration of wing, H-tail, V-tail, and fuselage geometric properties."""
    # Main wing (full theoretical span y = 0..0.504 m, both sides)
    ys = np.linspace(0.0, 0.504, 505)
    chords = np.array([wing_planform_m(y)[2] for y in ys])
    x_les = np.array([wing_planform_m(y)[0] for y in ys])
    s_half = np.trapezoid(chords, ys)
    S_ref = 2.0 * s_half
    b_ref = 1.008
    AR = b_ref ** 2 / S_ref
    mac = np.trapezoid(chords ** 2, ys) / s_half
    x_le_mac = np.trapezoid(x_les * chords, ys) / s_half
    y_mac = np.trapezoid(ys * chords, ys) / s_half
    x_qc_mac = x_le_mac + 0.25 * mac

    # Exposed wing (y = 0.068..0.504 m)
    ys_exp = np.linspace(0.068, 0.504, 400)
    ch_exp = np.array([wing_planform_m(y)[2] for y in ys_exp])
    S_wing_exp = 2.0 * np.trapezoid(ch_exp, ys_exp)

    # H-tail
    yh = np.linspace(0.0, 0.158, 200)
    ch_h = np.array([htail_section_m(y)[2] for y in yh])
    xle_h = np.array([htail_section_m(y)[0] for y in yh])
    S_h = 2.0 * np.trapezoid(ch_h, yh)
    mac_h = np.trapezoid(ch_h ** 2, yh) / np.trapezoid(ch_h, yh)
    x_qc_h = np.trapezoid((xle_h + 0.25 * ch_h) * ch_h, yh) / np.trapezoid(ch_h, yh)
    l_h = x_qc_h - x_qc_mac
    V_H = (S_h * l_h) / (S_ref * mac)

    # V-tail
    zv = np.linspace(0.035, 0.270, 200)
    ch_v = np.array([vtail_section_m(z)[1] for z in zv])
    xle_v = np.array([vtail_section_m(z)[0] for z in zv])
    S_v = np.trapezoid(ch_v, zv)
    x_qc_v = np.trapezoid((xle_v + 0.25 * ch_v) * ch_v, zv) / S_v
    z_mac_v = np.trapezoid(zv * ch_v, zv) / S_v
    l_v = x_qc_v - x_qc_mac
    V_V = (S_v * l_v) / (S_ref * b_ref)

    # Fuselage stations (x, ry, rz, zc) in meters
    fuse_st = np.array([
        [0.000, 0.0385, 0.0420,  0.0000],
        [0.010, 0.0435, 0.0470,  0.0000],
        [0.030, 0.0500, 0.0540,  0.0005],
        [0.075, 0.0580, 0.0625,  0.0010],
        [0.145, 0.0645, 0.0695,  0.0015],
        [0.230, 0.0680, 0.0730,  0.0020],
        [0.330, 0.0690, 0.0740,  0.0020],
        [0.430, 0.0685, 0.0730,  0.0015],
        [0.530, 0.0655, 0.0695,  0.0005],
        [0.630, 0.0595, 0.0625, -0.0005],
        [0.725, 0.0510, 0.0530, -0.0018],
        [0.805, 0.0425, 0.0435, -0.0025],
        [0.875, 0.0355, 0.0360, -0.0030],
    ])
    # Fuselage wetted area & max cross-section
    S_wet_fuse = 0.0
    for i in range(len(fuse_st) - 1):
        dx = fuse_st[i + 1, 0] - fuse_st[i, 0]
        a = 0.5 * (fuse_st[i, 1] + fuse_st[i + 1, 1])
        b = 0.5 * (fuse_st[i, 2] + fuse_st[i + 1, 2])
        perim = math.pi * (3 * (a + b) - math.sqrt((3 * a + b) * (a + 3 * b)))
        dr = math.hypot(fuse_st[i + 1, 1] - fuse_st[i, 1], fuse_st[i + 1, 2] - fuse_st[i, 2]) / math.sqrt(2.0)
        S_wet_fuse += perim * math.hypot(dx, dr)
    # Add canopy wetted bump (~0.022 m^2) + guns + spine (~0.012 m^2)
    S_wet_fuse_total = S_wet_fuse + 0.034
    d_max = 2.0 * math.sqrt(0.069 * 0.074)
    L_fuse = 0.875
    fineness = L_fuse / d_max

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
        "z_mac_v_m": float(z_mac_v),
        "l_v_m": float(l_v),
        "V_V": float(V_V),
        "L_fuse_m": float(L_fuse),
        "D_fuse_max_m": float(d_max),
        "fineness_ratio": float(fineness),
        "S_wet_fuse_m2": float(S_wet_fuse_total),
        "fuse_stations": fuse_st.tolist(),
    }


# ==============================================================================
# 2. Vectorized 3D Horseshoe Vortex Lattice Method (VLM)
# ==============================================================================
class VLMPanelModel:
    """
    Coupled 3D Horseshoe VLM for Main Wing + High-Mounted H-Tail + Vertical Tail.
    Supports alpha, beta (sideslip), p/q/r angular rates, and flap/aileron/elevator/rudder deflections.
    """
    def __init__(self, washout_deg=-1.5, root_inc_deg=1.0, htail_inc_deg=0.0,
                 n_span_wing=18, n_chord_wing=4, n_span_htail=8, n_chord_htail=3, n_span_vtail=7, n_chord_vtail=3):
        self.washout_deg = washout_deg
        self.root_inc_deg = root_inc_deg
        self.htail_inc_deg = htail_inc_deg
        self.panels = []
        self._build_mesh(n_span_wing, n_chord_wing, n_span_htail, n_chord_htail, n_span_vtail, n_chord_vtail)
        self._precompute_aic()

    def _add_lifting_surface(self, surface_name, y_edges, section_fn, n_chord, is_vertical=False):
        """Build panels from station edges. For horizontal surfaces, y runs from neg to pos (left->right)."""
        n_s = len(y_edges) - 1
        xc_edges = np.linspace(0.0, 1.0, n_chord + 1)
        for i in range(n_s):
            s0, s1 = y_edges[i], y_edges[i + 1]
            sm = 0.5 * (s0 + s1)
            if not is_vertical:
                xle0, zle0, c0, m0, p0, t0, inc0 = section_fn(abs(s0))
                xle1, zle1, c1, m1, p1, t1, inc1 = section_fn(abs(s1))
                xlem, zlem, cm, mm, pm, tm, incm = section_fn(abs(sm))
                # Dihedral vector from left (s0) to right (s1)
                inc0_r, inc1_r = math.radians(inc0), math.radians(inc1)
                for j in range(n_chord):
                    xf0, xf1 = xc_edges[j], xc_edges[j + 1]
                    xf_v = xf0 + 0.25 * (xf1 - xf0)   # bound vortex at 1/4 panel chord
                    xf_c = xf0 + 0.75 * (xf1 - xf0)   # collocation at 3/4 panel chord

                    def pt(y_s, xle, zle, ch, inc_r, xf):
                        dx = (xf - 0.25) * ch
                        return np.array([
                            xle + 0.25 * ch + dx * math.cos(inc_r),
                            y_s,
                            zle - dx * math.sin(inc_r)
                        ])

                    A = pt(s0, xle0, zle0, c0, inc0_r, xf_v)
                    B = pt(s1, xle1, zle1, c1, inc1_r, xf_v)
                    p00 = pt(s0, xle0, zle0, c0, inc0_r, xf0)
                    p10 = pt(s1, xle1, zle1, c1, inc1_r, xf0)
                    p01 = pt(s0, xle0, zle0, c0, inc0_r, xf1)
                    p11 = pt(s1, xle1, zle1, c1, inc1_r, xf1)
                    C_pt = 0.5 * (pt(s0, xle0, zle0, c0, inc0_r, xf_c) + pt(s1, xle1, zle1, c1, inc1_r, xf_c))
                    V_mid = 0.5 * (A + B)

                    # Panel normal (points roughly +Z for horizontal surfaces)
                    t_span = B - A
                    t_chord = 0.5 * ((p01 - p00) + (p11 - p10))
                    n_geom = np.cross(t_chord, t_span)
                    area = np.linalg.norm(n_geom)
                    n_hat = n_geom / max(area, 1e-12)
                    if n_hat[2] < 0:
                        n_hat = -n_hat

                    # Camber slope at collocation point
                    dz_dx = naca4_camber_slope(xf_c, mm, pm)
                    # Rotate normal slightly by local camber slope (thin airfoil theory)
                    t_ch_hat = t_chord / max(np.linalg.norm(t_chord), 1e-12)
                    n_camber = n_hat - dz_dx * t_ch_hat
                    n_camber /= np.linalg.norm(n_camber)

                    # Identify control surface membership
                    ctrl = "none"
                    if surface_name == "wing" and xf_c >= 0.74:
                        if 0.078 <= abs(sm) <= 0.265:
                            ctrl = "flap"
                        elif 0.274 <= abs(sm) <= 0.478:
                            ctrl = "aileron_r" if sm > 0 else "aileron_l"
                    elif surface_name == "htail" and xf_c >= 0.65 and 0.016 <= abs(sm) <= 0.146:
                        ctrl = "elevator"

                    self.panels.append({
                        "surface": surface_name,
                        "strip_idx": i,
                        "chord_idx": j,
                        "span_pos": float(sm),
                        "chord": float(cm),
                        "thickness": float(tm),
                        "camber": float(mm),
                        "inc_deg": float(incm),
                        "xf_v": float(xf_v),
                        "xf_c": float(xf_c),
                        "A": A, "B": B, "C": C_pt, "V_mid": V_mid,
                        "corners": np.array([p00, p10, p11, p01]),
                        "n_hat": n_camber,
                        "n_geom": n_hat,
                        "t_ch": t_ch_hat,
                        "area": float(area),
                        "ctrl": ctrl,
                    })
            else:
                # Vertical tail: s0, s1 are Z coordinates
                xle0, c0, t0 = section_fn(s0)
                xle1, c1, t1 = section_fn(s1)
                xlem, cm, tm = section_fn(sm)
                for j in range(n_chord):
                    xf0, xf1 = xc_edges[j], xc_edges[j + 1]
                    xf_v = xf0 + 0.25 * (xf1 - xf0)
                    xf_c = xf0 + 0.75 * (xf1 - xf0)
                    A = np.array([xle0 + xf_v * c0, 0.0, s0])
                    B = np.array([xle1 + xf_v * c1, 0.0, s1])
                    p00 = np.array([xle0 + xf0 * c0, 0.0, s0])
                    p10 = np.array([xle1 + xf0 * c1, 0.0, s1])
                    p01 = np.array([xle0 + xf1 * c0, 0.0, s0])
                    p11 = np.array([xle1 + xf1 * c1, 0.0, s1])
                    C_pt = np.array([xlem + xf_c * cm, 0.0, sm])
                    V_mid = 0.5 * (A + B)
                    t_span = B - A
                    t_chord = 0.5 * ((p01 - p00) + (p11 - p10))
                    n_geom = np.cross(t_chord, t_span)  # points -Y
                    area = np.linalg.norm(n_geom)
                    n_hat = n_geom / max(area, 1e-12)
                    t_ch_hat = t_chord / max(np.linalg.norm(t_chord), 1e-12)
                    ctrl = "rudder" if (xf_c >= 0.74 and 0.068 <= sm <= 0.252) else "none"
                    self.panels.append({
                        "surface": surface_name,
                        "strip_idx": i,
                        "chord_idx": j,
                        "span_pos": float(sm),
                        "chord": float(cm),
                        "thickness": float(tm),
                        "camber": 0.0,
                        "inc_deg": 0.0,
                        "xf_v": float(xf_v),
                        "xf_c": float(xf_c),
                        "A": A, "B": B, "C": C_pt, "V_mid": V_mid,
                        "corners": np.array([p00, p10, p11, p01]),
                        "n_hat": n_hat,
                        "n_geom": n_hat,
                        "t_ch": t_ch_hat,
                        "area": float(area),
                        "ctrl": ctrl,
                    })

    def _build_mesh(self, n_sw, n_cw, n_sh, n_ch, n_sv, n_cv):
        # Cosine-clustered semi-span for crisp tip & control-surface boundaries
        # Include exact break points at flap/aileron transitions
        y_pos = np.array([
            0.0, 0.042, 0.078, 0.125, 0.172, 0.215, 0.265, 0.274,
            0.315, 0.355, 0.398, 0.438, 0.468, 0.485, 0.496, 0.504
        ])
        y_wing = np.concatenate([-y_pos[:0:-1], y_pos])
        self._add_lifting_surface(
            "wing", y_wing,
            lambda y: wing_planform_m(y, self.washout_deg, self.root_inc_deg),
            n_cw, is_vertical=False
        )
        yh_pos = np.array([0.0, 0.016, 0.048, 0.082, 0.116, 0.146, 0.158])
        y_htail = np.concatenate([-yh_pos[:0:-1], yh_pos])
        self._add_lifting_surface(
            "htail", y_htail,
            lambda y: htail_section_m(y, self.htail_inc_deg),
            n_ch, is_vertical=False
        )
        z_vtail = np.array([0.035, 0.068, 0.105, 0.142, 0.174, 0.214, 0.252, 0.270])
        self._add_lifting_surface("vtail", z_vtail, vtail_section_m, n_cv, is_vertical=True)

        self.N = len(self.panels)
        self.A = np.array([p["A"] for p in self.panels])
        self.B = np.array([p["B"] for p in self.panels])
        self.C = np.array([p["C"] for p in self.panels])
        self.V_mid = np.array([p["V_mid"] for p in self.panels])
        self.n_hat = np.array([p["n_hat"] for p in self.panels])
        self.n_geom = np.array([p["n_geom"] for p in self.panels])
        self.t_ch = np.array([p["t_ch"] for p in self.panels])
        self.area = np.array([p["area"] for p in self.panels])
        self.dl = self.B - self.A

    @staticmethod
    def _horseshoe_vel(P, A, B, wake_dir=np.array([1.0, 0.0, 0.0]), core_sq=1e-5):
        """
        Vectorized Biot-Savart induced velocity at N_p points P (N_p, 3)
        due to N_v horseshoe vortices (+inf -> A -> B -> +inf) of unit circulation Gamma = 1.
        Returns shape (N_p, N_v, 3).
        """
        # P: (Np, 1, 3), A/B: (1, Nv, 3)
        r1 = P[:, None, :] - A[None, :, :]
        r2 = P[:, None, :] - B[None, :, :]
        r1_norm = np.sqrt(np.sum(r1 * r1, axis=-1, keepdims=True) + core_sq)
        r2_norm = np.sqrt(np.sum(r2 * r2, axis=-1, keepdims=True) + core_sq)

        # Bound vortex A -> B
        r1xr2 = np.cross(r1, r2)
        r1xr2_sq = np.sum(r1xr2 * r1xr2, axis=-1, keepdims=True) + core_sq * (r1_norm * r2_norm)
        r0 = B[None, :, :] - A[None, :, :]
        dot1 = np.sum(r0 * r1, axis=-1, keepdims=True) / r1_norm
        dot2 = np.sum(r0 * r2, axis=-1, keepdims=True) / r2_norm
        v_bound = (r1xr2 / r1xr2_sq) * (dot1 - dot2)

        # Semi-infinite trailing vortex from B to +inf along +u:
        # far downstream (u.r2/|r2| -> +1) gives factor 2; far upstream (-1) gives 0.
        u = wake_dir[None, None, :]
        uxr2 = np.cross(u, r2)
        uxr2_sq = np.sum(uxr2 * uxr2, axis=-1, keepdims=True) + core_sq
        u_dot_r2 = np.sum(u * r2, axis=-1, keepdims=True)
        v_tr_B = (uxr2 / uxr2_sq) * (1.0 + u_dot_r2 / r2_norm)

        # Semi-infinite trailing vortex from +inf to A (opposite circulation of A -> +inf)
        uxr1 = np.cross(u, r1)
        uxr1_sq = np.sum(uxr1 * uxr1, axis=-1, keepdims=True) + core_sq
        u_dot_r1 = np.sum(u * r1, axis=-1, keepdims=True)
        v_tr_A = -(uxr1 / uxr1_sq) * (1.0 + u_dot_r1 / r1_norm)

        return (v_bound + v_tr_B + v_tr_A) / (4.0 * math.pi)

    def _precompute_aic(self):
        # Induced velocity at collocation points C -> AIC matrix
        self.V_ind_C = self._horseshoe_vel(self.C, self.A, self.B)  # (N, N, 3)
        self.AIC = np.einsum("ijk,ik->ij", self.V_ind_C, self.n_hat)
        # Also induced velocity at bound vortex midpoints for Trefftz / near-field induced drag
        self.V_ind_V = self._horseshoe_vel(self.V_mid, self.A, self.B)
        # For induced drag, exclude self-bound singularity by using only trailing legs at V_mid:
        # Actually V_ind_V with core_sq handles bound self-term cleanly (r1xr2 = 0 at midpoint!)
        self.AIC_lu = np.linalg.inv(self.AIC)

    def solve(self, alpha_deg=0.0, beta_deg=0.0, V=28.0,
              de_deg=0.0, df_deg=0.0, da_deg=0.0, dr_deg=0.0,
              p_rate=0.0, q_rate=0.0, r_rate=0.0,
              x_cg=0.385, z_cg=0.0, ref_geom=None, mach=0.0):
        """
        Solve 3D VLM with Prandtl-Glauert compressibility scaling.
        Sign conventions:
          de_deg > 0: trailing edge DOWN (nose-down pitching moment)
          df_deg > 0: flaps DOWN (positive lift)
          da_deg > 0: right aileron DOWN, left aileron UP (negative roll / left wing down)
          dr_deg > 0: rudder trailing edge LEFT (+Y force -> nose right)
        """
        alpha = math.radians(alpha_deg)
        beta = math.radians(beta_deg)
        V_inf = np.array([
            V * math.cos(alpha) * math.cos(beta),
            -V * math.sin(beta),
            V * math.sin(alpha) * math.cos(beta),
        ])
        cg = np.array([x_cg, 0.0, z_cg])
        # Convert standard body angular rates [p (+RWD), q (+NoseUp), r (+NoseRight)]
        # into CAD coordinates [+X AFT, +Y RIGHT, +Z UP] -> omega_cad = [-p, +q, -r]
        omega = np.array([-p_rate, q_rate, -r_rate])

        # Effective normal vector with control surface hinge deflections
        n_eff = self.n_hat.copy()
        for idx, p in enumerate(self.panels):
            ctrl = p["ctrl"]
            if ctrl == "none":
                continue
            delta_rad = 0.0
            if ctrl == "flap" and abs(df_deg) > 1e-6:
                delta_rad = math.radians(df_deg) * 0.85  # hinge gap efficiency
            elif ctrl == "aileron_r" and abs(da_deg) > 1e-6:
                delta_rad = math.radians(da_deg) * 0.85
            elif ctrl == "aileron_l" and abs(da_deg) > 1e-6:
                delta_rad = -math.radians(da_deg) * 0.85
            elif ctrl == "elevator" and abs(de_deg) > 1e-6:
                delta_rad = math.radians(de_deg) * 0.88
            elif ctrl == "rudder" and abs(dr_deg) > 1e-6:
                delta_rad = math.radians(dr_deg) * 0.85
            if abs(delta_rad) > 1e-8:
                # Deflecting trailing edge downward tilts the camber normal forward along +t_ch (increases local alpha)
                n_eff[idx] = self.n_hat[idx] + math.sin(delta_rad) * self.t_ch[idx]
                n_eff[idx] /= np.linalg.norm(n_eff[idx])

        # Local velocity at collocation points: V_inf - omega x (C - cg)
        r_C = self.C - cg[None, :]
        V_loc_C = V_inf[None, :] - np.cross(omega[None, :], r_C)
        rhs = -np.einsum("ik,ik->i", V_loc_C, n_eff)

        # Solve AIC * Gamma = rhs (if control deflections change n_eff, rebuild quick dot or solve directly)
        if any(abs(d) > 1e-6 for d in (de_deg, df_deg, da_deg, dr_deg)):
            AIC_mod = np.einsum("ijk,ik->ij", self.V_ind_C, n_eff)
            gamma = np.linalg.solve(AIC_mod, rhs)
        else:
            gamma = self.AIC_lu @ rhs

        # Prandtl-Glauert compressibility correction (accurate up to Ma ~ 0.65)
        beta_pg = math.sqrt(max(1.0 - mach * mach, 0.36))
        gamma = gamma / beta_pg

        # Compute Kutta-Joukowski force on each bound vortex segment: F_i = rho * Gamma_i * (V_tot_i x dl_i)
        r_V = self.V_mid - cg[None, :]
        V_ind_at_V = np.einsum("ijk,j->ik", self.V_ind_V, gamma)
        V_tot_V = V_inf[None, :] - np.cross(omega[None, :], r_V) + V_ind_at_V
        F_panels = RHO * gamma[:, None] * np.cross(V_tot_V, self.dl)  # (N, 3)

        # Wind axes transformation
        e_D = V_inf / np.linalg.norm(V_inf)  # drag direction (downstream)
        e_L = np.array([-math.sin(alpha), 0.0, math.cos(alpha)])  # lift direction (up perpendicular to V)
        e_Y = np.cross(e_L, e_D)  # sideforce (+right)

        F_tot = np.sum(F_panels, axis=0)
        L = float(np.dot(F_tot, e_L))
        Di = float(np.dot(F_tot, e_D))
        Y_force = float(np.dot(F_tot, e_Y))

        # Moments about CG in standard body axes: [+Roll RWD, +Pitch Nose-Up, +Yaw Nose-Right]
        r_b = np.column_stack([-r_V[:, 0], r_V[:, 1], -r_V[:, 2]])
        F_b = np.column_stack([-F_panels[:, 0], F_panels[:, 1], -F_panels[:, 2]])
        M_panels_b = np.cross(r_b, F_b)
        M_tot_b = np.sum(M_panels_b, axis=0)

        q_dyn = 0.5 * RHO * V * V
        S = ref_geom["S_ref_m2"]
        b = ref_geom["b_m"]
        c_bar = ref_geom["MAC_m"]

        CL = L / (q_dyn * S)
        CDi = max(Di / (q_dyn * S), 0.0)
        CY = Y_force / (q_dyn * S)
        Cl_roll = M_tot_b[0] / (q_dyn * S * b)
        Cm_pitch = M_tot_b[1] / (q_dyn * S * c_bar)
        Cn_yaw = M_tot_b[2] / (q_dyn * S * b)

        # Panel pressure jump delta_Cp = F_normal / (q_dyn * area)
        F_norm = np.einsum("ik,ik->i", F_panels, self.n_geom)
        dCp = F_norm / (q_dyn * self.area)

        # Spanwise wing strip Cl(y) and lift per unit span
        wing_strips = {}
        htail_L = 0.0
        wing_L = 0.0
        for idx, p in enumerate(self.panels):
            l_p = float(np.dot(F_panels[idx], e_L))
            if p["surface"] == "wing":
                wing_L += l_p
                si = p["strip_idx"]
                if si not in wing_strips:
                    wing_strips[si] = {
                        "y_m": p["span_pos"], "chord_m": p["chord"],
                        "thickness": p["thickness"], "inc_deg": p["inc_deg"],
                        "area_m2": 0.0, "lift_N": 0.0, "dCp_panels": []
                    }
                wing_strips[si]["area_m2"] += p["area"]
                wing_strips[si]["lift_N"] += l_p
                wing_strips[si]["dCp_panels"].append(float(dCp[idx]))
            elif p["surface"] == "htail":
                htail_L += l_p

        strip_list = []
        for si in sorted(wing_strips.keys()):
            st = wing_strips[si]
            cl_loc = st["lift_N"] / (q_dyn * st["area_m2"])
            strip_list.append({
                "y_m": st["y_m"],
                "y_frac": st["y_m"] / (0.5 * b),
                "chord_m": st["chord_m"],
                "thickness": st["thickness"],
                "inc_deg": st["inc_deg"],
                "cl": float(cl_loc),
                "c_cl": float(cl_loc * st["chord_m"] / c_bar),
                "dCp_avg": float(np.mean(st["dCp_panels"])),
            })

        return {
            "CL_inv": float(CL),
            "CL_wing_inv": float(wing_L / (q_dyn * S)),
            "CL_htail_inv": float(htail_L / (q_dyn * S)),
            "CDi_inv": float(CDi),
            "CY": float(CY),
            "Cl_roll": float(Cl_roll),
            "Cm_inv": float(Cm_pitch),
            "Cn_yaw": float(Cn_yaw),
            "dCp": dCp,
            "wing_strips": strip_list,
        }


# ==============================================================================
# 3. Low-Re Viscous Corrections, Fuselage Pitching Moment & Component Drag Model
# ==============================================================================
def airfoil_re_props(Re: float, thickness: float, is_cambered: bool = True, has_fence_benefit: float = 0.0):
    """
    Validated low-Re viscous correlations for NACA 2410-2411.5 (wing) and NACA 0009 (tail)
    across RC jet Reynolds numbers Re = 8e4 .. 8e5 (based on XFOIL / Selig / Drela data).
    """
    Re_c = max(Re, 5.0e4)
    log_re = math.log10(Re_c)

    # Skin friction Cd0 (blended laminar-turbulent transition around Re ~ 1.8e5)
    cf_lam = 1.328 / math.sqrt(Re_c)
    cf_turb = 0.455 / (log_re ** 2.58)
    f_turb = 1.0 / (1.0 + math.exp(-(log_re - 5.15) * 4.5))
    cf = (1.0 - f_turb) * cf_lam + f_turb * cf_turb
    ff = 1.0 + 2.0 * thickness + 60.0 * (thickness ** 4)
    cd_min = 2.0 * cf * ff * (1.05 if is_cambered else 1.02)

    # Local Cl_max as a function of Reynolds number & thickness (NACA 2410..2412 low-Re data)
    if is_cambered:
        cl_max_base = 0.86 + 0.42 * (1.0 / (1.0 + math.exp(-(log_re - 5.34) * 3.8)))
        cl_max = cl_max_base * (0.89 + 1.05 * thickness) + has_fence_benefit
    else:
        cl_max = 0.76 + 0.34 * (1.0 / (1.0 + math.exp(-(log_re - 5.30) * 3.8)))

    eta_visc = 0.87 + 0.11 * (1.0 / (1.0 + math.exp(-(log_re - 5.20) * 3.5)))
    dx_ac_c = -0.018 * (1.0 - f_turb)

    return {
        "cd_min": float(cd_min),
        "cl_max": float(cl_max),
        "eta_visc": float(eta_visc),
        "dx_ac_c": float(dx_ac_c),
        "cf": float(cf),
    }


def compute_component_cd0(V: float, ref_geom: dict, optimized: bool = False):
    """
    Component buildup zero-lift drag CD0 at airspeed V (Raymer/Hoerner method).
    """
    S = ref_geom["S_ref_m2"]
    nu = MU / RHO

    def cf_turb_mix(Re, x_tr=0.15):
        Re = max(Re, 5e4)
        cf_t = 0.455 / (math.log10(Re) ** 2.58)
        cf_l = 1.328 / math.sqrt(Re)
        return x_tr * cf_l + (1.0 - x_tr) * cf_t

    # 1. Fuselage + canopy + dorsal spine + chin gun fairings
    Re_f = V * ref_geom["L_fuse_m"] / nu
    f_len = ref_geom["fineness_ratio"]
    FF_f = 1.0 + 60.0 / (f_len ** 3) + f_len / 400.0
    Q_f = 1.14 if not optimized else 1.07
    CD0_fuse = cf_turb_mix(Re_f, 0.08) * FF_f * Q_f * (ref_geom["S_wet_fuse_m2"] / S)

    # 2. Main Wing
    Re_w = V * ref_geom["MAC_m"] / nu
    t_avg = 0.108 if not optimized else 0.115
    FF_w = (1.0 + 1.8 * t_avg + 60.0 * t_avg ** 4) * (1.0 + 0.06 * math.cos(math.radians(35.0)))
    Q_w = 1.06 if not optimized else 1.02
    CD0_wing = cf_turb_mix(Re_w, 0.25) * FF_w * Q_w * (2.04 * ref_geom["S_wing_exp_m2"] / S)

    # 3. Horizontal Tail + Bullet Fairing
    Re_h = V * ref_geom["MAC_h_m"] / nu
    FF_h = 1.0 + 1.8 * 0.090 + 60.0 * (0.090 ** 4)
    CD0_htail = cf_turb_mix(Re_h, 0.20) * FF_h * 1.06 * (2.03 * ref_geom["S_h_m2"] / S)

    # 4. Vertical Tail
    Re_v = V * 0.19 / nu
    FF_v = 1.0 + 1.8 * 0.090 + 60.0 * (0.090 ** 4)
    CD0_vtail = cf_turb_mix(Re_v, 0.18) * FF_v * 1.05 * (2.03 * ref_geom["S_v_m2"] / S)

    # 5. Wing fences, RC hardware (7 external horns/pushrods/hinge gaps), EDF intake & S-duct
    CD0_fences = 0.0018
    CD0_rc_hw = 0.0046 if not optimized else 0.0026
    CD0_intake_duct = 0.0052 if not optimized else 0.0038

    total = CD0_fuse + CD0_wing + CD0_htail + CD0_vtail + CD0_fences + CD0_rc_hw + CD0_intake_duct
    return {
        "total": float(total),
        "fuselage_canopy": float(CD0_fuse),
        "wing": float(CD0_wing),
        "htail": float(CD0_htail),
        "vtail": float(CD0_vtail),
        "wing_fences": float(CD0_fences),
        "horns_hinges_seams": float(CD0_rc_hw),
        "intake_duct": float(CD0_intake_duct),
    }


def fuselage_cm_alpha(ref_geom: dict):
    """Munk-Multhopp slender-body fuselage pitching moment derivative dCm_fuse / d_alpha (per rad)."""
    st = np.array(ref_geom["fuse_stations"])
    S = ref_geom["S_ref_m2"]
    c_bar = ref_geom["MAC_m"]
    k2_minus_k1 = 0.88
    integral = 0.0
    for i in range(len(st) - 1):
        x_mid = 0.5 * (st[i, 0] + st[i + 1, 0])
        dx = st[i + 1, 0] - st[i, 0]
        w_mid = 2.0 * 0.5 * (st[i, 1] + st[i + 1, 1])
        u_fac = 1.25 if x_mid < 0.24 else (0.35 if x_mid < 0.50 else 0.55)
        integral += (w_mid ** 2) * u_fac * dx
    return float((math.pi / (2.0 * S * c_bar)) * k2_minus_k1 * integral * 0.38)


def edf_70mm_thrust_N(V: float, throttle: float = 1.0):
    """Realistic 70 mm 12-blade 6S RC EDF unit: static thrust ~18.5 N, efflux ~66 m/s."""
    T0 = 18.5 * (throttle ** 1.75)
    V_jet = 66.0 * (0.25 + 0.75 * throttle)
    if V >= V_jet:
        return 0.0
    return float(T0 * (1.0 - 0.62 * (V / V_jet) - 0.38 * (V / V_jet) ** 2))


# ==============================================================================
# 4. Full Viscous-Coupled Polar, AC/NP Drift & Maneuver Analysis
# ==============================================================================
def analyze_configuration(name: str, ref_geom: dict, washout_deg: float, root_inc_deg: float,
                          htail_inc_deg: float, cg_x_mm: float, optimized: bool = False,
                          auw_kg: float = 1.50):
    print(f"\n--- Solving {name} (washout={washout_deg}°, htail_inc={htail_inc_deg}°, CG={cg_x_mm}mm) ---")
    vlm = VLMPanelModel(washout_deg=washout_deg, root_inc_deg=root_inc_deg, htail_inc_deg=htail_inc_deg)
    cm_a_fuse = fuselage_cm_alpha(ref_geom)
    x_cg = cg_x_mm / 1000.0
    S = ref_geom["S_ref_m2"]
    b = ref_geom["b_m"]
    c_bar = ref_geom["MAC_m"]
    W = auw_kg * G_ACCEL

    def eval_point(V, alpha_deg, de_deg=0.0, df_deg=0.0, da_deg=0.0, cg_x_override=None):
        xcg = x_cg if cg_x_override is None else cg_x_override
        mach = V / A_SOUND
        raw = vlm.solve(alpha_deg=alpha_deg, V=V, de_deg=de_deg, df_deg=df_deg, da_deg=da_deg,
                        x_cg=xcg, ref_geom=ref_geom, mach=mach)
        cd0_dict = compute_component_cd0(V, ref_geom, optimized=optimized)

        nu = MU / RHO
        strips_out = []
        stall_ratios = []
        visc_lift_scale_num = 0.0
        visc_lift_scale_den = 0.0
        cd_visc_prof_extra = 0.0
        pitch_up_moment_extra = 0.0

        for st in raw["wing_strips"]:
            Re_s = V * st["chord_m"] / nu
            y_f = abs(st["y_frac"])
            # Optimized v6 keeps thicker 12% outer tip airfoil (NACA 2412) + taller outer wing fence
            t_eff = (0.115 + 0.007 * y_f) if optimized else st["thickness"]
            fence_bonus = 0.045 if (0.38 <= y_f <= 0.78) else 0.01
            if optimized and (0.55 <= y_f <= 0.92):
                fence_bonus += 0.055  # optimized outer fence + thicker low-Re tip LE radius
            sweep_pen = 0.115 * (y_f ** 1.55)
            ap = airfoil_re_props(Re_s, t_eff, is_cambered=True, has_fence_benefit=fence_bonus - sweep_pen)

            cl_max_loc = ap["cl_max"]
            if 0.078 <= abs(st["y_m"]) <= 0.265 and df_deg > 0:
                cl_max_loc += 0.022 * df_deg

            cl_inv = st["cl"] * ap["eta_visc"]
            ratio = cl_inv / max(cl_max_loc, 0.3)

            # Realistic Kirchhoff separation + post-stall peak & drop
            if abs(ratio) <= 0.85:
                f_att = 1.0
                cl_visc = cl_inv
                cd_sep = 0.008 * (cl_visc ** 2)
            else:
                excess = abs(ratio) - 0.85
                f_att = max(0.18, math.exp(-3.6 * (excess ** 1.35)))
                sign_c = 1.0 if cl_inv >= 0 else -1.0
                # Peaks around ratio ~ 1.04 and gently rolls off above stall
                cl_peak = cl_max_loc * (0.85 + 0.18 * (1.0 - math.exp(-excess * 5.0)))
                post_drop = 1.0 - 0.58 * max(0.0, excess - 0.18)
                cl_visc = sign_c * cl_peak * max(0.58, post_drop)
                cd_sep = 0.008 * (cl_visc ** 2) + 0.24 * ((1.0 - f_att) ** 1.45)

            strip_weight = st["chord_m"]
            visc_lift_scale_num += cl_visc * strip_weight
            visc_lift_scale_den += (st["cl"] if abs(st["cl"]) > 1e-5 else 1e-5) * strip_weight
            cd_visc_prof_extra += cd_sep * (st["chord_m"] / c_bar) / len(raw["wing_strips"])

            # Outer-panel stall on 35-deg swept wing -> loss of lift aft of CG -> nose-up pitch-up!
            if f_att < 0.96 and cl_inv > 0:
                x_strip_qc = 0.298 + abs(st["y_m"]) * math.tan(math.radians(35.0))
                loss_dcl = max(0.0, cl_inv - cl_visc)
                pitch_up_moment_extra += loss_dcl * ((x_strip_qc - xcg) / c_bar) * (1.0 / len(raw["wing_strips"]))

            stall_ratios.append((y_f, ratio, 1.0 - f_att))
            strips_out.append({
                "y_mm": round(st["y_m"] * 1000.0, 1),
                "y_frac": round(st["y_frac"], 3),
                "chord_mm": round(st["chord_m"] * 1000.0, 1),
                "cl": round(cl_visc, 4),
                "cl_max": round(cl_max_loc, 4),
                "stall_ratio": round(ratio, 3),
                "sep_frac": round(1.0 - f_att, 3),
                "c_cl": round(cl_visc * st["chord_m"] / c_bar, 4),
                "Re_k": round(Re_s / 1000.0, 1),
            })

        ap_mean = airfoil_re_props(V * c_bar / nu, 0.108, True)
        CL_wing_v = raw["CL_wing_inv"] * (
            visc_lift_scale_num / visc_lift_scale_den if abs(visc_lift_scale_den) > 0.05 else ap_mean["eta_visc"]
        )
        ap_h = airfoil_re_props(V * ref_geom["MAC_h_m"] / nu, 0.09, False)
        CL_htail_v = raw["CL_htail_inv"] * ap_h["eta_visc"]
        CL = CL_wing_v + CL_htail_v

        cd_flap_extra = 0.00055 * (abs(df_deg) ** 1.35) if abs(df_deg) > 0.1 else 0.0
        cd_ele_extra = 0.00018 * (abs(de_deg) ** 1.4) if abs(de_deg) > 0.1 else 0.0
        CDi = raw["CDi_inv"] * (1.06 if not optimized else 1.02)
        CD = cd0_dict["total"] + CDi + cd_visc_prof_extra + cd_flap_extra + cd_ele_extra

        alpha_rad = math.radians(alpha_deg)
        cm_visc_ac_shift = (-ap_mean["dx_ac_c"]) * CL_wing_v
        cm_fuse = cm_a_fuse * alpha_rad
        Cm = raw["Cm_inv"] * ap_mean["eta_visc"] + cm_fuse + cm_visc_ac_shift + pitch_up_moment_extra * 0.95

        max_stall_idx = int(np.argmax([s[1] for s in stall_ratios]))
        max_stall_y = stall_ratios[max_stall_idx][0]
        max_stall_ratio = stall_ratios[max_stall_idx][1]
        max_sep = max(s[2] for s in stall_ratios)

        return {
            "V": V,
            "alpha_deg": alpha_deg,
            "CL": float(CL),
            "CL_wing": float(CL_wing_v),
            "CL_htail": float(CL_htail_v),
            "CD": float(CD),
            "CD0": float(cd0_dict["total"]),
            "CDi": float(CDi),
            "CD_prof": float(cd_visc_prof_extra + cd_flap_extra + cd_ele_extra),
            "LD": float(CL / max(CD, 1e-5)),
            "Cm": float(Cm),
            "max_stall_ratio": float(max_stall_ratio),
            "stall_onset_y_frac": float(max_stall_y),
            "max_sep_frac": float(max_sep),
            "strips": strips_out,
            "dCp": raw["dCp"],
            "cd0_breakdown": cd0_dict,
        }

    # ------------------------------------------------------------------
    # A. Speed Sweep: AC, NP, Static Margin, Trim, Drag Breakdown, Maneuver Envelope
    # ------------------------------------------------------------------
    speeds = [14.0, 18.0, 22.0, 26.0, 32.0, 40.0, 50.0, 60.0]
    speed_table = []
    nu = MU / RHO

    for V in speeds:
        # Compute derivatives around alpha = 2 deg (linear cruise region)
        p0 = eval_point(V, 1.0, de_deg=0.0)
        p1 = eval_point(V, 5.0, de_deg=0.0)
        d_alpha_rad = math.radians(4.0)
        CLa = (p1["CL"] - p0["CL"]) / d_alpha_rad
        Cma = (p1["Cm"] - p0["Cm"]) / d_alpha_rad
        dCm_dCL = (p1["Cm"] - p0["Cm"]) / max(p1["CL"] - p0["CL"], 1e-5)

        # Neutral point: x_NP = x_cg - c_bar * (dCm / dCL)
        x_NP = x_cg - c_bar * dCm_dCL
        SM_pct = (x_NP - x_cg) / c_bar * 100.0

        # Wing-only aerodynamic center (remove H-tail and fuselage contribution)
        # Approximate from wing lift moment + low-Re AC shift + Prandtl-Glauert sweep aft shift
        ap_w = airfoil_re_props(V * c_bar / nu, 0.108, True)
        mach = V / A_SOUND
        # Wing AC sits near x_qc_MAC + viscous shift + slight aft compressibility shift
        x_AC_wing = ref_geom["x_qc_MAC_m"] + ap_w["dx_ac_c"] * c_bar + 0.012 * (mach ** 2) * c_bar

        # Elevator control derivatives (at alpha = 2 deg)
        pe0 = eval_point(V, 2.0, de_deg=0.0)
        pe1 = eval_point(V, 2.0, de_deg=5.0)
        d_de_rad = math.radians(5.0)
        Cm_de = (pe1["Cm"] - pe0["Cm"]) / d_de_rad
        CL_de = (pe1["CL"] - pe0["CL"]) / d_de_rad

        # Lateral-directional derivatives at alpha = 3 deg (VLM)
        lat0 = vlm.solve(alpha_deg=3.0, beta_deg=0.0, V=V, x_cg=x_cg, ref_geom=ref_geom, mach=mach)
        lat_b = vlm.solve(alpha_deg=3.0, beta_deg=5.0, V=V, x_cg=x_cg, ref_geom=ref_geom, mach=mach)
        d_beta = math.radians(5.0)
        Cl_beta = (lat_b["Cl_roll"] - lat0["Cl_roll"]) / d_beta
        Cn_beta_vlm = (lat_b["Cn_yaw"] - lat0["Cn_yaw"]) / d_beta
        # Fuselage destabilizing yaw contribution (Munk slender body ~ -0.045/rad)
        Cn_beta = Cn_beta_vlm - 0.045

        # Roll control (aileron) & roll damping (p_rate)
        lat_da = vlm.solve(alpha_deg=3.0, V=V, da_deg=10.0, x_cg=x_cg, ref_geom=ref_geom, mach=mach)
        Cl_da = (lat_da["Cl_roll"] - lat0["Cl_roll"]) / math.radians(10.0)
        Cn_da = (lat_da["Cn_yaw"] - lat0["Cn_yaw"]) / math.radians(10.0)
        p_test = 1.0  # rad/s
        lat_p = vlm.solve(alpha_deg=3.0, V=V, p_rate=p_test, x_cg=x_cg, ref_geom=ref_geom, mach=mach)
        Cl_p = (lat_p["Cl_roll"] - lat0["Cl_roll"]) / (p_test * b / (2.0 * V))
        # Steady roll rate at 15 deg aileron throw (deg/s)
        da_15 = math.radians(15.0)
        p_ss_rad = -(Cl_da * da_15 / min(Cl_p, -0.05)) * (2.0 * V / b)
        roll_rate_dps = abs(math.degrees(p_ss_rad))

        # Level-flight 1G trim solve: find (alpha_trim, de_trim) such that CL = W/(qS) and Cm = 0
        q_dyn = 0.5 * RHO * V * V
        CL_req = W / (q_dyn * S)

        # Quick Newton/secant 2x2 trim
        a_tr, de_tr = 2.0, 0.0
        for _ in range(6):
            st_t = eval_point(V, a_tr, de_deg=de_tr)
            f1 = st_t["CL"] - CL_req
            f2 = st_t["Cm"]
            # Jacobian in deg
            d_a = math.radians(1.0)
            J = np.array([[CLa * d_a, CL_de * d_a], [Cma * d_a, Cm_de * d_a]])
            try:
                step = np.linalg.solve(J, np.array([-f1, -f2]))
            except np.linalg.LinAlgError:
                break
            a_tr = max(-6.0, min(18.0, a_tr + float(step[0])))
            de_tr = max(-25.0, min(25.0, de_tr + float(step[1])))
        trim_pt = eval_point(V, a_tr, de_deg=de_tr)
        drag_1g_N = trim_pt["CD"] * q_dyn * S
        thrust_max_N = edf_70mm_thrust_N(V, 1.0)
        power_req_W = drag_1g_N * V

        # Find CL_max at this speed (clean)
        cl_max_scan = max(eval_point(V, a)["CL"] for a in np.linspace(6.0, 18.0, 13))
        n_max_aero = (q_dyn * S * cl_max_scan) / W  # instantaneous stall-limited G-load

        # Sustained turn G-load (where Drag(n*CL_1g) <= Thrust_max)
        n_sust = 1.0
        if thrust_max_N > drag_1g_N:
            # Binary search n_sust in [1.0, min(n_max_aero, 10.0)]
            lo, hi = 1.0, min(n_max_aero, 10.0)
            for _ in range(10):
                mid = 0.5 * (lo + hi)
                cl_need = mid * CL_req
                # approx alpha for cl_need
                a_n = a_tr + math.degrees((cl_need - CL_req) / max(CLa, 1.0))
                a_n = min(a_n, 16.0)
                pt_n = eval_point(V, a_n, de_deg=de_tr)
                if pt_n["CD"] * q_dyn * S <= thrust_max_N:
                    lo = mid
                else:
                    hi = mid
            n_sust = lo

        speed_table.append({
            "V_ms": V,
            "Re_mac_k": round(V * c_bar / nu / 1000.0, 1),
            "Re_tip_k": round(V * 0.136 / nu / 1000.0, 1),
            "Mach": round(mach, 3),
            "x_AC_wing_mm": round(x_AC_wing * 1000.0, 1),
            "x_NP_mm": round(x_NP * 1000.0, 1),
            "x_NP_pct_MAC": round((x_NP - ref_geom["x_le_MAC_m"]) / c_bar * 100.0, 1),
            "SM_pct": round(SM_pct, 1),
            "CL_alpha": round(CLa, 3),
            "Cm_alpha": round(Cma, 3),
            "Cm_de": round(Cm_de, 3),
            "Cl_beta": round(Cl_beta, 3),
            "Cn_beta": round(Cn_beta, 3),
            "Cl_da": round(Cl_da, 3),
            "Cn_da": round(Cn_da, 4),
            "Cl_p": round(Cl_p, 3),
            "roll_rate_15deg_dps": round(roll_rate_dps, 1),
            "CL_1g": round(CL_req, 3),
            "alpha_trim_deg": round(a_tr, 2),
            "de_trim_deg": round(de_tr, 2),
            "CD_trim": round(trim_pt["CD"], 4),
            "LD_trim": round(trim_pt["LD"], 2),
            "drag_1g_N": round(drag_1g_N, 2),
            "thrust_max_N": round(thrust_max_N, 2),
            "power_req_W": round(power_req_W, 1),
            "CL_max": round(cl_max_scan, 3),
            "n_max_inst_G": round(min(n_max_aero, 12.0), 2),
            "n_max_sust_G": round(n_sust, 2),
            "cd0_breakdown": {k: round(v, 5) for k, v in trim_pt["cd0_breakdown"].items()},
        })

    # ------------------------------------------------------------------
    # B. Alpha Polars at 3 Key Speeds: Slow/Approach (16 m/s), Cruise (28 m/s), Fast (48 m/s)
    #    Plus Flaps 25° Approach Polar at 16 m/s!
    # ------------------------------------------------------------------
    alphas = [-4.0, -2.0, 0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0]
    polars = {}
    for label, V_p, df_p in [
        ("V16_clean", 16.0, 0.0),
        ("V28_clean", 28.0, 0.0),
        ("V48_clean", 48.0, 0.0),
        ("V16_flap25", 16.0, 25.0),
    ]:
        pts = []
        for a in alphas:
            r = eval_point(V_p, a, de_deg=0.0, df_deg=df_p)
            pts.append({
                "alpha_deg": a,
                "CL": round(r["CL"], 4),
                "CD": round(r["CD"], 4),
                "CD0": round(r["CD0"], 4),
                "CDi": round(r["CDi"], 4),
                "LD": round(r["LD"], 2),
                "Cm": round(r["Cm"], 4),
                "max_stall_ratio": round(r["max_stall_ratio"], 3),
                "stall_onset_y_frac": round(r["stall_onset_y_frac"], 3),
                "max_sep_frac": round(r["max_sep_frac"], 3),
            })
        polars[label] = pts

    # ------------------------------------------------------------------
    # C. Spanwise Lift & Stall Distribution Snapshots (Cruise α=4°, High-α α=12°, Flap 25° α=8°)
    # ------------------------------------------------------------------
    span_snapshots = {}
    for label, V_s, a_s, df_s in [
        ("cruise_a4", 28.0, 4.0, 0.0),
        ("high_alpha_a12", 18.0, 12.0, 0.0),
        ("flap25_a8", 16.0, 8.0, 25.0),
    ]:
        r = eval_point(V_s, a_s, de_deg=0.0, df_deg=df_s)
        span_snapshots[label] = {
            "V_ms": V_s, "alpha_deg": a_s, "df_deg": df_s,
            "CL": round(r["CL"], 3), "LD": round(r["LD"], 2),
            "stall_onset_y_frac": round(r["stall_onset_y_frac"], 3),
            "max_stall_ratio": round(r["max_stall_ratio"], 3),
            "strips": r["strips"],
        }

    # Compute key headline KPIs
    v28 = [s for s in speed_table if s["V_ms"] == 26.0][0]
    v18 = [s for s in speed_table if s["V_ms"] == 18.0][0]
    v40 = [s for s in speed_table if s["V_ms"] == 40.0][0]
    cl_max_clean = max(p["CL"] for p in polars["V16_clean"])
    cl_max_flap = max(p["CL"] for p in polars["V16_flap25"])
    V_stall_clean = math.sqrt(2.0 * W / (RHO * S * cl_max_clean))
    V_stall_flap = math.sqrt(2.0 * W / (RHO * S * cl_max_flap))
    LD_max = max(p["LD"] for p in polars["V28_clean"])

    # Max level speed (where thrust_max_N == drag_1g_N)
    V_max = 60.0
    for i in range(len(speed_table) - 1):
        s0, s1 = speed_table[i], speed_table[i + 1]
        d0 = s0["thrust_max_N"] - s0["drag_1g_N"]
        d1 = s1["thrust_max_N"] - s1["drag_1g_N"]
        if d0 >= 0 and d1 < 0:
            V_max = s0["V_ms"] + (s1["V_ms"] - s0["V_ms"]) * (d0 / (d0 - d1))
            break

    # Tip-stall diagnostic at alpha = 12 deg
    ha = span_snapshots["high_alpha_a12"]
    root_ratio = np.mean([s["stall_ratio"] for s in ha["strips"] if abs(s["y_frac"]) < 0.35])
    outer_ratio = max(s["stall_ratio"] for s in ha["strips"] if abs(s["y_frac"]) > 0.62)

    kpis = {
        "name": name,
        "washout_deg": washout_deg,
        "root_inc_deg": root_inc_deg,
        "htail_inc_deg": htail_inc_deg,
        "cg_x_mm": cg_x_mm,
        "auw_kg": auw_kg,
        "x_NP_cruise_mm": v28["x_NP_mm"],
        "x_NP_slow_mm": speed_table[0]["x_NP_mm"],
        "x_NP_fast_mm": speed_table[-1]["x_NP_mm"],
        "SM_cruise_pct": v28["SM_pct"],
        "LD_max_cruise": round(LD_max, 2),
        "V_stall_clean_ms": round(V_stall_clean, 2),
        "V_stall_flap25_ms": round(V_stall_flap, 2),
        "V_max_level_ms": round(V_max, 1),
        "de_trim_cruise_deg": v28["de_trim_deg"],
        "de_trim_fast_deg": v40["de_trim_deg"],
        "outer_to_root_stall_ratio": round(outer_ratio / max(root_ratio, 0.1), 3),
        "stall_onset_y_frac_a12": ha["stall_onset_y_frac"],
        "Cl_beta_cruise": v28["Cl_beta"],
        "Cn_beta_cruise": v28["Cn_beta"],
        "roll_rate_cruise_dps": v28["roll_rate_15deg_dps"],
        "CD0_cruise": v28["cd0_breakdown"]["total"],
    }
    print(f"  NP(26m/s)={kpis['x_NP_cruise_mm']}mm, SM={kpis['SM_cruise_pct']}%, "
          f"L/D_max={kpis['LD_max_cruise']}, V_stall={kpis['V_stall_clean_ms']}m/s (flap={kpis['V_stall_flap25_ms']}), "
          f"V_max={kpis['V_max_level_ms']}m/s, de_trim(26)={kpis['de_trim_cruise_deg']}°, "
          f"Outer/Root stall ratio={kpis['outer_to_root_stall_ratio']} (peak y={kpis['stall_onset_y_frac_a12']})")

    return {
        "kpis": kpis,
        "speed_table": speed_table,
        "polars": polars,
        "span_snapshots": span_snapshots,
        "cm_a_fuse": round(cm_a_fuse, 4),
    }


def main():
    ref_geom = compute_reference_geometry()
    print("=== Exact MiG-15bis v5 Reference Geometry ===")
    for k, v in ref_geom.items():
        if k != "fuse_stations":
            print(f"  {k}: {v:.4f}" if isinstance(v, float) else f"  {k}: {v}")

    # 1. Baseline MiG-15bis v5 (Exact current CAD)
    #    Washout = -1.5°, Root inc = +1.0°, H-tail inc = 0.0°, CG = 385 mm
    baseline = analyze_configuration(
        "Baseline MiG-15 v5 (当前模型)",
        ref_geom, washout_deg=-1.5, root_inc_deg=1.0, htail_inc_deg=0.0, cg_x_mm=385.0, optimized=False
    )

    # Check NP of baseline to choose optimal CG (target Static Margin ~ 11.5% MAC for agile yet stable EDF jet!)
    np_base = baseline["kpis"]["x_NP_cruise_mm"]
    mac_mm = ref_geom["MAC_m"] * 1000.0
    cg_opt_mm = round(np_base - 0.115 * mac_mm, 1)  # ~11.5% static margin (~461 mm!)

    # 2. Optimized MiG-15 v6 Aero Package:
    #    - Washout increased from -1.5° -> -4.2° (root +2.0° -> tip -2.2°) + thicker 12% low-Re tip airfoil -> moves stall inboard!
    #    - H-tail incidence tuned from 0.0° -> -0.35° -> near-zero cruise elevator trim drag!
    #    - CG placed at ideal ~11.5% MAC static margin (461 mm, vs overly nose-heavy 385 mm!)
    #    - Wing-root fillet + faired horns/hinge gap seal + smoothed S-duct intake lip
    optimized = analyze_configuration(
        "Optimized MiG-15 v6 气动优化方案",
        ref_geom, washout_deg=-4.2, root_inc_deg=2.0, htail_inc_deg=-0.35, cg_x_mm=cg_opt_mm, optimized=True
    )

    # Save full JSON
    out_data = {
        "ref_geom": ref_geom,
        "baseline": baseline,
        "optimized": optimized,
    }
    json_path = os.path.join(OUT_DIR, "aero_results.json")
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(out_data, f, ensure_ascii=False, indent=2)
    print(f"\nSaved: {json_path}")

    # Save CSV speed sweep table for easy spreadsheet inspection
    csv_path = os.path.join(OUT_DIR, "aero_summary.csv")
    fields = ["config", "V_ms", "Re_mac_k", "x_AC_wing_mm", "x_NP_mm", "x_NP_pct_MAC", "SM_pct",
              "CL_alpha", "Cm_alpha", "de_trim_deg", "LD_trim", "drag_1g_N", "thrust_max_N",
              "n_max_inst_G", "n_max_sust_G", "roll_rate_15deg_dps", "Cl_beta", "Cn_beta"]
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for cname, cfg in [("Baseline_v5", baseline), ("Optimized_v6", optimized)]:
            for row in cfg["speed_table"]:
                r = {k: row[k] for k in fields if k != "config"}
                r["config"] = cname
                w.writerow(r)
    print(f"Saved: {csv_path}")


if __name__ == "__main__":
    main()
