#!/usr/bin/env python3
"""Offline gas spring parameter identification from ChassisTelemetry JSONL or CSV logs.

Reproduces the exact five-bar kinematics, numerical Jacobian, and gas spring lever-arm
geometry from src/chassis/leg/leg_kinematics.cpp and src/chassis/leg/gas_spring.h, then
solves linear least squares per leg for:

    F(L_s, L_s_dot) = F_ref + k * (L_ref - L_s) - c * L_s_dot - f_c * sign(L_s_dot)

Using suspended (or flat-ground standing) quasi-static torque balance:

    tau_fb(t) - tau_grav(q(t)) = -g(q(t)) * F(L_s(t), L_s_dot(t))

where g(q) = dL_s / dq is the spring length Jacobian in motor joint coordinates [D, B].
"""
import argparse
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
import lqr_robot_dynamics as dynamics  # noqa: E402

GRAVITY_M_S2 = 9.80665
JACOBIAN_STEP_RAD = 1.0e-6
LEFT_HARDWARE = {'branch': 1, 'leg_coordinate_sign': -1.0}
RIGHT_HARDWARE = {'branch': -1, 'leg_coordinate_sign': 1.0}


def load_chassis_geometry(config_path: Path) -> dict:
    data = yaml.safe_load(config_path.read_text())
    mech = data['mechanics']
    geom = mech['leg_geometry_m']
    spring = data['gas_spring']
    hw = data['hardware']
    return {
        'joint_b_zero_offset': float(mech['joint_b_zero_offset_rad']),
        'joint_d_zero_offset': float(mech['joint_d_zero_offset_rad']),
        'robot_mass_kg': float(mech['robot_mass_kg']),
        'wheel_mass_kg': float(data['support_force_estimator']['wheel_mass_kg']),
        'ab': float(geom['ab']),
        'bc': float(geom['bc']),
        'cd': float(geom['cd']),
        'ad': float(geom['ad']),
        'ag': float(geom['ag']),
        'gh': float(geom['gh']),
        'upper_along_ag': float(spring.get('spring_upper_along_ag_m', 0.0)),
        'left_upper_offset': float(spring['left_spring_upper_offset_m']),
        'right_upper_offset': float(spring['right_spring_upper_offset_m']),
        'lower_distance': float(spring['spring_lower_distance_m']),
        'left_leg_angle_offset': float(hw['left']['leg_angle_offset_rad']),
        'right_leg_angle_offset': float(hw['right']['leg_angle_offset_rad']),
    }


def forward_kinematics(phi_d: float, phi_b: float, branch: int, geom: dict):
    """Exact replica of dust_control::chassis::ForwardKinematics."""
    link_d = phi_d + geom['joint_d_zero_offset']
    link_b = phi_b + geom['joint_b_zero_offset']
    bx = geom['ab'] * math.cos(link_b)
    bz = -geom['ab'] * math.sin(link_b)
    dx = geom['ad'] * math.cos(link_d)
    dz = -geom['ad'] * math.sin(link_d)
    gx = geom['ag'] * math.cos(link_d)
    gz = -geom['ag'] * math.sin(link_d)

    dbx = dx - bx
    dbz = dz - bz
    distance = math.hypot(dbx, dbz)
    if distance > geom['bc'] + geom['cd'] - 1.0e-9 or distance < 1.0e-9:
        return None

    a = (geom['bc'] ** 2 - geom['cd'] ** 2 + distance ** 2) / (2.0 * distance)
    h = math.sqrt(max(0.0, geom['bc'] ** 2 - a ** 2))
    px = bx + a * dbx / distance
    pz = bz + a * dbz / distance
    if branch == 1:
        cx = px - h * dbz / distance
        cz = pz + h * dbx / distance
    else:
        cx = px + h * dbz / distance
        cz = pz - h * dbx / distance

    dcx = cx - dx
    dcz = cz - dz
    dc_length = math.hypot(dcx, dcz)
    if dc_length < 1.0e-12:
        return None

    hx = gx + geom['gh'] * dcx / dc_length
    hz = gz + geom['gh'] * dcz / dc_length
    return hx, hz


def leg_kinematics_and_spring(side: str, q_b: float, q_d: float,
                              dq_b: float, dq_d: float, geom: dict):
    """Compute leg kinematics, Jacobian [D, B], and gas spring length/Jacobian."""
    hw = LEFT_HARDWARE if side == 'left' else RIGHT_HARDWARE
    branch = hw['branch']
    fk = forward_kinematics(q_d, q_b, branch, geom)
    if fk is None:
        return None
    hx, hz = fk
    length = math.hypot(hx, hz)
    if length < 1.0e-4:
        return None

    fk_dp = forward_kinematics(q_d + JACOBIAN_STEP_RAD, q_b, branch, geom)
    fk_dm = forward_kinematics(q_d - JACOBIAN_STEP_RAD, q_b, branch, geom)
    fk_bp = forward_kinematics(q_d, q_b + JACOBIAN_STEP_RAD, branch, geom)
    fk_bm = forward_kinematics(q_d, q_b - JACOBIAN_STEP_RAD, branch, geom)
    if None in (fk_dp, fk_dm, fk_bp, fk_bm):
        return None

    jac = np.array([
        [(fk_dp[0] - fk_dm[0]) / (2.0 * JACOBIAN_STEP_RAD),
         (fk_bp[0] - fk_bm[0]) / (2.0 * JACOBIAN_STEP_RAD)],
        [(fk_dp[1] - fk_dm[1]) / (2.0 * JACOBIAN_STEP_RAD),
         (fk_bp[1] - fk_bm[1]) / (2.0 * JACOBIAN_STEP_RAD)],
    ], dtype=float)

    # Spring attachment geometry matching src/chassis/leg/gas_spring.h
    ag = geom['ag']
    gh = geom['gh']
    ratio = geom['lower_distance'] / gh
    coeff = 1.0 - ratio - geom['upper_along_ag'] / ag
    upper_offset = geom['left_upper_offset'] if side == 'left' else geom['right_upper_offset']
    normal_ratio = upper_offset / ag
    link_d = q_d + geom['joint_d_zero_offset']
    gx = ag * math.cos(link_d)
    gz = -ag * math.sin(link_d)
    sx = coeff * gx + ratio * hx + normal_ratio * gz
    sz = coeff * gz + ratio * hz - normal_ratio * gx
    spring_length = math.hypot(sx, sz)
    if not math.isfinite(spring_length) or spring_length < 1.0e-6:
        return None

    # d|Q - P| / d[q_D, q_B]
    g_spring = np.zeros(2, dtype=float)
    for col in range(2):
        dx = ratio * jac[0, col] + (coeff * gz - normal_ratio * gx if col == 0 else 0.0)
        dz = ratio * jac[1, col] - (coeff * gx + normal_ratio * gz if col == 0 else 0.0)
        g_spring[col] = (sx * dx + sz * dz) / spring_length
    if not np.all(np.isfinite(g_spring)):
        return None

    dq = np.array([dq_d, dq_b], dtype=float)
    spring_vel = float(g_spring @ dq)

    raw_angle = math.atan2(hx, -hz)
    offset = geom['left_leg_angle_offset'] if side == 'left' else geom['right_leg_angle_offset']
    cal_angle = hw['leg_coordinate_sign'] * math.remainder(raw_angle - offset, 2.0 * math.pi)

    # dL/d[q_D, q_B] and d(alpha)/d[q_D, q_B]
    d_length_dq = (hx * jac[0, :] + hz * jac[1, :]) / length
    d_alpha_dq = hw['leg_coordinate_sign'] * (-hz * jac[0, :] + hx * jac[1, :]) / (length ** 2)

    return {
        'hx': hx,
        'hz': hz,
        'leg_length_m': length,
        'leg_angle_rad': cal_angle,
        'jacobian': jac,
        'd_length_dq': d_length_dq,
        'd_alpha_dq': d_alpha_dq,
        'spring_length_m': spring_length,
        'spring_velocity_m_s': spring_vel,
        'g_spring_db': g_spring,  # [dL_s/dq_D, dL_s/dq_B]
    }


def inverse_kinematics(target_hx: float, target_hz: float, branch: int,
                       geom: dict, seed_d: float = 0.0, seed_b: float = 0.0):
    """Damped least-squares IK mirroring src/chassis/leg/leg_kinematics.cpp."""
    phi_d, phi_b = seed_d, seed_b
    for _ in range(32):
        fk = forward_kinematics(phi_d, phi_b, branch, geom)
        if fk is None:
            return None
        ex, ez = target_hx - fk[0], target_hz - fk[1]
        if math.hypot(ex, ez) <= 1.0e-6:
            return phi_d, phi_b
        fk_dp = forward_kinematics(phi_d + JACOBIAN_STEP_RAD, phi_b, branch, geom)
        fk_dm = forward_kinematics(phi_d - JACOBIAN_STEP_RAD, phi_b, branch, geom)
        fk_bp = forward_kinematics(phi_d, phi_b + JACOBIAN_STEP_RAD, branch, geom)
        fk_bm = forward_kinematics(phi_d, phi_b - JACOBIAN_STEP_RAD, branch, geom)
        if None in (fk_dp, fk_dm, fk_bp, fk_bm):
            return None
        jac = np.array([
            [(fk_dp[0] - fk_dm[0]) / (2.0 * JACOBIAN_STEP_RAD),
             (fk_bp[0] - fk_bm[0]) / (2.0 * JACOBIAN_STEP_RAD)],
            [(fk_dp[1] - fk_dm[1]) / (2.0 * JACOBIAN_STEP_RAD),
             (fk_bp[1] - fk_bm[1]) / (2.0 * JACOBIAN_STEP_RAD)],
        ])
        damped = jac @ jac.T + 1.0e-5 * np.eye(2)
        dq = jac.T @ np.linalg.solve(damped, np.array([ex, ez]))
        phi_d += float(np.clip(dq[0], -0.12, 0.12))
        phi_b += float(np.clip(dq[1], -0.12, 0.12))
    fk = forward_kinematics(phi_d, phi_b, branch, geom)
    if fk is not None and math.hypot(target_hx - fk[0], target_hz - fk[1]) <= 5.0e-4:
        return phi_d, phi_b
    return None


def spring_length_at_leg_pose(side: str, leg_length_m: float, geom: dict,
                              calibrated_angle_rad: float = 0.0):
    """Solve IK for a nominal leg pose and return the corresponding gas spring length."""
    hw = LEFT_HARDWARE if side == 'left' else RIGHT_HARDWARE
    offset = geom['left_leg_angle_offset'] if side == 'left' else geom['right_leg_angle_offset']
    raw_angle = (offset - calibrated_angle_rad if hw['leg_coordinate_sign'] < 0.0
                 else calibrated_angle_rad + offset)
    target_hx = leg_length_m * math.sin(raw_angle)
    target_hz = -leg_length_m * math.cos(raw_angle)
    seeds = sorted(((sd, sb) for sd in range(-3, 4) for sb in range(-3, 4)),
                   key=lambda pair: (pair[0] * pair[0] + pair[1] * pair[1], abs(pair[0]), abs(pair[1])))
    for sd, sb in seeds:
            sol = inverse_kinematics(target_hx, target_hz, hw['branch'], geom, float(sd), float(sb))
            if sol is not None:
                kin = leg_kinematics_and_spring(side, sol[1], sol[0], 0.0, 0.0, geom)
                if kin is not None:
                    return kin['spring_length_m']
    return None


def leg_com_and_slope(leg_samples: list[dict], leg_length_m: float):
    """Interpolate leg COM from wheel and d(c_wheel)/dL from leg_mass_properties CSV."""
    lengths = np.array([s['leg_length_m'] for s in leg_samples], dtype=float)
    coms = np.array([s['leg_com_from_wheel_m'] for s in leg_samples], dtype=float)
    slopes = np.diff(coms) / np.diff(lengths)
    clamped = float(np.clip(leg_length_m, lengths[0], lengths[-1]))
    com = float(np.interp(clamped, lengths, coms))
    idx = int(np.clip(np.searchsorted(lengths, clamped, side='right') - 1, 0, len(slopes) - 1))
    return com, float(slopes[idx])


def gravity_torque_db(kin: dict, leg_samples: list[dict], geom: dict,
                      leg_mass_kg: float, mode: str,
                      pitch_rad: float = 0.0, roll_rad: float = 0.0):
    """Compute quasi-static joint torque [tau_D, tau_B] required to balance gravity.

    Uses exact virtual work tau_grav = (dU/dL)*dL/dq + (dU/dalpha)*dalpha/dq.
    - suspended: wheel + leg hang below fixed hip A.
    - standing: wheel H rests on flat ground; leg supports half body mass + leg mass.
    """
    length = kin['leg_length_m']
    alpha = kin['leg_angle_rad']
    c_wheel, dc_dl = leg_com_and_slope(leg_samples, length)
    wheel_mass = geom['wheel_mass_kg']

    if mode == 'suspended':
        # World z of H relative to A: z_world = L * s(alpha, pitch, roll), s = -1 at upright.
        s = (-math.sin(pitch_rad) * math.sin(alpha)
             - math.cos(roll_rad) * math.cos(pitch_rad) * math.cos(alpha))
        ds_dalpha = (-math.sin(pitch_rad) * math.cos(alpha)
                     + math.cos(roll_rad) * math.cos(pitch_rad) * math.sin(alpha))
        f_l = GRAVITY_M_S2 * (wheel_mass + leg_mass_kg * (1.0 - dc_dl)) * s
        tau_alpha = GRAVITY_M_S2 * (wheel_mass * length + leg_mass_kg * (length - c_wheel)) * ds_dalpha
        return f_l * kin['d_length_dq'] + tau_alpha * kin['d_alpha_dq']

    if mode == 'standing':
        # Flat-ground symmetric double support: hip z = +L * cos(theta), theta = alpha - pitch.
        body_mass = max(0.0, geom['robot_mass_kg'] - 2.0 * leg_mass_kg - 2.0 * wheel_mass)
        theta = alpha - pitch_rad
        cos_t = math.cos(theta) * math.cos(roll_rad)
        sin_t = math.sin(theta) * math.cos(roll_rad)
        f_l = GRAVITY_M_S2 * (0.5 * body_mass + leg_mass_kg * dc_dl) * cos_t
        tau_alpha = -GRAVITY_M_S2 * (0.5 * body_mass * length + leg_mass_kg * c_wheel) * sin_t
        return f_l * kin['d_length_dq'] + tau_alpha * kin['d_alpha_dq']

    return np.zeros(2, dtype=float)


def load_records(path: Path) -> list[dict]:
    if path.suffix.lower() == '.csv':
        records = []
        with path.open(newline='') as stream:
            for row in csv.DictReader(stream):
                def flt(name, default=math.nan):
                    raw = row.get(name, '')
                    return float(raw) if raw not in ('', None) else default

                t_s = flt('t_s', math.nan)
                mono = int(float(row['monotonic_ns'])) if row.get('monotonic_ns') else (
                    int(round(t_s * 1e9)) if math.isfinite(t_s) else len(records) * 1_000_000)
                q = [flt('left_q_b'), flt('left_q_d'), flt('right_q_b'), flt('right_q_d')]
                dq = [flt('left_dq_b', 0.0), flt('left_dq_d', 0.0),
                      flt('right_dq_b', 0.0), flt('right_dq_d', 0.0)]
                tau = [flt('left_tau_b'), flt('left_tau_d'), flt('right_tau_b'), flt('right_tau_d')]
                records.append({
                    'monotonic_ns': mono,
                    'left_leg_fresh': all(math.isfinite(x) for x in (q[0], q[1], tau[0], tau[1])),
                    'right_leg_fresh': all(math.isfinite(x) for x in (q[2], q[3], tau[2], tau[3])),
                    'motor_target_mode': [1, 1, 1, 1, 1, 1],
                    'joint_position_feedback_rad': q,
                    'joint_velocity_feedback_rad_s': dq,
                    'joint_torque_feedback_nm': tau,
                    'pitch_deg': flt('pitch_deg', 0.0),
                    'roll_deg': flt('roll_deg', 0.0),
                })
        return records

    records = []
    with path.open() as stream:
        for line in stream:
            line = line.strip()
            if line:
                records.append(json.loads(line))
    return records


def smooth_sign(velocity: float, deadband: float) -> float:
    if deadband <= 0.0:
        return 1.0 if velocity > 0.0 else (-1.0 if velocity < 0.0 else 0.0)
    if abs(velocity) >= deadband:
        return 1.0 if velocity > 0.0 else -1.0
    return velocity / deadband


def solve_ols(phi: np.ndarray, y: np.ndarray, names: list[str]):
    params, _, _, singular_values = np.linalg.lstsq(phi, y, rcond=None)
    pred = phi @ params
    residual = y - pred
    rmse_nm = float(np.sqrt(np.mean(residual ** 2)))
    ss_tot = float(np.sum((y - np.mean(y)) ** 2))
    r2 = 1.0 - float(np.sum(residual ** 2)) / ss_tot if ss_tot > 1e-12 else float('nan')
    cond = float(singular_values[0] / singular_values[-1]) if singular_values[-1] > 0 else float('inf')
    return {
        'parameters': {name: float(val) for name, val in zip(names, params)},
        'torque_rmse_nm': rmse_nm,
        'r2': r2,
        'condition_number': cond,
        'residual_nm': residual,
    }


def identify_side(records: list[dict], side: str, geom: dict, leg_samples: list[dict],
                  leg_mass_kg: float, mode: str, ref_leg_length_m: float,
                  vel_deadband_m_s: float, min_lever_arm_m_per_rad: float,
                  max_joint_speed_rad_s: float, require_torque_mode: bool,
                  ignore_imu: bool, min_spring_speed_m_s: float = 0.0,
                  min_leg_length_m: float | None = None,
                  max_leg_length_m: float | None = None):
    side_idx = 0 if side == 'left' else 1
    fresh_key = 'left_leg_fresh' if side == 'left' else 'right_leg_fresh'
    q_b_idx, q_d_idx = side_idx * 2, side_idx * 2 + 1
    mode_b_idx, mode_d_idx = 2 + side_idx * 2, 3 + side_idx * 2

    rows_g = []
    rows_y = []
    rows_ls = []
    rows_ls_dot = []
    rows_leg_l = []
    rows_tau_b_res_idx = []

    for rec in records:
        if not rec.get(fresh_key, False):
            continue
        modes = rec.get('motor_target_mode')
        if require_torque_mode and modes is not None:
            if len(modes) < 6 or modes[mode_b_idx] != 1 or modes[mode_d_idx] != 1:
                continue
        q = rec.get('joint_position_feedback_rad')
        dq = rec.get('joint_velocity_feedback_rad_s')
        tau = rec.get('joint_torque_feedback_nm')
        if not (q and dq and tau):
            continue
        vals = [q[q_b_idx], q[q_d_idx], dq[q_b_idx], dq[q_d_idx], tau[q_b_idx], tau[q_d_idx]]
        if any(v is None or not math.isfinite(float(v)) for v in vals):
            continue
        q_b, q_d, dq_b, dq_d, tau_b, tau_d = (float(v) for v in vals)
        if abs(dq_b) > max_joint_speed_rad_s or abs(dq_d) > max_joint_speed_rad_s:
            continue

        kin = leg_kinematics_and_spring(side, q_b, q_d, dq_b, dq_d, geom)
        if kin is None:
            continue
        if abs(kin['spring_velocity_m_s']) < min_spring_speed_m_s:
            continue
        if min_leg_length_m is not None and kin['leg_length_m'] < min_leg_length_m:
            continue
        if max_leg_length_m is not None and kin['leg_length_m'] > max_leg_length_m:
            continue
        g_db = kin['g_spring_db']
        if float(np.linalg.norm(g_db)) < min_lever_arm_m_per_rad:
            continue

        pitch_deg = rec.get('pitch_deg')
        roll_deg = rec.get('roll_deg')
        if ignore_imu or pitch_deg is None or roll_deg is None or not (
                math.isfinite(float(pitch_deg)) and math.isfinite(float(roll_deg))):
            pitch_rad, roll_rad = 0.0, 0.0
        else:
            pitch_rad = math.radians(float(pitch_deg))
            roll_rad = math.radians(float(roll_deg))

        tau_grav_db = gravity_torque_db(kin, leg_samples, geom, leg_mass_kg, mode, pitch_rad, roll_rad)
        # Joint equation in [D, B] order: tau_fb - tau_grav = -g_db * F_spring
        y_db = np.array([tau_d, tau_b], dtype=float) - tau_grav_db

        rows_g.append(g_db)
        rows_y.append(y_db)
        rows_ls.append(kin['spring_length_m'])
        rows_ls_dot.append(kin['spring_velocity_m_s'])
        rows_leg_l.append(kin['leg_length_m'])
        rows_tau_b_res_idx.append(len(rows_y) - 1)

    if len(rows_y) < 10:
        return {'side': side, 'valid': False, 'sample_count': len(rows_y),
                'error': 'insufficient valid samples (need >= 10)'}

    g_arr = np.asarray(rows_g, dtype=float)          # (N, 2)
    y_arr = np.asarray(rows_y, dtype=float)          # (N, 2)
    ls_arr = np.asarray(rows_ls, dtype=float)        # (N,)
    ls_dot_arr = np.asarray(rows_ls_dot, dtype=float)
    leg_l_arr = np.asarray(rows_leg_l, dtype=float)

    l_ref = spring_length_at_leg_pose(side, ref_leg_length_m, geom)
    if l_ref is None:
        l_ref = float(np.mean(ls_arr))

    # Stack both D and B joint equations into a 2N vector.
    g_flat = g_arr.reshape(-1)                       # (2N,)
    y_flat = y_arr.reshape(-1)                       # (2N,)
    d_ls = np.repeat(l_ref - ls_arr, 2)              # compression relative to L_ref
    v_rep = np.repeat(ls_dot_arr, 2)
    s_rep = np.array([smooth_sign(v, vel_deadband_m_s) for v in v_rep], dtype=float)

    phi_linear = np.column_stack([-g_flat, -g_flat * d_ls])
    phi_hyst = np.column_stack([-g_flat, -g_flat * d_ls, g_flat * s_rep])
    phi_full = np.column_stack([-g_flat, -g_flat * d_ls, g_flat * v_rep, g_flat * s_rep])

    fit_linear = solve_ols(phi_linear, y_flat, ['F_ref_n', 'k_n_per_m'])
    fit_hyst = solve_ols(phi_hyst, y_flat, ['F_ref_n', 'k_n_per_m', 'f_c_n'])
    fit_full = solve_ols(phi_full, y_flat, ['F_ref_n', 'k_n_per_m', 'c_ns_per_m', 'f_c_n'])

    # Separate D and B RMSE for the full fit.
    res_db = fit_full['residual_nm'].reshape(-1, 2)
    rmse_d = float(np.sqrt(np.mean(res_db[:, 0] ** 2)))
    rmse_b = float(np.sqrt(np.mean(res_db[:, 1] ** 2)))

    # Equivalent per-sample axial spring force estimate (least squares across [D, B]).
    g_norm_sq = np.sum(g_arr ** 2, axis=1)
    f_measured = -np.sum(g_arr * y_arr, axis=1) / g_norm_sq
    p_full = fit_full['parameters']
    f_pred = (p_full['F_ref_n'] + p_full['k_n_per_m'] * (l_ref - ls_arr)
              - p_full['c_ns_per_m'] * ls_dot_arr
              - p_full['f_c_n'] * np.array([smooth_sign(v, vel_deadband_m_s) for v in ls_dot_arr]))
    force_rmse_n = float(np.sqrt(np.mean((f_measured - f_pred) ** 2)))

    # Evaluate stiffness ratio K = F(L_min) / F(L_max) over observed and full nominal stroke.
    ls_min_obs, ls_max_obs = float(np.min(ls_arr)), float(np.max(ls_arr))
    f_obs_min = p_full['F_ref_n'] + p_full['k_n_per_m'] * (l_ref - ls_min_obs)
    f_obs_max = p_full['F_ref_n'] + p_full['k_n_per_m'] * (l_ref - ls_max_obs)
    ratio_obs = f_obs_min / f_obs_max if f_obs_max > 1.0e-6 else float('nan')

    ls_short = spring_length_at_leg_pose(side, 0.15362, geom)
    ls_long = spring_length_at_leg_pose(side, 0.31101, geom)
    full_stroke = None
    if ls_short is not None and ls_long is not None:
        ls_lo, ls_hi = min(ls_short, ls_long), max(ls_short, ls_long)
        f_lo = p_full['F_ref_n'] + p_full['k_n_per_m'] * (l_ref - ls_lo)
        f_hi = p_full['F_ref_n'] + p_full['k_n_per_m'] * (l_ref - ls_hi)
        full_stroke = {
            'spring_length_short_leg_m': ls_short,
            'spring_length_long_leg_m': ls_long,
            'force_at_short_leg_n': f_lo,
            'force_at_long_leg_n': f_hi,
            'stiffness_ratio_K': f_lo / f_hi if f_hi > 1.0e-6 else float('nan'),
        }

    # Check velocity/sign collinearity to warn if constant-speed sweep was used.
    moving = np.abs(ls_dot_arr) >= vel_deadband_m_s
    warnings = []
    if float(np.ptp(ls_arr)) < 0.01:
        warnings.append('Observed spring stroke < 10 mm; stiffness k may be poorly excited.')
    if int(np.sum(moving)) < 10:
        warnings.append('Few moving samples above velocity deadband; damping c and friction f_c are unreliable.')
    else:
        speed_cv = float(np.std(np.abs(ls_dot_arr[moving])) / max(np.mean(np.abs(ls_dot_arr[moving])), 1e-9))
        if speed_cv < 0.2:
            warnings.append(
                'Spring speed magnitude has low spread (constant-speed sweep); c and f_c may trade off. '
                'Use hysteresis_fit for static stiffness or add a faster sweep to separate c from f_c.')
    if p_full['k_n_per_m'] < 0.0:
        warnings.append('Estimated stiffness k is negative; check gravity subtraction, mode, or motor sign.')

    # Recommend the hysteresis-separated static (F_ref, k) from the better-conditioned model.
    use_hyst = fit_full['condition_number'] > 1e4 or any('trade off' in w for w in warnings)
    recommended = fit_hyst['parameters'] if use_hyst else fit_full['parameters']

    return {
        'side': side,
        'valid': True,
        'sample_count': len(rows_y),
        'mode': mode,
        'reference_leg_length_m': ref_leg_length_m,
        'spring_reference_length_m': l_ref,
        'observed_leg_length_m': [float(np.min(leg_l_arr)), float(np.max(leg_l_arr))],
        'observed_spring_length_m': [ls_min_obs, ls_max_obs],
        'observed_spring_velocity_m_s': [float(np.min(ls_dot_arr)), float(np.max(ls_dot_arr))],
        'observed_stroke_force_n': {'at_min_length': f_obs_min, 'at_max_length': f_obs_max},
        'observed_stiffness_ratio_K': ratio_obs,
        'full_stroke_projection': full_stroke,
        'fits': {
            'linear_only': {k: v for k, v in fit_linear.items() if k != 'residual_nm'},
            'hysteresis': {k: v for k, v in fit_hyst.items() if k != 'residual_nm'},
            'full': {k: v for k, v in fit_full.items() if k != 'residual_nm'},
        },
        'full_fit_joint_rmse_nm': {'joint_d': rmse_d, 'joint_b': rmse_b},
        'full_fit_axial_force_rmse_n': force_rmse_n,
        'recommended_feedforward': {
            'spring_force_n': round(max(0.0, recommended['F_ref_n']), 3),
            'spring_stiffness_n_per_m': round(max(0.0, recommended['k_n_per_m']), 2),
            'spring_reference_length_m': round(l_ref, 6),
        },
        'warnings': warnings,
    }


def format_yaml_snippet(results: dict) -> str:
    lines = ['gas_spring:']
    for side in ('left', 'right'):
        res = results.get(side)
        if res and res.get('valid'):
            rec = res['recommended_feedforward']
            lines.append(f"  {side}_spring_force_n: {rec['spring_force_n']}")
            lines.append(f"  {side}_spring_stiffness_n_per_m: {rec['spring_stiffness_n_per_m']}")
            lines.append(f"  {side}_spring_reference_length_m: {rec['spring_reference_length_m']}")
    return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path, help='Input JSONL (ChassisTelemetry) or CSV log file')
    parser.add_argument('--config', type=Path, default=ROOT / 'config/chassis_params.yaml')
    parser.add_argument('--leg-csv', type=Path, default=ROOT / 'tools/data/leg_mass_properties0820.csv')
    parser.add_argument('--mode', choices=('suspended', 'standing', 'none'), default='suspended',
                        help='Gravity subtraction model (default: suspended)')
    parser.add_argument('--leg-mass-kg', type=float, default=dynamics.RobotParameters().leg_mass_each_kg)
    parser.add_argument('--ref-leg-length-m', type=float, default=0.22,
                        help='Nominal standing leg length used to define L_ref (default: 0.22 m)')
    parser.add_argument('--vel-deadband', type=float, default=0.002,
                        help='Spring velocity deadband (m/s) for Coulomb sign transition')
    parser.add_argument('--min-spring-speed', type=float, default=0.005,
                        help='Minimum |dL_s/dt| (m/s) to exclude static stiction pauses (default: 0.005)')
    parser.add_argument('--min-leg-length', type=float, default=None,
                        help='Optional lower leg length bound (m) to exclude lower stop')
    parser.add_argument('--max-leg-length', type=float, default=None,
                        help='Optional upper leg length bound (m) to exclude upper stop')
    parser.add_argument('--min-lever-arm', type=float, default=1.0e-3,
                        help='Minimum ||dL_s/dq|| (m/rad) to include a sample')
    parser.add_argument('--max-joint-speed', type=float, default=6.0,
                        help='Reject samples with |dq| above this limit (rad/s) to stay quasi-static')
    parser.add_argument('--allow-any-mode', action='store_true',
                        help='Do not require motor_target_mode == kTorque (1)')
    parser.add_argument('--ignore-imu', action='store_true',
                        help='Assume pitch=0, roll=0 instead of using IMU angles for leg gravity')
    parser.add_argument('--output-json', type=Path, help='Optional path to save full JSON report')
    args = parser.parse_args()

    geom = load_chassis_geometry(args.config)
    leg_samples = dynamics.read_leg_samples(args.leg_csv)
    records = load_records(args.input)
    results = {}
    for side in ('left', 'right'):
        results[side] = identify_side(
            records=records,
            side=side,
            geom=geom,
            leg_samples=leg_samples,
            leg_mass_kg=args.leg_mass_kg,
            mode=args.mode,
            ref_leg_length_m=args.ref_leg_length_m,
            vel_deadband_m_s=args.vel_deadband,
            min_lever_arm_m_per_rad=args.min_lever_arm,
            max_joint_speed_rad_s=args.max_joint_speed,
            require_torque_mode=not args.allow_any_mode,
            ignore_imu=args.ignore_imu,
            min_spring_speed_m_s=args.min_spring_speed,
            min_leg_length_m=args.min_leg_length,
            max_leg_length_m=args.max_leg_length,
        )

    for side in ('left', 'right'):
        res = results[side]
        print(f'=== {side.upper()} GAS SPRING ({args.mode}) ===')
        if not res['valid']:
            print(f"  INVALID: {res['error']} (samples={res['sample_count']})")
            continue
        full = res['fits']['full']['parameters']
        hyst = res['fits']['hysteresis']['parameters']
        print(f"  samples: {res['sample_count']}")
        print(f"  leg length observed:    {res['observed_leg_length_m'][0]:.4f} .. {res['observed_leg_length_m'][1]:.4f} m")
        print(f"  spring length observed: {res['observed_spring_length_m'][0]:.5f} .. {res['observed_spring_length_m'][1]:.5f} m "
              f"(L_ref={res['spring_reference_length_m']:.5f} m @ L_leg={res['reference_leg_length_m']:.2f} m)")
        print(f"  full fit:       F_ref={full['F_ref_n']:.2f} N, k={full['k_n_per_m']:.1f} N/m, "
              f"c={full['c_ns_per_m']:.1f} N*s/m, f_c={full['f_c_n']:.2f} N")
        print(f"  hysteresis fit: F_ref={hyst['F_ref_n']:.2f} N, k={hyst['k_n_per_m']:.1f} N/m, "
              f"f_c={hyst['f_c_n']:.2f} N")
        print(f"  fit quality:    torque RMSE={res['fits']['full']['torque_rmse_nm']:.3f} Nm "
              f"(B={res['full_fit_joint_rmse_nm']['joint_b']:.3f}, D={res['full_fit_joint_rmse_nm']['joint_d']:.3f}), "
              f"axial RMSE={res['full_fit_axial_force_rmse_n']:.2f} N, R2={res['fits']['full']['r2']:.5f}")
        print(f"  observed stroke force:  {res['observed_stroke_force_n']['at_max_length']:.1f} N (long) -> "
              f"{res['observed_stroke_force_n']['at_min_length']:.1f} N (short), K={res['observed_stiffness_ratio_K']:.3f}")
        if res['full_stroke_projection']:
            fs = res['full_stroke_projection']
            print(f"  full stroke (0.31->0.15 m): {fs['force_at_long_leg_n']:.1f} N -> "
                  f"{fs['force_at_short_leg_n']:.1f} N, K={fs['stiffness_ratio_K']:.3f}")
        for warning in res['warnings']:
            print(f'  WARNING: {warning}')

    print('\n--- Suggested config/chassis_params.yaml snippet ---')
    print(format_yaml_snippet(results))

    if args.output_json:
        args.output_json.parent.mkdir(parents=True, exist_ok=True)
        args.output_json.write_text(json.dumps(results, indent=2) + '\n')


if __name__ == '__main__':
    main()
