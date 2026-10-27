#!/usr/bin/env python3
"""Checks of a tiltrotor_ctrl flight from its ULog (SPEC 3.4, verification 5.5, Q4, Q9, delays of the output path).

    python3 scripts/module_check.py logs/<run>.ulg [--json results/module/<run>.json]

1. Rates of the module, its outputs and the joint states.
2. Verification 5.5 (hover, state HOVER): thrust of the module, of actuator_motors (10 v N per rotor), of the ESC
   outputs (k_T w^2) and of the gz rotor speeds, against m g.
3. Delays: IMU sample -> actuator_motors / actuator_servos (module), actuator_* -> actuator_outputs (output
   driver), plus the identified gz pipeline (motors 2 ms, servos 1 ms) = total from the IMU sample to the actuator.
4. Measurements: lag of the EKF2 position (against ground truth) and acceleration (against the raw accelerometer
   rotated to NED), lag of vehicle_angular_velocity (against the raw gyro).
5. Hover quality: altitude and x errors, roll and heading, and the sliding variables and inputs (chattering).
"""
import json
import sys

import numpy as np
from pyulog import ULog

M, G, KT = 2.0, 9.80665, 1e-5


def load(path):
    u = ULog(path)
    d = {}
    for x in u.data_list:
        d[x.name if x.multi_id == 0 else f'{x.name}_{x.multi_id}'] = x.data
    return u, d


def rate(t):
    return 1.0 / np.median(np.diff(t * 1e-6)) if len(t) > 2 else float('nan')


def lag(t_ref, x_ref, t_sig, x_sig, t0, t1, max_lag=0.1, step=2.5e-4):
    """Delay of x_sig with respect to x_ref (seconds, > 0: x_sig later) by least squares over a lag grid."""
    tt = np.arange(t0, t1, 1e-3)
    r = np.interp(tt, t_ref, x_ref)
    best = None
    for L in np.arange(-0.02, max_lag, step):
        s = np.interp(tt + L, t_sig, x_sig)
        e = np.mean((s - r) ** 2)
        if best is None or e < best[0]:
            best = (e, L)
    return best[1], np.sqrt(best[0])


def quat_to_R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def match_delay(t_in, v_in, t_out, v_out, tol):
    """For each input sample, time until an output sample with the same value appears (first one at or after)."""
    j, out = 0, []
    for k in range(0, len(t_in), 5):
        while j < len(t_out) and t_out[j] < t_in[k]:
            j += 1
        for i in range(j, min(j + 20, len(t_out))):
            if abs(v_out[i] - v_in[k]) <= tol:
                out.append(t_out[i] - t_in[k])
                break
    return np.array(out) * 1e-6


def main(path, out_json=''):
    u, d = load(path)
    r = {}
    dbg = d['trc_debug']
    st = dbg['state']
    ts = dbg['timestamp_sample'] * 1e-6
    eng = st > 0
    # ---- 1. rates
    r['rates_Hz'] = {k: round(rate(d[k]['timestamp'][(d[k]['timestamp'] * 1e-6 > ts[eng][0]) &
                                                    (d[k]['timestamp'] * 1e-6 < ts[eng][-1])]), 1)
                     for k in ['trc_debug', 'actuator_motors', 'actuator_servos', 'actuator_outputs',
                               'actuator_outputs_1', 'tiltrotor_joints', 'vehicle_angular_velocity',
                               'vehicle_attitude', 'vehicle_local_position'] if k in d}
    # ---- 2. verification 5.5 in hover (last 10 s of the HOVER state)
    hv = np.where(st == 2)[0]
    t_h1 = ts[hv[-1]]
    t_h0 = max(ts[hv[0]] + 5.0, t_h1 - 10.0)
    sel = lambda t: (t >= t_h0) & (t <= t_h1)
    am = d['actuator_motors']
    tam = am['timestamp'] * 1e-6
    v = np.array([am[f'control[{i}]'][sel(tam)] for i in range(4)])
    esc = [d[k] for k in ('actuator_outputs', 'actuator_outputs_1') if k in d]
    esc_i = [a for a in esc if np.all(a['output[0]'][:50] == 0.0) or np.median(a['output[0]']) > 300]
    # ESC instance: rotor speed commands in rad/s (0..1000); servo instance: 0..1000 around 500 at rest
    ao_esc = min(esc, key=lambda a: abs(np.median(a['output[4]']) - 0.0) + abs(np.median(a['output[0]']) - 700))
    tao = ao_esc['timestamp'] * 1e-6
    w_out = np.array([ao_esc[f'output[{i}]'][sel(tao)] for i in range(4)])
    js = d['tiltrotor_joints']
    tj = js['timestamp'] * 1e-6
    w_gz = np.abs(np.array([js[f'rotor_speed[{i}]'][sel(tj)] for i in range(4)]))
    r['verification_5_5'] = dict(
        window_s=[round(t_h0, 2), round(t_h1, 2)], m_g_N=M * G,
        T_module_N=float(np.mean(dbg['thrust'][sel(ts)])),
        T_actuator_motors_N=float(np.sum(10.0 * v.mean(axis=1))),
        T_esc_kTw2_N=float(np.sum(KT * np.mean(w_out ** 2, axis=1))),
        T_gz_rotor_speed_N=float(np.sum(KT * np.mean(w_gz ** 2, axis=1))),
        esc_w_over_1000sqrt_v=float(np.mean(w_out.mean(axis=1) / (1000 * np.sqrt(v.mean(axis=1))))),
        z_err_mean_m=float(np.mean((dbg['z'] - dbg['z_d'])[sel(ts)])),
        cl_hat=[float(dbg['cl0_hat'][hv[-1]]), float(dbg['cla_hat'][hv[-1]])])
    # ---- 3. delays of the output path
    dm = (am['timestamp'] - am['timestamp_sample']) * 1e-6
    asv = d['actuator_servos']
    ds = (asv['timestamp'] - asv['timestamp_sample']) * 1e-6
    ao_sv = [a for a in esc if a is not ao_esc][0]
    m_esc = match_delay(am['timestamp'], 1000 * np.sqrt(np.clip(am['control[0]'], 0, 1)), ao_esc['timestamp'],
                        ao_esc['output[0]'], 0.5)
    sv_half = 0.5 * float(u.initial_parameters.get('SIM_GZ_SV_MAX4', 1000))
    m_sv = match_delay(asv['timestamp'], sv_half * (asv['control[3]'] + 1), ao_sv['timestamp'], ao_sv['output[3]'], 0.5)
    r['delays_ms'] = dict(
        imu_sample_to_actuator_motors=[float(1e3 * np.median(dm)), float(1e3 * np.percentile(dm, 99))],
        imu_sample_to_actuator_servos=[float(1e3 * np.median(ds)), float(1e3 * np.percentile(ds, 99))],
        actuator_motors_to_outputs=[float(1e3 * np.median(m_esc)), float(1e3 * np.percentile(m_esc, 99)),
                                    int(len(m_esc))],
        actuator_servos_to_outputs=[float(1e3 * np.median(m_sv)), float(1e3 * np.percentile(m_sv, 99)), int(len(m_sv))],
        gz_pipeline_identified=dict(motors=2.0, servos=1.0))
    r['delays_ms']['total_motor'] = (r['delays_ms']['imu_sample_to_actuator_motors'][0] +
                                     r['delays_ms']['actuator_motors_to_outputs'][0] + 2.0)
    r['delays_ms']['total_servo'] = (r['delays_ms']['imu_sample_to_actuator_servos'][0] +
                                     r['delays_ms']['actuator_servos_to_outputs'][0] + 1.0)
    # ---- 4. measurement lags
    t0, t1 = ts[eng][0] + 1.0, ts[eng][-1] - 1.0
    lp = d['vehicle_local_position']
    tl = lp['timestamp_sample'] * 1e-6
    gt = d['vehicle_local_position_groundtruth']
    tg = gt['timestamp_sample'] * 1e-6
    Lz, ez = lag(tg, gt['z'], tl, lp['z'], t0, t1)
    Lvz, evz = lag(tg, gt['vz'], tl, lp['vz'], t0, t1)
    sc = d['sensor_combined']
    tsc = sc['timestamp'] * 1e-6
    att = d['vehicle_attitude']
    ta = att['timestamp_sample'] * 1e-6
    qs = np.array([np.interp(tsc, ta, att[f'q[{i}]']) for i in range(4)]).T
    f_b = np.array([sc[f'accelerometer_m_s2[{i}]'] for i in range(3)]).T
    a_ned = np.array([quat_to_R(q) @ f for q, f in zip(qs, f_b)]) + np.array([0, 0, G])
    Lax, eax = lag(tsc, a_ned[:, 0], tl, lp['ax'], t0, t1)
    Laz, eaz = lag(tsc, a_ned[:, 2], tl, lp['az'], t0, t1)
    av = d['vehicle_angular_velocity']
    tav = av['timestamp_sample'] * 1e-6
    Lq, eq = lag(tsc, sc['gyro_rad[1]'], tav, av['xyz[1]'], t0, t1, max_lag=0.05)
    Lp, ep = lag(tsc, sc['gyro_rad[0]'], tav, av['xyz[0]'], t0, t1, max_lag=0.05)
    extra = {}
    if 'vehicle_visual_odometry' in d:   # mocap-like source (airframe 4071): EKF2 position against the vision pose
        vo = d['vehicle_visual_odometry']
        tvo = vo['timestamp_sample'] * 1e-6
        Lx, ex_ = lag(tvo, vo['position[0]'], tl, lp['x'], t0, t1)
        Lzv, ezv = lag(tvo, vo['position[2]'], tl, lp['z'], t0, t1)
        extra = dict(ekf_x_vs_vision=[1e3 * Lx, ex_], ekf_z_vs_vision=[1e3 * Lzv, ezv],
                     vision_rate_Hz=round(rate(vo['timestamp']), 1),
                     ekf_minus_vision_rms_m=[float(np.sqrt(np.mean((np.interp(tvo, tl, lp[c]) - vo[f'position[{i}]'])
                                                                    [(tvo > t0) & (tvo < t1)] ** 2)))
                                             for i, c in enumerate(('x', 'y', 'z'))])
    r['measurement_lags_ms'] = dict(**extra,
        ekf_z_vs_groundtruth=[1e3 * Lz, ez], ekf_vz_vs_groundtruth=[1e3 * Lvz, evz],
        ekf_ax_vs_raw_accel=[1e3 * Lax, eax], ekf_az_vs_raw_accel=[1e3 * Laz, eaz],
        angular_velocity_q_vs_raw_gyro=[1e3 * Lq, eq], angular_velocity_p_vs_raw_gyro=[1e3 * Lp, ep],
        note='[lag ms (timestamp_sample based), rms residual]; ground truth at 50 Hz')
    # ---- 5. hover quality and chattering
    hq = sel(ts)
    flips = lambda s: float(np.mean(np.abs(np.diff(np.sign(s))) > 0) * 1e3)
    r['hover'] = dict(
        z_err_rms_m=float(np.sqrt(np.mean((dbg['z'] - dbg['z_d'])[hq] ** 2))),
        x_err_max_m=float(np.max(np.abs((dbg['x'] - dbg['x_d'])[hq]))),
        roll_max_deg=float(np.rad2deg(np.max(np.abs(dbg['phi'][hq])))),
        heading_err_max_deg=float(np.rad2deg(np.max(np.abs(dbg['psi_err'][hq])))),
        theta_err_max_deg=float(np.rad2deg(np.max(np.abs((dbg['theta'] - dbg['theta_d'])[hq])))),
        gamma_err_max_deg=float(np.rad2deg(np.max(np.abs((dbg['gamma'] - dbg['gamma_d'])[hq])))),
        sigma_th_std=float(np.std(dbg['sigma_th'][hq])), sigma_th_sign_flips_per_s=flips(dbg['sigma_th'][hq]),
        sigma_ga_std=float(np.std(dbg['sigma_ga'][hq])), sigma_ga_sign_flips_per_s=flips(dbg['sigma_ga'][hq]),
        tau_std_Nm=float(np.std(dbg['tau'][hq])), T_std_N=float(np.std(dbg['thrust'][hq])),
        u_gamma_std=float(np.std(dbg['u_gamma'][hq])), delta_std_deg=float(np.rad2deg(np.std(dbg['delta'][hq]))))
    print(json.dumps(r, indent=1))
    if out_json:
        import os
        os.makedirs(os.path.dirname(out_json), exist_ok=True)
        with open(out_json, 'w') as f:
            json.dump(r, f, indent=1)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[sys.argv.index('--json') + 1] if '--json' in sys.argv else '')
