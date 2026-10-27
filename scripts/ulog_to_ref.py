#!/usr/bin/env python3
"""Profile segment of a tiltrotor_ctrl ULog as a table with the REF_COLUMNS names of the pack reference (paper
frame, t from the profile start), so that scripts/ref_metrics.py and the figures treat SITL and reference alike.

    python3 scripts/ulog_to_ref.py logs/<run>.ulg [out.csv]      (default: results/sitl/<run>.csv)

The state columns come from trc_debug (what the law used: EKF2, position extrapolated); the ground-truth columns
(x_gt, z_gt from vehicle_local_position_groundtruth, 50 Hz, in the paper frame of the engagement) are added.
"""
import os
import sys

import numpy as np
import pandas as pd
from pyulog import ULog

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MAP = dict(x='x', vx='vx', z='z', vz='vz', theta='theta', q='q', gamma='gamma', gamma_dot='gamma_dot', x_d='x_d',
           vx_d='vx_d', ax_d='ax_d', z_d='z_d', theta_ref='theta_ref', u_x='u_x', u_z='u_z', xi1='xi[0]', xi2='xi[1]',
           xi3='xi[2]', xi4='xi[3]', theta_d='theta_d', theta_d_dot='theta_d_dot', hprime='hprime', T='thrust',
           tau='tau', Ma_nom='ma_nom', sigma_th='sigma_th', I_th='i_th', gamma_d='gamma_d', gamma_d_dot='gamma_d_dot',
           gamma_d_ddot='gamma_d_ddot', sigma_ga='sigma_ga', I_ga='i_ga', u_gamma='u_gamma', CL0_hat='cl0_hat',
           CLa_hat='cla_hat', dCL0_hat='dcl0_hat', dCLa_hat='dcla_hat', lambda_min='lambda_min', zeta_x='zeta[0]',
           zeta_z='zeta[1]', ax_meas='ax_meas', az_meas='az_meas', gamma_cmd='gamma_cmd', T_f_applied='t_front',
           T_r_applied='t_rear', delta_applied='delta')


def convert(path):
    u = ULog(path)
    d = {x.name: x.data for x in u.data_list if x.multi_id == 0}
    t = d['trc_debug']
    k = t['state'] == 3
    out = pd.DataFrame({c: t[f][k] for c, f in MAP.items()})
    out.insert(0, 't', t['t'][k].astype(float))
    ts = t['timestamp_sample'][k] * 1e-6
    out['ts'] = ts
    out['mem_size'] = t['mem_size'][k]
    for c in ('phi', 'psi_err', 'y', 'rotor_thrust[0]', 'rotor_thrust[1]', 'rotor_thrust[2]', 'rotor_thrust[3]',
              'thrust_hat', 'qbar', 'pos_age', 'wind_hat'):
        out[c.replace('[', '').replace(']', '')] = t[c][k]
    # wind estimate of the law (TRC_WIND_EST, TRC_WIND_VMIN), for sim_host/replay_ulog
    out['wind_est'] = param(u, 'TRC_WIND_EST', 1)
    out['wind_vmin'] = param(u, 'TRC_WIND_VMIN', 2.0)
    # ground truth in the paper frame (origin and heading of the engagement, from the first engaged sample)
    gt = d['vehicle_local_position_groundtruth']
    lp = d['vehicle_local_position']
    e0 = np.where(t['state'] > 0)[0][0]
    t0 = t['timestamp_sample'][e0] * 1e-6
    tl = lp['timestamp_sample'] * 1e-6
    n0, e0_, d0 = (np.interp(t0, tl, lp[c]) for c in ('x', 'y', 'z'))
    att = d['vehicle_attitude']
    ta = att['timestamp_sample'] * 1e-6
    q = [np.interp(t0, ta, att[f'q[{i}]']) for i in range(4)]
    psi0 = np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
    tg = gt['timestamp_sample'] * 1e-6
    # EKF and ground truth share the local frame origin in SITL (checked against the engagement point)
    pn, pe = np.interp(ts, tg, gt['x']), np.interp(ts, tg, gt['y'])
    if param(u, 'TRC_PATH', 0) == 1:
        # circle path (TRC_PATH 1, as the module): arc length from the engagement point and radial deviation
        R, sgn = param(u, 'TRC_CIRC_R', 100.27), (-1.0 if param(u, 'TRC_CIRC_DIR', 1) < 0 else 1.0)
        cn, ce = pn - (n0 + sgn * R * np.sin(psi0)), pe - (e0_ - sgn * R * np.cos(psi0))
        rho = np.hypot(cn, ce)
        psi_path = psi0 + np.unwrap(np.arctan2(-sgn * cn / rho, sgn * ce / rho) - psi0)
        out['x_gt'] = sgn * R * (psi0 - psi_path)
        out['y_gt'] = sgn * (rho - R)
    else:
        dn, de = pn - n0, pe - e0_
        out['x_gt'] = np.cos(psi0) * dn + np.sin(psi0) * de
        out['y_gt'] = -np.sin(psi0) * dn + np.cos(psi0) * de
    out['z_gt'] = -(np.interp(ts, tg, gt['z']) - d0)
    return out


def param(u, name, default):
    """Last value of a parameter in the ULog (initial value, then the changes during the flight)."""
    v = u.initial_parameters.get(name, default)
    for _, n, val in u.changed_parameters:
        if n == name:
            v = val
    return v


if __name__ == '__main__':
    src = sys.argv[1]
    dst = sys.argv[2] if len(sys.argv) > 2 else os.path.join(ROOT, 'results', 'sitl',
                                                              os.path.basename(src).replace('.ulg', '.csv'))
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    df = convert(src)
    df.to_csv(dst, index=False)
    print(f'{dst}: {len(df)} rows, t {df.t.iloc[0]:.3f}..{df.t.iloc[-1]:.3f} s')
