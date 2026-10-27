#!/usr/bin/env python3
"""Metrics of pack SPEC Section 9 for a reference CSV (REF_COLUMNS) or any table with the same column names.

    python3 scripts/ref_metrics.py file.csv[.gz] [...]

Over t > 10 s: max|e_x|, max|e_z|, max|e_gamma| (gamma - gamma_d); cruise RMS e_z over [26, 39] s; parameter error
|pi_hat - pi| / |pi| at the end (pi = plant lift (0.25, 4.8)) and the first time it falls below 5 %; max|e_theta|
(theta - theta_d) in the forward (t1..t2 = 5..25 s, counted from 10 s) and back (t3..t4 = 40..80 s) transitions.
"""
import sys

import numpy as np

PI_TRUE = np.array([0.25, 4.8])


def load(path):
    import pandas as pd
    return pd.read_csv(path)


def metrics(d):
    t = d['t'].to_numpy()
    w = t > 10.0
    ex, ez = d['x'] - d['x_d'], d['z'] - d['z_d']
    eg = np.rad2deg(d['gamma'] - d['gamma_d'])
    et = np.rad2deg(d['theta'] - d['theta_d'])
    cr = (t >= 26.0) & (t <= 39.0)
    pe = np.hypot(d['CL0_hat'] - PI_TRUE[0], d['CLa_hat'] - PI_TRUE[1]) / np.linalg.norm(PI_TRUE)
    below = np.where(pe.to_numpy() < 0.05)[0]
    fwd, back = w & (t <= 25.0), (t >= 40.0) & (t <= 80.0)
    return dict(ex=np.abs(ex[w]).max(), ez=np.abs(ez[w]).max(), ez_rms_cruise_mm=1e3 * np.sqrt(np.mean(ez[cr] ** 2)),
                param_err=pe.iloc[-1], t5=t[below[0]] if len(below) else np.nan, eg_deg=np.abs(eg[w]).max(),
                et_fwd_deg=np.abs(et[fwd]).max(), et_back_deg=np.abs(et[back]).max(),
                T_max=d['T'].max(), T_cruise=d['T'][cr].mean(), theta_d_cruise_deg=np.rad2deg(d['theta_d'][cr].mean()),
                lam_fwd=d['lambda_min'][(t > 25) & (t < 40)].mean(), lam_end=d['lambda_min'].iloc[-1])


HEAD = ('max|e_x| [m]', 'max|e_z| [m]', 'RMS e_z cruise [mm]', 'param. err.', 't to 5 % [s]', 'max|e_gamma| [deg]',
        'max|e_theta| fwd/back [deg]', 'T max [N]', 'lambda_min fwd/end')


def row(name, m):
    return (f"| {name} | {m['ex']:.3f} | {m['ez']:.3f} | {m['ez_rms_cruise_mm']:.1f} | {m['param_err']:.3f} | "
            f"{m['t5']:.1f} | {m['eg_deg']:.2f} | {m['et_fwd_deg']:.2f} / {m['et_back_deg']:.2f} | {m['T_max']:.1f} | "
            f"{m['lam_fwd']:.4f} / {m['lam_end']:.2f} |")


if __name__ == '__main__':
    print('| run | ' + ' | '.join(HEAD) + ' |')
    print('|' + '---|' * (len(HEAD) + 1))
    for p in sys.argv[1:]:
        print(row(p.split('/')[-1], metrics(load(p))))
