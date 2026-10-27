#!/usr/bin/env python3
"""Check of the S2 disturbance chain from a SITL run (scripts/ulog_to_ref.py table + the trc_wrench topic): the
prediction error of the lift measurement, zeta - Y(v, theta) pi_hat, contains Delta_x, Delta_z (pack Section 7) when the
estimate has converged; its regression on the requested Delta gives the realized fraction (1 = force applied in full,
right sign and frame). The requested Delta and the paper time come from trc_wrench.

    python3 scripts/s2_check.py <run>
"""
import os
import sys

import numpy as np
import pandas as pd
from pyulog import ULog

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
m, rho, S, g = 2.0, 1.225, 0.30, 9.81
i_w = (2 * m * g / (rho * 14.0 ** 2 * S) - 0.20) / 4.0


def main(run):
    s = pd.read_csv(os.path.join(ROOT, 'results', 'sitl', f'{run}.csv'))
    u = ULog(os.path.join(ROOT, 'logs', f'{run}.ulg'))
    w = [x.data for x in u.data_list if x.name == 'trc_wrench'][0]
    act = w['delta[0]'] != 0
    tw = w['t'][act]
    D = np.array([np.interp(s.t, tw, w[f'delta[{i}]'][act]) for i in range(2)])
    a = 1.0 / m
    vt = np.arctan2(s.vz, s.vx)
    qb = 0.5 * rho * (s.vx ** 2 + s.vz ** 2)
    al = s.theta + i_w - vt
    c = a * qb * S
    L = c * (s.CL0_hat + s.CLa_hat * al)
    ep = np.array([s.zeta_x - (-np.sin(vt) * L), s.zeta_z - np.cos(vt) * L])
    sel = (s.t > 10) & (s.t < 90)
    for i, lab in enumerate(('Delta_x', 'Delta_z')):
        k, b = np.polyfit(D[i][sel], ep[i][sel], 1)
        r = np.corrcoef(D[i][sel], ep[i][sel])[0, 1]
        print(f'{lab}: prediction error = {k:.3f} * requested + {b:+.3f} (r = {r:.3f}); requested range '
              f'{D[i][sel].min():+.3f}..{D[i][sel].max():+.3f} m/s^2')
    print(f'trc_wrench active from t = {tw.min():.2f} to {tw.max():.2f} s, {act.sum()} messages')


if __name__ == '__main__':
    main(sys.argv[1])
