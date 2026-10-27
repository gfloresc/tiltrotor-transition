#!/usr/bin/env python3
"""Summary of the S1 (or S2) runs: SPEC 9 metrics per run (what the law used and ground truth), their mean, the
reference row, and the evolution of the lift estimates.

    python3 scripts/s1_summary.py --target reference_measured_nominal --runs S1_mocap_2 S1_mocap_3 ... \
        [--extra S1_gps_1] --out results/sitl/S1_summary.md [--fig results/sitl/S1_cl_hat.pdf]

Runs come from results/sitl/<run>.csv (scripts/ulog_to_ref.py); the target from sim_host/out/<target>.csv.
"""
import argparse
import os
import sys

import numpy as np
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ref_metrics as R  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
KEYS = ['ex', 'ez', 'ez_rms_cruise_mm', 'param_err', 't5', 'eg_deg', 'et_fwd_deg', 'et_back_deg', 'T_max', 'lam_fwd',
        'lam_end']


def load_run(name):
    s = pd.read_csv(os.path.join(ROOT, 'results', 'sitl', f'{name}.csv'))
    s = s[s.t <= 90.0].reset_index(drop=True)
    g = s.copy()
    g['x'], g['z'] = g.x_gt, g.z_gt
    return s, g


def mean_row(ms):
    return {k: float(np.nanmean([m[k] for m in ms])) for k in KEYS}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--target', default='reference_measured_nominal')
    ap.add_argument('--runs', nargs='+', required=True)
    ap.add_argument('--extra', nargs='*', default=[])
    ap.add_argument('--out', required=True)
    ap.add_argument('--fig', default='')
    a = ap.parse_args()
    ref = pd.read_csv(os.path.join(ROOT, 'sim_host', 'out', f'{a.target}.csv'))
    lines = ['| run | ' + ' | '.join(R.HEAD) + ' |', '|' + '---|' * (len(R.HEAD) + 1)]
    ms_e, ms_g = [], []
    for n in a.runs:
        s, g = load_run(n)
        me, mg = R.metrics(s), R.metrics(g)
        ms_e.append(me)
        ms_g.append(mg)
        lines += [R.row(f'{n} (EKF2)', me), R.row(f'{n} (ground truth)', mg)]
    lines += [R.row(f'**mean of {len(a.runs)} (EKF2)**', mean_row(ms_e)),
              R.row(f'**mean of {len(a.runs)} (ground truth)**', mean_row(ms_g)),
              R.row(f'**target: {a.target}**', R.metrics(ref))]
    for n in a.extra:
        s, g = load_run(n)
        lines += [R.row(f'{n} (EKF2, extra)', R.metrics(s)), R.row(f'{n} (ground truth, extra)', R.metrics(g))]
    txt = '\n'.join(lines) + '\n'
    with open(a.out, 'w') as f:
        f.write(txt)
    print(txt)
    if a.fig:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        plt.rcParams.update({'font.family': 'serif', 'font.serif': ['cmr10'], 'mathtext.fontset': 'cm',
                             'axes.formatter.use_mathtext': True, 'pdf.fonttype': 42, 'font.size': 9,
                             'axes.unicode_minus': False})
        fig, ax = plt.subplots(2, 1, figsize=(6.5, 3.6), sharex=True)
        for k, (col, lab, true) in enumerate((('CL0_hat', r'$\hat C_{L0}$', 0.25), ('CLa_hat', r'$\hat C_{L\alpha}$', 4.8))):
            for t0, t1 in ((5, 25), (40, 80)):
                ax[k].axvspan(t0, t1, color='0.92', lw=0)
            ax[k].plot(ref.t, ref[col], '-.', color='#1f4e9c', lw=1.0, label='reference')
            for i, n in enumerate(a.runs):
                s, _ = load_run(n)
                ax[k].plot(s.t, s[col], ':', color='k', lw=1.2, label='SITL mocap' if i == 0 else None)
            for n in a.extra:
                s, _ = load_run(n)
                ax[k].plot(s.t, s[col], '--', color='#2a7f62', lw=1.0, label='SITL GPS')
            ax[k].axhline(true, color='0.45', lw=0.8, label='plant')
            ax[k].set_ylabel(lab)
            ax[k].tick_params(direction='in', top=True, right=True)
            ax[k].text(0.01, 0.85, f'({chr(97 + k)})', transform=ax[k].transAxes)
        ax[0].legend(fontsize=7, ncol=4, frameon=True, fancybox=False, edgecolor='k', loc='lower right')
        ax[1].set_xlabel('t [s]')
        ax[1].set_xlim(0, 90)
        fig.tight_layout(pad=0.3)
        fig.savefig(a.fig)
        print('figure:', a.fig)


if __name__ == '__main__':
    main()
