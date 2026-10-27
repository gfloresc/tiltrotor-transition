#!/usr/bin/env python3
"""Summary of a campaign (scripts/campaign.sh): SPEC 9 metrics against the ground truth, mean and standard deviation
over the runs of every scenario and path, plus the largest lateral (line) or radial (circle) deviation.

    python3 scripts/campaign_summary.py F1 [--runs 1 2 3 4 5] [--out results/sitl/F1_summary.md]

Runs come from results/sitl/<tag>_<scenario>[_circ]_<k>.csv (scripts/ulog_to_ref.py).
"""
import argparse
import os
import sys

import numpy as np
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ref_metrics as R  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCEN = (('s1', 'S1 nominal (mocap)'), ('s2', 'S2 disturbances (mocap)'), ('s3_head', 'S3 head wind (mocap)'),
        ('s3_tail', 'S3 tail wind (mocap)'), ('gps', 'S1 nominal (GPS)'))
COLS = (('ex', 'max\\|e_x\\| [m]', 3), ('ez', 'max\\|e_z\\| [m]', 3), ('ez_rms_cruise_mm', 'RMS e_z cruise [mm]', 1),
        ('param_err', 'param. err.', 3), ('eg_deg', 'max\\|e_gamma\\| [deg]', 2),
        ('et_fwd_deg', 'max\\|e_theta\\| fwd [deg]', 2), ('et_back_deg', 'max\\|e_theta\\| back [deg]', 2),
        ('y', 'max\\|y\\| [m]', 2))


def run_metrics(name):
    s = pd.read_csv(os.path.join(ROOT, 'results', 'sitl', f'{name}.csv'))
    s = s[s.t <= 90.0].reset_index(drop=True)
    s['x'], s['z'] = s.x_gt, s.z_gt
    m = R.metrics(s)
    m['y'] = np.abs(s.y_gt[s.t > 0]).max()
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('tag')
    ap.add_argument('--runs', nargs='+', default=['1', '2', '3', '4', '5'])
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    out = a.out or os.path.join(ROOT, 'results', 'sitl', f'{a.tag}_summary.md')
    lines = [f'# Campaign {a.tag}: ground truth, mean +- std over runs {", ".join(a.runs)}', '']
    for path, suf, ylab in (('Straight line', '', 'lateral'), ('Circle (TRC_PATH 1)', '_circ', 'radial')):
        lines += [f'## {path} (y = {ylab} deviation)', '',
                  '| scenario | ' + ' | '.join(c[1] for c in COLS) + ' |', '|' + '---|' * (len(COLS) + 1)]
        for sc, lab in SCEN:
            ms = [run_metrics(f'{a.tag}_{sc}{suf}_{k}') for k in a.runs]
            cells = []
            for key, _, nd in COLS:
                v = np.array([m[key] for m in ms])
                cells.append(f'{v.mean():.{nd}f} +- {v.std(ddof=1):.{nd}f}')
            lines.append(f'| {lab} | ' + ' | '.join(cells) + ' |')
        lines.append('')
    txt = '\n'.join(lines)
    with open(out, 'w') as f:
        f.write(txt)
    print(txt)


if __name__ == '__main__':
    main()
