#!/usr/bin/env python3
"""Column-by-column comparison of two tables with the REF_COLUMNS (host simulator output vs reference CSV).

    python3 scripts/compare_ref.py test.csv ref.csv[.gz] [--top 10]

Per column: max |test - ref| and the same relative to max |ref| over the run (scale of the column); the first time
the relative difference exceeds 1e-9. Columns that are NaN in both are skipped. Exit code 0 when the worst relative
difference is below 1e-9 (SPEC 3.1 target), 1 otherwise.
"""
import sys

import numpy as np
import pandas as pd


def compare(test, ref, top=10, tol=1e-9):
    a, b = pd.read_csv(test), pd.read_csv(ref)
    n = min(len(a), len(b))
    if len(a) != len(b):
        print(f'rows differ: {len(a)} vs {len(b)}, comparing the first {n}')
    t = b['t'].to_numpy()[:n]
    rows = []
    for c in b.columns:
        x, y = a[c].to_numpy()[:n], b[c].to_numpy()[:n]
        if np.all(np.isnan(x)) and np.all(np.isnan(y)):
            continue
        d = np.abs(x - y)
        scale = max(np.nanmax(np.abs(y)), 1e-300)
        rel = d / scale
        bad = np.where(~(rel <= tol))[0]
        rows.append((np.nanmax(rel) if not np.isnan(rel).any() else np.inf, c, np.nanmax(d), scale,
                     t[bad[0]] if len(bad) else None))
    rows.sort(key=lambda r: -r[0])
    print(f'{"column":14s} {"max rel":>10s} {"max abs":>10s} {"scale":>10s}  first t > {tol:g}')
    for r in rows[:top]:
        print(f'{r[1]:14s} {r[0]:10.2e} {r[2]:10.2e} {r[3]:10.3g}  {r[4] if r[4] is not None else "-"}')
    worst = rows[0][0]
    print(f'worst relative difference {worst:.2e} ({rows[0][1]}) over {len(rows)} columns, {n} rows')
    return worst


if __name__ == '__main__':
    top = int(sys.argv[sys.argv.index('--top') + 1]) if '--top' in sys.argv else 10
    sys.exit(0 if compare(sys.argv[1], sys.argv[2], top) < 1e-9 else 1)
