#!/usr/bin/env python3
"""CPU cores used by processes that are not part of this project's SITL runs (PX4, Gazebo, the run scripts),
averaged over an interval: SITL at faster than real time degrades silently when the host is loaded.

usage: other_cpu.py [interval s (default 5)]   -> prints the number of cores (float)
"""
import os
import sys
import time

MINE = ('tiltrotor_px4', 'trc_flight', 'gz sim', 'px4', 'ruby', 'other_cpu')


def ticks():
    out = {}
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            cmd = open(f'/proc/{pid}/cmdline', 'rb').read().replace(b'\0', b' ').decode(errors='ignore')
            cwd = os.readlink(f'/proc/{pid}/cwd')
            st = open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()
        except (OSError, IndexError):
            continue
        if any(k in cmd for k in MINE) or 'tiltrotor_px4' in cwd:
            continue
        out[pid] = int(st[11]) + int(st[12])
    return out


def main():
    dt = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
    a = ticks()
    time.sleep(dt)
    b = ticks()
    hz = os.sysconf('SC_CLK_TCK')
    print(f'{sum(max(0, v - a.get(p, v)) for p, v in b.items()) / hz / dt:.2f}')


if __name__ == '__main__':
    main()
