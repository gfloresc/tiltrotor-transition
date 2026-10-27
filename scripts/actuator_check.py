#!/usr/bin/env python3
"""Measures the actuator mapping of the running SITL (vehicle on the ground, disarmed): PX4 actuator_test drives
one output at a time and the result is read back from Gazebo.

    scripts/sitl.sh start tiltrotor_world 4070
    python3 scripts/actuator_check.py [--out results/mapping/actuator_map.json]

Servos 1..7: command v in [-1, 1] -> gz servo topic value and steady joint position (joint_state).
Motors 1..4: command v in [0, 1] -> rotor speed command in /<m>/command/motor_speed (index = motorNumber;
    this is the topic gz_bridge publishes and MulticopterMotorModel subscribes to).
Tilt direction: world direction of the rotor axis (rotor link z) after a tilt step, from the dynamic pose.
"""
import json
import os
import re
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PX4_BIN = os.path.join(ROOT, 'PX4-Autopilot', 'build', 'px4_sitl_default', 'bin')
ROOTFS = os.path.join(ROOT, 'PX4-Autopilot', 'build', 'px4_sitl_default', 'rootfs')
WORLD, MODEL = 'tiltrotor_world', 'tiltrotor_t1_0'
JOINTS = ['left_elevon_joint', 'right_elevon_joint', 'elevator_joint',
          'motor_0_joint', 'motor_1_joint', 'motor_2_joint', 'motor_3_joint']


def gz_echo(topic: str, timeout: float = 5.0) -> str:
    try:
        return subprocess.run(['gz', 'topic', '-e', '-n', '1', '-t', topic], capture_output=True, text=True,
                              timeout=timeout).stdout
    except subprocess.TimeoutExpired:
        return ''


def joint_positions() -> dict:
    txt = gz_echo(f'/world/{WORLD}/model/{MODEL}/joint_state')
    out = {}
    for block in txt.split('joint {')[1:]:
        name = re.search(r'name: "([^"]+)"', block).group(1)
        pos = re.search(r'position: ([-0-9.e+]+)\n\s+velocity', block)
        out[name] = float(pos.group(1)) if pos else 0.0
    return out


def scalar(topic: str) -> float:
    m = re.search(r'data: ([-0-9.e+]+)', gz_echo(topic))
    return float(m.group(1)) if m else float('nan')


def motor_speeds() -> list:
    return [float(x) for x in re.findall(r'velocity: ([-0-9.e+]+)', gz_echo(f'/{MODEL}/command/motor_speed'))]


def rotor_axis(k: int) -> list:
    """World direction of the z axis of rotor_k from the dynamic pose (quaternion)."""
    txt = gz_echo(f'/world/{WORLD}/dynamic_pose/info')
    for block in txt.split('pose {')[1:]:
        if f'name: "rotor_{k}"' in block:
            q = {c: 0.0 for c in 'xyzw'}
            ori = block[block.index('orientation'):]
            for c in 'xyzw':
                m = re.search(rf'\b{c}: ([-0-9.e+]+)', ori)
                if m:
                    q[c] = float(m.group(1))
            x, y, z, w = q['x'], q['y'], q['z'], q['w']
            return [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)]
    return []


def actuator(kind: str, idx: int, value: float, hold: float):
    """Runs px4 actuator_test for `hold` seconds in the background; returns the process."""
    return subprocess.Popen([os.path.join(PX4_BIN, 'px4-actuator_test'), 'set', f'-{kind}', str(idx), '-v', str(value),
                             '-t', str(hold)], cwd=ROOTFS, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    out_path = sys.argv[sys.argv.index('--out') + 1] if '--out' in sys.argv else os.path.join(ROOT, 'results', 'mapping', 'actuator_map.json')
    res = {'idle_joints': joint_positions(), 'servos': {}, 'motors': {}, 'tilt_axis': {}}
    for s in range(1, 8):
        rows = []
        for v in (-1.0, -0.5, 0.0, 0.5, 1.0):
            p = actuator('s', s, v, 4.0)
            time.sleep(2.5)
            jp = joint_positions()
            rows.append(dict(cmd=v, topic=scalar(f'/model/{MODEL}/servo_{s - 1}'),
                             moved={k: jp.get(k, 0.0) for k in JOINTS}))
            if s >= 4 and v == 0.5:
                res['tilt_axis'][f'servo{s}'] = {k: rotor_axis(k) for k in range(4)}
            p.wait()
            time.sleep(1.0)
        res['servos'][f'servo{s}'] = rows
        print(f'servo {s}:', [(r['cmd'], round(r['topic'], 4)) for r in rows], flush=True)
    for mtr in range(1, 5):
        rows = []
        for v in (0.25, 0.5, 1.0):
            p = actuator('m', mtr, v, 3.0)
            time.sleep(1.5)
            rows.append(dict(cmd=v, speeds=motor_speeds()))
            p.wait()
            time.sleep(1.0)
        res['motors'][f'motor{mtr}'] = rows
        print(f'motor {mtr}:', [(r['cmd'], [round(x, 1) for x in r['speeds']]) for r in rows], flush=True)
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, 'w') as f:
        json.dump(res, f, indent=1)
    print('written', out_path)


if __name__ == '__main__':
    main()
