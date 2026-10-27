#!/usr/bin/env python3
"""Video world of tiltrotor_t1 (scripts/record_videos.sh), after the multi-rotor project: tiltrotor_world.sdf with the
same physics plus the TiltrotorVideoSystem plugin and its models: follow camera (sensor trc_cam, 30 Hz of simulation
time), reference marker (green sphere), reference path (green dots along the 630 m of the profile), vehicle trail
(orange dots, the last 18 s), a 5 m grid on the ground along the path and a larger ground visual. Only visuals and
camera sensors are added; collisions, physics and every system of the flight world are unchanged.

usage: make_video_world.py [straight|circle|clean]
  straight (default): -> PX4-Autopilot/Tools/simulation/gz/worlds/tiltrotor_world_video.sdf
  clean: the straight world without the markers (reference, path, trail) and with a 2400 x 2025 follow camera, for
         still images of the paper (scripts/sitl_snapshot_fig.py) -> tiltrotor_world_video_clean.sdf
  circle: the circle path of TRC_PATH 1 (radius 630 m / 2 pi, left turn from north): reference path on the circle
          and the grid around it, plus
            - a far follow camera (trc_far, 25 m behind, outside the turn and above): the vehicle on the circle,
            - a fixed wide camera (trc_wide) that sees the whole circle,
          and models seen only by some cameras (visibility flags against the camera masks: close camera 1, far 4,
          wide 2): the circle as a ring of boxes at the path altitude (wide) and as a thin ring at the same
          altitude (far), a beacon on the vehicle and a trail of the whole profile colored by phase, blue hover,
          orange transition, red cruise
          (wide)
          -> tiltrotor_world_video_circle.sdf
"""
import os
import sys
import re

from paths import PX4

WORLDS = os.path.join(PX4, 'Tools', 'simulation', 'gz', 'worlds')
CAM_W, CAM_H, CAM_FOV = 1280, 1080, 0.80
CAM_OFFSET = '3.4 -1.7 1.0'      # ENU from the vehicle: east of the path (north, +y), slightly behind, above
N_PATH, PATH_LENGTH = 421, 630.0
N_TRAIL, TRAIL_PERIOD = 900, 0.02    # the last 18 s, a dot every 0.28 m in cruise
GRID = dict(east=(-30, 30), north=(-30, 690), step=5.0)
CIRCLE_R = 630.0 / (2 * 3.141592653589793)     # = TRC_CIRC_R
# wide view of the circle (center at east -R, north 0; the vehicle starts at the east end heading north)
WIDE_W, WIDE_H, WIDE_FOV = 1280, 720, 1.05
WIDE_POSE = f'{-CIRCLE_R:.2f} -185 235 0 0.90 1.5708'    # south of the center, looking north and down
FAR_W, FAR_H, FAR_FOV = 1280, 720, 0.6
FAR_OFFSET = '6 -14 5'           # ENU at the start (path north): outside the left turn, behind, above
N_WIDE_TRAIL, WIDE_TRAIL_PERIOD, N_RING = 200, 0.25, 160   # per phase: 50 s of trail
# studio-white scene of the videos: sky (background), ground, grid lines
STUDIO = ('0.965 0.970 0.976', '0.97 0.97 0.96', '0.70 0.70 0.70')
# hover, transition, cruise: (diffuse, emissive)
PHASE_RGB = (('0.10 0.30 1.0', '0.03 0.10 0.45'), ('1.0 0.42 0.0', '0.45 0.15 0.0'), ('0.95 0.03 0.03', '0.45 0.0 0.0'))
WIDE_ONLY, FAR_ONLY = 2, 4       # visibility flags against the camera masks


def dot(name, rgb, r, alpha=0.0, emissive=None, flags=None):
    vis = f'<visibility_flags>{flags}</visibility_flags>' if flags else ''
    return (f'    <model name="{name}"><static>true</static><pose>0 0 -50 0 0 0</pose><link name="link">'
            f'<visual name="v">{vis}<geometry><sphere><radius>{r}</radius></sphere></geometry><transparency>{alpha}</transparency>'
            f'<cast_shadows>false</cast_shadows><material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse>'
            f'<emissive>{emissive or rgb} 1</emissive></material></visual></link></model>')


def segment(name, length, rgb, flags, size='0.9 0.3'):
    return (f'    <model name="{name}"><static>true</static><pose>0 0 -50 0 0 0</pose><link name="link">'
            f'<visual name="v"><visibility_flags>{flags}</visibility_flags><geometry><box><size>{length:.3f} {size}'
            f'</size></box></geometry><cast_shadows>false</cast_shadows><material><ambient>{rgb} 1</ambient>'
            f'<diffuse>{rgb} 1</diffuse><emissive>{rgb} 1</emissive></material></visual></link></model>')


def grid(g=GRID, rgb=STUDIO[2]):
    (e0, e1), (n0, n1), d = g['east'], g['north'], g['step']
    ce, cn, le, ln = 0.5 * (e0 + e1), 0.5 * (n0 + n1), e1 - e0, n1 - n0
    mat = f'<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>'
    out = ['    <model name="trc_grid"><static>true</static><link name="link">']
    k = 0
    e = e0
    while e <= e1 + 1e-9:
        out.append(f'<visual name="ge{k}"><pose>{e:g} {cn:g} 0.004 0 0 0</pose><geometry><box><size>0.2 {ln:g} 0.004</size>'
                   f'</box></geometry>{mat}<cast_shadows>false</cast_shadows></visual>')
        e += d
        k += 1
    n = n0
    while n <= n1 + 1e-9:
        out.append(f'<visual name="gn{k}"><pose>{ce:g} {n:g} 0.004 0 0 0</pose><geometry><box><size>{le:g} 0.2 0.004</size>'
                   f'</box></geometry>{mat}<cast_shadows>false</cast_shadows></visual>')
        n += d
        k += 1
    out.append('</link></model>')
    return ''.join(out)


def camera(name, topic, pose, w, h, fov, mask=None):
    m = f'<visibility_mask>{mask}</visibility_mask>' if mask is not None else ''
    return (f'    <model name="{name}"><static>true</static><pose>{pose}</pose><link name="link">'
            '<sensor name="cam" type="camera"><always_on>1</always_on><update_rate>30</update_rate><visualize>false</visualize>'
            f'<topic>{topic}</topic><camera><horizontal_fov>{fov}</horizontal_fov>'
            f'<image><width>{w}</width><height>{h}</height><format>R8G8B8</format></image>'
            f'<clip><near>0.05</near><far>1500</far></clip>{m}</camera></sensor></link></model>')


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else 'straight'
    circle, clean = mode == 'circle', mode == 'clean'
    name = {'circle': 'tiltrotor_world_video_circle', 'clean': 'tiltrotor_world_video_clean'}.get(mode,
                                                                                                 'tiltrotor_world_video')
    cam_w, cam_h = (2400, 2025) if clean else (CAM_W, CAM_H)
    # scene colors: studio white for the videos (2026-10-27); the clean world of the paper snapshots keeps the
    # colors it was recorded with
    sky, ground = ('0.70 0.80 0.90', '0.62 0.68 0.56') if clean else STUDIO[:2]
    src = open(os.path.join(WORLDS, 'tiltrotor_world.sdf')).read()
    rep = [('<world name="tiltrotor_world">', f'<world name="{name}">'),
           ('    <!-- tiltrotor_ctrl experiments:', '    <!-- video version of tiltrotor_world.sdf (scripts/make_video_world.py): same '
            'physics, plus camera and markers.\n         tiltrotor_ctrl experiments:'),
           ('<background>0.7 0.7 0.7 1</background>', f'<background>{sky} 1</background>'),
           ('<size>500 500</size>', '<size>3000 3000</size>'),
           ('<ambient>0.8 0.8 0.8 1</ambient>\n            <diffuse>0.8 0.8 0.8 1</diffuse>',
            f'<ambient>{ground} 1</ambient>\n            <diffuse>{ground} 1</diffuse>')]
    for a, b in rep:
        assert src.count(a) == 1, a
        src = src.replace(a, b, 1)
    wide = far = ''
    if circle:
        far = f"""      <far_camera_model>trc_far</far_camera_model>
      <far_camera_offset>{FAR_OFFSET}</far_camera_offset>
"""
        wide = f"""      <wide_beacon_prefix>trc_beacon_</wide_beacon_prefix>
      <wide_trail_prefix>trc_wtrail_</wide_trail_prefix>
      <wide_trail_count>{N_WIDE_TRAIL}</wide_trail_count>
      <wide_trail_period>{WIDE_TRAIL_PERIOD}</wide_trail_period>
      <wide_path_prefix>trc_ring_</wide_path_prefix>
      <wide_path_count>{N_RING}</wide_path_count>
      <ground_path_prefix>trc_gring_</ground_path_prefix>
      <ground_path_gap>6.0</ground_path_gap>
      <phase_times>5 25 40 80</phase_times>
"""
    plugin = f"""    <plugin filename="libTiltrotorVideoSystem.so" name="custom::TiltrotorVideoSystem">
      <model_prefix>tiltrotor_t1</model_prefix>
      <link_name>base_link</link_name>
      <camera_model>trc_cam</camera_model>
      <camera_offset>{CAM_OFFSET}</camera_offset>
      <follow_tc>0</follow_tc>
{far}
      <reference_model>trc_ref</reference_model>
      <path_prefix>trc_path_</path_prefix>
      <path_count>{N_PATH}</path_count>
      <path_length>{PATH_LENGTH}</path_length>
      <path_yaw>1.5707963</path_yaw>
      <path_radius>{CIRCLE_R if circle else 0.0:.4f}</path_radius>
      <path_dir>1</path_dir>
      <trail_prefix>trc_trail_</trail_prefix>
      <trail_count>{N_TRAIL}</trail_count>
      <trail_period>{TRAIL_PERIOD}</trail_period>
{wide}    </plugin>
"""
    # a world with its own plugins does not load the default systems of the server configuration: the systems of
    # PX4's server.config (the ones the flight world gets) are listed explicitly, so that the physics is the same
    cfg = open(os.path.join(PX4, 'src', 'modules', 'simulation', 'gz_bridge', 'server.config')).read()
    cfg = re.sub(r'<!--.*?-->', '', cfg, flags=re.S)
    systems = re.findall(r'<plugin [^>]*?(?:/>|>.*?</plugin>)', cfg, flags=re.S)
    systems = ['    ' + re.sub(r'\s(entity_name|entity_type)="[^"]*"', '', x) for x in systems]
    anchor = '    <physics type="ode">'
    src = src.replace(anchor, '\n'.join(systems) + '\n' + plugin + anchor, 1)
    models = ['    <!-- ===== video only (TiltrotorVideoSystem) ===== -->',
              camera('trc_cam', 'trc_cam', '3 -3 22 0 0 0', cam_w, cam_h, CAM_FOV, mask=1 if circle else None),
              '    <model name="trc_ref"><static>true</static><pose>0 0 -50 0 0 0</pose><link name="link">'
              '<visual name="sphere"><geometry><sphere><radius>0.045</radius></sphere></geometry><transparency>0.5</transparency>'
              '<cast_shadows>false</cast_shadows><material><ambient>0 0.8 0 1</ambient><diffuse>0 0.9 0 1</diffuse>'
              '<emissive>0 0.4 0 1</emissive></material></visual></link></model>']
    models += [dot(f'trc_path_{i}', '0 0.7 0', 0.025) for i in range(N_PATH)]
    models += [dot(f'trc_trail_{i}', '1 0.45 0', 0.012, emissive='0.55 0.16 0') for i in range(N_TRAIL)]
    if clean:
        models = models[:2]     # camera only: the plugin finds no markers and leaves them out
    if circle:
        models.append(camera('trc_wide', 'trc_wide', WIDE_POSE, WIDE_W, WIDE_H, WIDE_FOV, mask=WIDE_ONLY | 1))
        models.append(camera('trc_far', 'trc_far', '0 -20 30 0 0 0', FAR_W, FAR_H, FAR_FOV, mask=FAR_ONLY | 1))
        seg = 2 * 3.141592653589793 * CIRCLE_R / N_RING * 0.55
        models += [segment(f'trc_ring_{i}', seg, '0 0.6 0', WIDE_ONLY) for i in range(N_RING)]
        models += [segment(f'trc_gring_{i}', seg, '0 0.55 0', FAR_ONLY, size='0.06 0.06') for i in range(N_RING)]
        for k, (rgb, em) in enumerate(PHASE_RGB):
            models.append(dot(f'trc_beacon_{k}', rgb, 3.5, emissive=em, flags=WIDE_ONLY))
            models += [dot(f'trc_wtrail_{k}_{i}', rgb, 1.0, emissive=em, flags=WIDE_ONLY) for i in range(N_WIDE_TRAIL)]
    models.append(grid(dict(east=(-215, 15), north=(-115, 115), step=5.0) if circle else GRID,
                       rgb='0.32 0.36 0.30' if clean else STUDIO[2]))
    src = src.replace('  </world>', '\n'.join(models) + '\n  </world>', 1)
    out = os.path.join(WORLDS, f'{name}.sdf')
    open(out, 'w').write(src)
    print('written', out)


if __name__ == '__main__':
    main()
