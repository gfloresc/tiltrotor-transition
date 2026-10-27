#!/usr/bin/env python3
"""Writes the Gazebo model tiltrotor_t1 (vehicle of Table I of the paper) into the PX4 gz models submodule.

    python3 scripts/make_model.py [--print]

Rigid body: total mass m and pitch inertia J of Table I (base link + tilt assemblies + rotors + airspeed sensor),
rotor pairs at x = +-l1 with the tilt pivots and the rotor hubs at the height of the center of mass (no thrust
moment arm in z), four tilt joints (y axis, positive tilts the rotor toward the nose), elevator and elevons as
geared servos (TiltrotorServoSystem). Odometry of base_link at 200 Hz
(OdometryPublisher) for the mocap-like external vision of airframe 4071. Aerodynamics: TiltrotorAeroSystem with the plant coefficients of Table I (the paper
model, eqs. (2)-(3)), wing incidence i_w from the cruise trim with the nominal lift (eq. (11)).
Numbers that are not in Table I (span, lateral rotor offset, roll/yaw inertia, rotor and servo constants,
lateral aerodynamic derivatives) are support choices listed in TABLE_SUPPORT and reported in the README.
"""
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, 'PX4-Autopilot', 'Tools', 'simulation', 'gz', 'models', 'tiltrotor_t1')

# ---- Table I of the paper
TABLE_I = dict(m=2.0, J=0.05, S=0.30, cbar=0.25, l1=0.40, CL0_nom=0.20, CLa_nom=4.0, CD0=0.06, CDa=0.60,
               Cm0=0.02, Cma=-0.40, Cmd=0.80, Tmax=40.0, CL0=0.25, CLa=4.8, Vc=14.0, rho=1.225, g_paper=9.81)
# ---- support choices (not in the paper)
TABLE_SUPPORT = dict(
    span=1.2,                 # m (S / span = cbar)
    ly=0.35,                  # m, lateral offset of the rotors
    Jxx=0.08, Jzz=0.12,       # kg m^2, total roll and yaw inertia
    m_tilt=0.03, m_rotor=0.005, m_airspeed=0.015, m_surface=1e-3,
    I_tilt=1e-3,              # kg m^2, tilt assembly about the tilt axis (includes the reflected servo inertia)
    # geared position servos of the tilts and surfaces (TiltrotorServoSystem, support model): command
    # response = second order wn 30 rad/s, zeta 0.85 (the identified tilt servo), imposed on the joint as a velocity
    # command so that the fuselage motion does not back-drive the joint; effort limits of the joints
    servo_wn=30.0, servo_zeta=0.85, servo_kc=200.0, tilt_effort=20.0, surf_effort=2.0,
    I_surface=1e-5,           # kg m^2, control surface about its hinge
    k_T=1e-5, w_max=1000.0,   # rotor thrust k_T w^2: 10 N per rotor at w_max (Tmax = 40 N)
    k_M=0.02,                 # rotor drag torque / thrust, m
    rotor_cd=0.0,             # rotor drag (H-force) coefficient of the gz motor model, OFF on purpose for paper 1
                              # (pack v17b 5b): x500 value 8.06428e-5, measured in the tunnel
                              # (results/tunnel); to reactivate set it here and run sim_tiltrotor.py --rotor-drag
    tau_up=0.0125, tau_down=0.025,
    surf_max=0.5,             # rad, elevator and elevon joint limits
    CYb=-0.3, Clb=-0.05, Clp=-0.4, Cla=0.3, Cnb=0.06, Cnr=-0.1,
)


def i_w(t: dict) -> float:
    """Wing incidence from the cruise trim (eq. (11)) with the nominal lift: 0.5 rho Vc^2 S CL(i_w) = m g."""
    return (2 * t['m'] * t['g_paper'] / (t['rho'] * t['Vc'] ** 2 * t['S']) - t['CL0_nom']) / t['CLa_nom']


def surface_positions(s: dict) -> dict:
    """Hinge positions (x, y) of the control surfaces in the model frame."""
    y = 0.6 * s['span'] / 1.2 - 0.15
    return dict(left_elevon=(-0.125, y), right_elevon=(-0.125, -y), elevator=(-0.6, 0.0))


def base_inertia(t: dict, s: dict) -> tuple:
    """Base link mass, CoM offset along x and inertia such that the whole model has m, Jxx, J (= Jyy), Jzz about
    the model origin, which is then the CoM (rotors, tilt pivots and wing reference point)."""
    m_arm = s['m_tilt'] + s['m_rotor']
    surf = surface_positions(s).values()
    m_b = t['m'] - 4 * m_arm - s['m_airspeed'] - 3 * s['m_surface']
    x_b = -sum(s['m_surface'] * x for x, _ in surf) / m_b     # base CoM offset that keeps the total CoM at 0
    r2x = 4 * m_arm * s['ly'] ** 2 + sum(s['m_surface'] * y ** 2 for _, y in surf)
    r2y = 4 * m_arm * t['l1'] ** 2 + sum(s['m_surface'] * x ** 2 for x, _ in surf) + m_b * x_b ** 2
    r2z = 4 * m_arm * (t['l1'] ** 2 + s['ly'] ** 2) + sum(s['m_surface'] * (x ** 2 + y ** 2) for x, y in surf) \
        + m_b * x_b ** 2
    # tilt assemblies (0.6 I, I, 0.6 I), rotors, airspeed sensor and surfaces about their own centers (at gamma = 0)
    own_x = 4 * (0.6 * s['I_tilt'] + 9.75e-7) + 1e-5 + 3 * s['I_surface']
    own_y = 4 * (s['I_tilt'] + 1.66704e-4) + 1e-5 + 3 * s['I_surface']
    own_z = 4 * (0.6 * s['I_tilt'] + 1.67604e-4) + 1e-5 + 3 * s['I_surface']
    return m_b, x_b, s['Jxx'] - r2x - own_x, t['J'] - r2y - own_y, s['Jzz'] - r2z - own_z


def inertial(m, ixx, iyy, izz):
    return (f'<inertial><mass>{m:.6g}</mass><inertia><ixx>{ixx:.6g}</ixx><ixy>0</ixy><ixz>0</ixz>'
            f'<iyy>{iyy:.6g}</iyy><iyz>0</iyz><izz>{izz:.6g}</izz></inertia></inertial>')


# Visual skin (no effect on the physics: visuals only; masses, inertias, collisions, joints and plugins are the same):
# the meshes of the PX4 tiltrotor / standard_vtol model (x8 wing and elevons, iris props), scaled to the span of
# Table I. VISUAL_SKIN = 'boxes' restores the primitive shapes.
VISUAL_SKIN = 'px4'
X8_SPAN = 2.144                # m, span of the x8 wing mesh at the scale of the PX4 tiltrotor model (0.001)


def mesh(name, uri, pose, scale, color='0.175 0.175 0.175 1'):
    return (f'<visual name="{name}_visual"><pose>{pose}</pose><geometry><mesh><scale>{scale} {scale} {scale}</scale>'
            f'<uri>{uri}</uri></mesh></geometry><material><ambient>{color}</ambient><diffuse>{color}</diffuse>'
            f'</material></visual>')


def box(name, size, pose='0 0 0 0 0 0', color='0.3 0.3 0.3 1', collision=False):
    g = f'<geometry><box><size>{size}</size></box></geometry>'
    out = f'<visual name="{name}_visual"><pose>{pose}</pose>{g}<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material></visual>'
    if collision:
        out += f'<collision name="{name}_collision"><pose>{pose}</pose>{g}</collision>'
    return out


SENSORS = open(os.path.join(ROOT, 'scripts', 'model_sensors.sdf.in')).read()


def rotor(k, x, y, direction, servo_topic, s):
    """Tilt assembly motor_k (revolute about y, the tilt) and rotor_k (spinning about the assembly z axis)."""
    return f'''
    <link name="motor_{k}"><pose>{x} {y} 0 0 0 0</pose>
      {inertial(s['m_tilt'], 0.6 * s['I_tilt'], s['I_tilt'], 0.6 * s['I_tilt'])}
      <visual name="motor_{k}_visual"><geometry><cylinder><length>0.04</length><radius>0.015</radius></cylinder></geometry>
        <material><ambient>0.2 0.2 0.2 1</ambient><diffuse>0.2 0.2 0.2 1</diffuse></material></visual>
    </link>
    <joint name="motor_{k}_joint" type="revolute"><child>motor_{k}</child><parent>base_link</parent>
      <axis><xyz>0 1 0</xyz><limit><lower>{math.radians(-15):.6f}</lower><upper>{math.radians(105):.6f}</upper>
        <effort>{s['tilt_effort']}</effort></limit><dynamics><damping>0</damping></dynamics></axis>
    </joint>
    <link name="rotor_{k}"><pose>{x} {y} 0 0 0 0</pose>
      {inertial(s['m_rotor'], 9.75e-07, 1.66704e-04, 1.67604e-04)}
      {rotor_visual(k, direction)}
    </link>
    <joint name="rotor_{k}_joint" type="revolute"><child>rotor_{k}</child><parent>motor_{k}</parent>
      <axis><xyz>0 0 1</xyz><limit><lower>-1e+16</lower><upper>1e+16</upper></limit></axis>
    </joint>
    <plugin filename="gz-sim-multicopter-motor-model-system" name="gz::sim::systems::MulticopterMotorModel">
      <jointName>rotor_{k}_joint</jointName><linkName>rotor_{k}</linkName><turningDirection>{direction}</turningDirection>
      <timeConstantUp>{s['tau_up']}</timeConstantUp><timeConstantDown>{s['tau_down']}</timeConstantDown>
      <maxRotVelocity>{s['w_max']:.1f}</maxRotVelocity><motorConstant>{s['k_T']:.6g}</motorConstant>
      <momentConstant>{s['k_M']}</momentConstant><commandSubTopic>command/motor_speed</commandSubTopic>
      <motorNumber>{k}</motorNumber><rotorDragCoefficient>{s['rotor_cd']:.6g}</rotorDragCoefficient>
      <rollingMomentCoefficient>1e-06</rollingMomentCoefficient><rotorVelocitySlowdownSim>20</rotorVelocitySlowdownSim>
      <motorType>velocity</motorType>
    </plugin>
    {servo(f'motor_{k}_joint', servo_topic, math.radians(-15), math.radians(105), s, 'tilt_dist')}'''


def rotor_visual(k, direction):
    if VISUAL_SKIN == 'px4':
        color = '0 0 1 1' if k in (0, 2) else '0.1 0.1 0.1 1'   # front props blue, as in the PX4 model
        return mesh(f'rotor_{k}', f'model://standard_vtol/meshes/iris_prop_{direction}.dae', '0 0 0.03 0 0 0', 1, color)
    return ('<visual name="rotor_{0}_visual"><pose>0 0 0.03 0 0 0</pose><geometry><cylinder><length>0.005</length>'
            '<radius>0.12</radius></cylinder></geometry><material><ambient>0.6 0.6 0.6 0.6</ambient>'
            '<diffuse>0.6 0.6 0.6 0.6</diffuse></material></visual>').format(k)


def servo(joint, topic, lower, upper, s, dist_topic=''):
    """Geared position servo (TiltrotorServoSystem): second order wn, zeta from the command, rigid to the fuselage;
    dist_topic: disturbance acceleration added to the servo model (Delta_gamma of scenario S2, tilts only)."""
    dist = f'<dist_topic>{dist_topic}</dist_topic>' if dist_topic else ''
    return (f'<plugin filename="libTiltrotorServoSystem.so" name="custom::TiltrotorServoSystem">'
            f'<joint_name>{joint}</joint_name><sub_topic>{topic}</sub_topic><wn>{s["servo_wn"]}</wn>'
            f'<zeta>{s["servo_zeta"]}</zeta><k_c>{s["servo_kc"]}</k_c><lower>{lower:.6f}</lower>'
            f'<upper>{upper:.6f}</upper>{dist}</plugin>')


def surface(name, servo_topic, s):
    """Control surface on the same geared servo as the tilts."""
    x, y = surface_positions(s)[name]
    return f'''
    <link name="{name}"><pose>{x} {y} 0 0 0 0</pose>{inertial(s['m_surface'], s['I_surface'], s['I_surface'], s['I_surface'])}
      {surface_visual(name, x, y, s)}
    </link>
    <joint name="{name}_joint" type="revolute"><child>{name}</child><parent>base_link</parent>
      <axis><xyz>0 1 0</xyz><limit><lower>{-s['surf_max']}</lower><upper>{s['surf_max']}</upper>
        <effort>{s['surf_effort']}</effort></limit></axis>
    </joint>
    {servo(f'{name}_joint', servo_topic, -s['surf_max'], s['surf_max'], s)}'''


def surface_visual(name, x, y, s):
    if VISUAL_SKIN == 'px4' and name != 'elevator':
        # x8 elevon meshes at their place on the scaled x8 wing (mesh origins of the PX4 tiltrotor model, scaled)
        k = s['span'] / X8_SPAN
        o = dict(left_elevon=(-0.105, 0.304), right_elevon=(0.281, -1.632))[name]
        return mesh(name, f'model://standard_vtol/meshes/x8_elevon_{name.split("_")[0]}.dae',
                    f'{k * o[0] - x:.4f} {k * o[1] - y:.4f} {-0.034 * k:.4f} 1.5707963268 0 3.1415926536', 0.001 * k,
                    '0.3 0.3 0.3 1')
    return box(name, '0.06 0.25 0.005', '-0.03 0 0 0 0 0', '0.5 0.5 0.5 1')


def model_sdf(t=TABLE_I, s=TABLE_SUPPORT):
    m_b, x_b, ixx, iyy, izz = base_inertia(t, s)
    assert min(m_b, ixx, iyy, izz) > 0, (m_b, ixx, iyy, izz)
    l1, ly = t['l1'], s['ly']
    rotors = ''.join([
        rotor(0, l1, -ly, 'ccw', 'servo_3', s),    # front right  (gz FLU: y left)
        rotor(1, -l1, ly, 'ccw', 'servo_5', s),    # rear left
        rotor(2, l1, ly, 'cw', 'servo_4', s),      # front left
        rotor(3, -l1, -ly, 'cw', 'servo_6', s),    # rear right
    ])
    surfaces = (surface('left_elevon', 'servo_0', s) + surface('right_elevon', 'servo_1', s)
                + surface('elevator', 'servo_2', s))
    aero = f'''
    <plugin filename="libTiltrotorAeroSystem.so" name="custom::TiltrotorAeroSystem">
      <link_name>base_link</link_name><rho>{t['rho']}</rho><S>{t['S']}</S><cbar>{t['cbar']}</cbar><span>{s['span']}</span>
      <i_w>{i_w(t):.9f}</i_w>
      <CL0>{t['CL0']}</CL0><CLa>{t['CLa']}</CLa><CD0>{t['CD0']}</CD0><CDa>{t['CDa']}</CDa>
      <Cm0>{t['Cm0']}</Cm0><Cma>{t['Cma']}</Cma><Cmd>{t['Cmd']}</Cmd><alpha_max>0.6</alpha_max><v_min>1.0</v_min>
      <CYb>{s['CYb']}</CYb><Clb>{s['Clb']}</Clb><Clp>{s['Clp']}</Clp><Cla>{s['Cla']}</Cla><Cnb>{s['Cnb']}</Cnb><Cnr>{s['Cnr']}</Cnr>
      <elevator_joint>elevator_joint</elevator_joint><left_elevon_joint>left_elevon_joint</left_elevon_joint>
      <right_elevon_joint>right_elevon_joint</right_elevon_joint><elevator_sign>1</elevator_sign><aileron_sign>1</aileron_sign>
      <wind>0 0 0</wind>
    </plugin>
    <plugin filename="libTiltrotorWrenchSystem.so" name="custom::TiltrotorWrenchSystem">
      <link_name>base_link</link_name>
    </plugin>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <dimensions>3</dimensions><odom_publish_frequency>200</odom_publish_frequency>
    </plugin>
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
      <joint_name>motor_0_joint</joint_name><joint_name>motor_1_joint</joint_name><joint_name>motor_2_joint</joint_name>
      <joint_name>motor_3_joint</joint_name><joint_name>elevator_joint</joint_name><joint_name>left_elevon_joint</joint_name>
      <joint_name>right_elevon_joint</joint_name><joint_name>rotor_0_joint</joint_name><joint_name>rotor_1_joint</joint_name>
      <joint_name>rotor_2_joint</joint_name><joint_name>rotor_3_joint</joint_name>
    </plugin>'''
    if VISUAL_SKIN == 'px4':
        k = s['span'] / X8_SPAN
        skin = (mesh('x8_wing', 'model://standard_vtol/meshes/x8_wing.dae',
                     f'{0.53 * k:.4f} {-1.072 * k:.4f} {-0.1 * k:.4f} 1.5707963268 0 3.1415926536', 0.001 * k)
                + box('tail_boom', '0.45 0.02 0.02', '-0.4 0 0 0 0 0', '0.175 0.175 0.175 1'))
        fuselage = ('<collision name="fuselage_collision"><pose>-0.1 0 0 0 0 0</pose><geometry><box>'
                    '<size>0.9 0.12 0.10</size></box></geometry></collision>')
    else:
        skin = (box('fuselage', '0.9 0.12 0.10', '-0.1 0 0 0 0 0', '0.85 0.85 0.85 1')
                + box('wing', f'{t["cbar"]} {s["span"]} 0.02', f'0 0 0.02 0 {-i_w(t):.4f} 0', '0.9 0.9 0.9 1'))
        fuselage = ('<collision name="fuselage_collision"><pose>-0.1 0 0 0 0 0</pose><geometry><box>'
                    '<size>0.9 0.12 0.10</size></box></geometry></collision>')
    body = (skin + fuselage
            + box('boom_l', f'{2 * l1} 0.02 0.02', f'0 {ly} 0 0 0 0', '0.2 0.2 0.2 1')
            + box('boom_r', f'{2 * l1} 0.02 0.02', f'0 {-ly} 0 0 0 0', '0.2 0.2 0.2 1')
            + box('gear', '0.5 0.5 0.02', '0 0 -0.09 0 0 0', '0.2 0.2 0.2 0.3', collision=True))
    return f'''<?xml version="1.0"?>
<!-- tiltrotor_t1: quad tilt-rotor of Table I of the transition paper (RAPTOR Lab). Generated by scripts/make_model.py,
     do not edit by hand. m = {t['m']} kg, J = {t['J']} kg m^2, S = {t['S']} m^2, l1 = {t['l1']} m, Tmax = {t['Tmax']} N,
     plant lift ({t['CL0']}, {t['CLa']}), i_w = {math.degrees(i_w(t)):.3f} deg. -->
<sdf version="1.9">
  <model name="tiltrotor_t1">
    <pose>0 0 0.1 0 0 0</pose>
    <link name="base_link">
      {inertial(m_b, ixx, iyy, izz).replace('<inertial>', f'<inertial><pose>{x_b:.6g} 0 0 0 0 0</pose>', 1)}
      {body}
{SENSORS}
    </link>
    <!-- airspeed link of model://airspeed (same mass, inertia and visual) without the gz air_speed sensor, which
         ignores the wind of S3: the pitot is simulated by TiltrotorAeroSystem on the same topic -->
    <link name="airspeed_link"><pose>0 0 0 0 0 0</pose>
      <inertial><pose>0 0 0 0 0 0</pose><mass>{s['m_airspeed']}</mass>
        <inertia><ixx>1e-05</ixx><ixy>0</ixy><ixz>0</ixz><iyy>1e-05</iyy><iyz>0</iyz><izz>1e-05</izz></inertia></inertial>
      <visual name="visual"><pose>0 0 0 0 1.57 0</pose><geometry><cylinder><radius>0.004</radius><length>0.08</length>
        </cylinder></geometry><material><diffuse>0.0 0.0 0.0</diffuse><specular>0.5 0.5 0.5</specular></material></visual>
    </link>
    <joint name="airspeed_joint" type="fixed"><parent>base_link</parent><child>airspeed_link</child></joint>
{rotors}
{surfaces}
{aero}
  </model>
</sdf>
'''


def tunnel_sdf(sdf: str) -> str:
    """Wind-tunnel variant (SPEC Section 3.3 checks): the vehicle on a carriage that moves along the world x axis at a
    commanded speed (prismatic joint, gz JointController in velocity mode, topic /tunnel/vel), with the pitch held by
    a revolute joint (y axis of the model, positive nose down; JointPositionController, topic /tunnel/pitch) that
    carries a force-torque sensor (topic /tunnel/ft, wrench on base_link in the base_link frame). At constant speed
    and pitch the sensor reads minus (gravity + aerodynamics + rotor forces) of everything attached to base_link."""
    rig = '''
    <link name="carriage">
      <inertial><mass>1.0</mass><inertia><ixx>0.01</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.01</iyy><iyz>0</iyz><izz>0.01</izz></inertia></inertial>
    </link>
    <joint name="tunnel_joint" type="prismatic"><parent>world</parent><child>carriage</child>
      <axis><xyz>1 0 0</xyz><limit><lower>-1e6</lower><upper>1e6</upper><effort>1e6</effort><velocity>100</velocity></limit></axis>
    </joint>
    <joint name="pitch_joint" type="revolute"><parent>carriage</parent><child>base_link</child>
      <axis><xyz>0 1 0</xyz><limit><lower>-1.0</lower><upper>1.0</upper><effort>1e6</effort></limit></axis>
      <sensor name="tunnel_ft" type="force_torque"><always_on>1</always_on><update_rate>1000</update_rate>
        <topic>/tunnel/ft</topic>
        <force_torque><frame>child</frame><measure_direction>parent_to_child</measure_direction></force_torque>
      </sensor>
    </joint>
    <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
      <joint_name>tunnel_joint</joint_name><topic>/tunnel/vel</topic><initial_velocity>0</initial_velocity>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>pitch_joint</joint_name><topic>/tunnel/pitch</topic><use_velocity_commands>true</use_velocity_commands>
      <p_gain>20</p_gain><cmd_max>5</cmd_max><cmd_min>-5</cmd_min>
    </plugin>
  </model>'''
    sdf = sdf.replace('<model name="tiltrotor_t1">', '<model name="tiltrotor_t1_tunnel">', 1)
    sdf = sdf.replace('<pose>0 0 0.1 0 0 0</pose>', '<pose>0 0 10 0 0 0</pose>', 1)
    return sdf.replace('\n  </model>', rig, 1)


def main():
    sdf = model_sdf()
    if '--print' in sys.argv:
        print(sdf)
        return
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, 'model.sdf'), 'w') as f:
        f.write(sdf)
    with open(os.path.join(OUT, 'model.config'), 'w') as f:
        f.write('<?xml version="1.0"?>\n<model>\n  <name>tiltrotor_t1</name>\n  <version>1.0</version>\n'
                '  <sdf version="1.9">model.sdf</sdf>\n  <author><name>RAPTOR Lab, TAMIU</name></author>\n'
                '  <description>Quad tilt-rotor of Table I of the transition paper, all four rotors tilt.'
                '</description>\n</model>\n')
    tunnel = os.path.join(os.path.dirname(OUT), 'tiltrotor_t1_tunnel')
    os.makedirs(tunnel, exist_ok=True)
    with open(os.path.join(tunnel, 'model.sdf'), 'w') as f:
        f.write(tunnel_sdf(sdf))
    with open(os.path.join(tunnel, 'model.config'), 'w') as f:
        f.write('<?xml version="1.0"?>\n<model>\n  <name>tiltrotor_t1_tunnel</name>\n  <version>1.0</version>\n'
                '  <sdf version="1.9">model.sdf</sdf>\n  <author><name>RAPTOR Lab, TAMIU</name></author>\n'
                '  <description>tiltrotor_t1 on a wind-tunnel carriage with a force-torque sensor (checks only).'
                '</description>\n</model>\n')
    m_b, x_b, ixx, iyy, izz = base_inertia(TABLE_I, TABLE_SUPPORT)
    print(f'written {OUT}: i_w = {math.degrees(i_w(TABLE_I)):.4f} deg, base m {m_b:.4f} kg at x {x_b * 1e3:.3f} mm, '
          f'I ({ixx:.5f}, {iyy:.5f}, {izz:.5f})')


if __name__ == '__main__':
    main()
