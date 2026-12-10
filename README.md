# Robust thrust-vectoring control of tilt-rotor VTOL vehicles

Code, results, and paper sources of *"Robust Thrust-Vectoring Control of Tilt-Rotor VTOL Vehicles Across Hover,
Transition, and Cruise"*, by Gerardo Flores and Mahmoud T. Khasawneh (RAPTOR Lab, Texas A&M International University),
submitted to the IEEE Transactions on Aerospace and Electronic Systems.

A single control law takes a quad tilt-rotor from hover to cruise and back without switching between flight modes. The
translational loop computes the specific force, a thrust-vector allocation realizes it with the tilt on a conversion
schedule, a composite adaptive law estimates the lift coefficients, and generalized super-twisting loops close the
pitch and the tilt. The law runs as a PX4 module at 1 kHz, validated in software-in-the-loop with Gazebo Harmonic, and
the same module builds for flight-control hardware, so it can be taken to a real vehicle (see
[Flight hardware](#flight-hardware)).

**Paper:** [PDF](paper/tiltrotor_transition_2026/tiltrotor_transition.pdf) ·
[supplementary material](paper/tiltrotor_transition_2026/supplementary.pdf) ·
**Video:** [youtu.be/6B3X8AGXM6Y](https://youtu.be/6B3X8AGXM6Y)

![Software-in-the-loop flight in PX4 and Gazebo: hover, forward transition, cruise, and back transition](docs/media/sitl_snapshots.png)

## Video

[![Supplementary video: software-in-the-loop flights of the tilt-rotor in PX4 and Gazebo](docs/media/video_thumbnail.jpg)](https://youtu.be/6B3X8AGXM6Y)

Software-in-the-loop flights in PX4 and Gazebo (3:55): hover to cruise to hover without and with disturbances, on a
straight path and on a circle of 100 m radius, with head and tail wind and gusts.

## Layout

| Path | Content |
|---|---|
| `paper/tiltrotor_transition_2026/` | paper and supplementary material (LaTeX, figures); `sim/` has the Python simulator of the paper (`sim_tiltrotor.py`) and the figure scripts |
| `px4/` | PX4 part: `patches/` against PX4-Autopilot v1.17.0 and PX4-gazebo-models, and the same files in full under `PX4-Autopilot/` and `PX4-gazebo-models/` |
| `px4/PX4-Autopilot/src/modules/tiltrotor_ctrl/` | the controller: `TiltCore` (law, independent of uORB) and the module wrapper `TiltrotorCtrl` |
| `px4/PX4-Autopilot/src/modules/simulation/gz_plugins/` | Gazebo systems: aerodynamics of the paper (`tiltrotor_aero`), geared servos, disturbance wrench, video markers |
| `px4/PX4-gazebo-models/` | vehicle `tiltrotor_t1` (Table I of the paper), worlds |
| `sim_host/` | host simulator that compiles the same `TiltCore.cpp` and replays references and flight logs |
| `scripts/` | SITL launch, flights (pymavlink), identification, metrics, figures, videos |
| `results/` | metrics, tables, and figures of the SITL campaigns |
| `docs/sitl_report.md` | software-in-the-loop report |

## Requirements

Ubuntu 22.04 (x86_64), Python 3.10 with `numpy`, `matplotlib`, `pandas`, `pymavlink`, and `pyulog`, Gazebo Harmonic,
and the PX4 toolchain (`Tools/setup/ubuntu.sh` of PX4-Autopilot).

## Build

```bash
git clone --recursive -b v1.17.0 https://github.com/PX4/PX4-Autopilot.git
cd PX4-Autopilot
git apply ../px4/patches/PX4-Autopilot_v1.17.0.patch
(cd Tools/simulation/gz && git apply ../../../../px4/patches/PX4-gazebo-models.patch)
make px4_sitl
```

Airframes `4070_gz_tiltrotor_t1` (GPS and barometer) and `4071_gz_tiltrotor_t1_mocap` (external position). The
flights of the paper are run with `scripts/sitl.sh` and `scripts/trc_flight.py`; `scripts/campaign.sh` runs a full
campaign. The host simulator is built with `sim_host/build.sh` and checked with `sim_host/verify.sh`.

## Flight hardware

The module also builds for flight controllers. For a Pixhawk 6X:

```bash
make px4_fmu-v6x_tiltrotor
```

The target `boards/px4/fmu-v6x/tiltrotor.px4board` adds the controller and, to fit the flash, drops modules this
vehicle does not use (camera and gimbal support, OSD, autotuners, DDS client). The controller has been validated in
software-in-the-loop only; it has not been flown on a real vehicle. A flight test also needs:

- **Tilt measurement.** The module reads the angle and rate of the four tilt joints from the uORB topic
  `tiltrotor_joints`, which in simulation comes from the Gazebo bridge. On hardware it must be published from encoders
  or servos with position feedback.
- **Airframe.** The airframes here are for SITL (`init.d-posix`). A hardware airframe must map the four motors, the
  four tilt servos and the control surfaces to the outputs, and set the `TRC_*` parameters and the model of the actual
  vehicle (mass, inertia, wing, rotor arm, servo dynamics), identified as in `scripts/`.
- **Sensors.** External position (motion capture) as in the paper, or GPS and barometer with larger errors (Table III
  of the paper), and a pitot tube for the wind estimate.
- **Lateral-directional axes.** The lateral stabilizer is a minimal support function, not part of the paper.

## Conventions

Paper frame in the core: x forward, z up, pitch nose up positive, tilt from the body vertical toward the nose. PX4 is
NED/FRD and the conversion is done only in the module wrapper. SI units, radians in code.

## License

BSD 3-Clause (`LICENSE`). The files under `px4/` modify PX4 and its Gazebo models, which remain under their own
licenses.

## Citation

If you use this code, please cite the paper:

```bibtex
@unpublished{Flores2026tiltrotor,
  author = {Gerardo Flores and Mahmoud T. Khasawneh},
  title  = {Robust Thrust-Vectoring Control of Tilt-Rotor {VTOL} Vehicles Across Hover, Transition, and Cruise},
  note   = {Submitted to IEEE Transactions on Aerospace and Electronic Systems},
  year   = {2026},
  url    = {https://github.com/gfloresc/tiltrotor-transition}
}
```
