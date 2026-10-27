# Robust thrust-vectoring control of tilt-rotor VTOL vehicles

Code, results, and paper sources of *Robust Thrust-Vectoring Control of Tilt-Rotor VTOL Vehicles Across Hover,
Transition, and Cruise* (G. Flores and M. T. Khasawneh, RAPTOR Lab, Texas A&M International University).

The controller covers hover, transition, and cruise of a quad tilt-rotor without switching: the translational loop
computes the specific force, a thrust-vector allocation realizes it with the tilt on a conversion schedule, a composite
adaptive law estimates the lift coefficients, and generalized super-twisting loops close the pitch and the tilt. It runs
as a PX4 module at 1 kHz and is validated in software-in-the-loop with Gazebo Harmonic.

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

## Conventions

Paper frame in the core: x forward, z up, pitch nose up positive, tilt from the body vertical toward the nose. PX4 is
NED/FRD and the conversion is done only in the module wrapper. SI units, radians in code.
