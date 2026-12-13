# CLAUDE.md

## What this is

SKOOTR (EMBiR Lab, "SKOOTR: A Skating, Omni-Oriented, Tripedal Robot", ICRA 2025): hardware release of a
three-legged robot whose spherical body rolls on a ball; one leg at a time pushes ("skates") along the ground
while the other two slide passively. The repo holds the CAD, the Arduino firmware, two MATLAB scripts for the
leg inverse kinematics and a PyBullet simulation of the skating gait. No training, no datasets.

## Layout

- `CAD/` - printable/non-printable STL parts, `SKOOTR Assembly Guide.pdf`, `SKOOTR Bill of Materials.pdf`.
- `CODE/Arduino/SKOOTR_INIT`, `SKOOTR_MAIN` - firmware (Servo, MPU6050 DMP via I2Cdev, PID_v1); needs the robot.
- `CODE/Matlab/SKOOTR_calc_q0.m` - symbolic derivation (Symbolic Toolbox) of the hub angle q0 from the IMU
  yaw/pitch: `acos(sqrt(L0^2 sin^2(pitch) cos^2(yaw) + L0^2 sin^2(yaw)) / L0)`.
- `CODE/Matlab/SKOOTR_leg_visualizer.m` - planar 2-link IK (L0=126, d=97, L1=136, L2=248 mm) for a foot target
  (x, y) and hub yaw/pitch; plots the leg. The shipped inputs (x=220, y=-100, yaw=pitch=50) are outside the
  workspace (acosd argument -1.06 -> complex -> atan2 error, also in MATLAB).
- `CODE/SKOOTR Simulation/simulate.py` + `skootr.urdf` + STL meshes - PyBullet: ball joint (3 continuous
  joints) + 3 legs x 2 revolute joints; leg 1 follows a rectangular foot trajectory (x 100..200 mm,
  y -130..-110 mm, 0.2 mm/step) through the same IK (L2=253.6), legs 2/3 held at 20/80 deg. Opens a GUI and
  loops forever (`while 1`); must be run from its own directory; Python >= 3.10 (`match`).

## Docker (replication)

- `Dockerfile` (root): `debian:bookworm-slim`, Octave 7.3 + octave-symbolic 3.0.1 + python3-sympy, gnuplot-nox,
  ghostscript, fonts-freefont-otf (Octave's text renderer fails without them), venv `/opt/venv` with
  `numpy==1.26.4` + `pybullet==3.2.6`. `PYTHON=/usr/bin/python3` for the symbolic package. Non-root user.
- `docker/run_demo.sh` (CMD): runs both parts and a cross-check, prints `[demo] RESULT: PASS|FAIL`.
- `docker/sim_headless.py`: runs the unmodified `simulate.py` with `runpy`, redirecting `p.GUI` to `p.DIRECT`,
  stopping after `SKOOTR_STEPS` (6000 = 25 s) by raising from a wrapped `stepSimulation`, recording base pose
  and commanded joint ranges; then calls the script's own `IK()` for `SKOOTR_IK_INPUT`.
- `docker/octave/run_matlab_scripts.m`: runs the visualizer as shipped (reports the out-of-workspace error),
  then on a temp copy with the input block replaced by `SKOOTR_IK_INPUT` (prints q1/q2, saves
  `leg_visualizer.png` via gnuplot); runs `SKOOTR_calc_q0.m` on a temp copy where each matrix row's leading
  number is wrapped in `sym()` (Octave 7-9 fail on literals mixing all-double rows with sym rows:
  `map_value(): wrong type argument 'scalar'`) and evaluates q0 numerically.
- Env: `SKOOTR_STEPS` [6000], `SKOOTR_IK_INPUT` ["200 -130 40 20"], `SKOOTR_OUT` [temp dir].

```bash
docker build --progress=plain -t osrr/embirlab__skootr:demo .
docker run --rm --name osrr_skootr --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/embirlab__skootr:demo
```
