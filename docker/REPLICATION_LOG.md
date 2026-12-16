---
venue: IROS
year: 2026
repo: nct-tso-robotics__surgical-robot-testbed
url: https://github.com/nct-tso-robotics/surgical-robot-testbed
commit: 54c3b32
paper: An Open-Source Robotics Research Platform for Autonomous Laparoscopic Surgery
languages: Python, C++
ros: ROS 2 Jazzy (RoboStack via Pixi)
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/rcm_demo.py, docker/solver_check.py
base_image: ghcr.io/prefix-dev/pixi:0.86.0-noble
gpu_required: "no"
data: none
demo: "Hardware-free mock UR5e (ros2_control GenericSystem) + joint RCM controller: stream stamped delta tip-pose commands to 5 tip/roll goals and check tip error, roll and pivot-to-shaft distance; plus offline pyrcm_solvers JointSolver loop"
run_command: docker build --progress=plain -t osrr/nct-tso-robotics__surgical-robot-testbed:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=9 osrr/nct-tso-robotics__surgical-robot-testbed:demo
result: partial
result_detail: "Mock UR5e RCM control: 5/5 goals reached (tip error < 0.001 mm, roll 0.290/0.300 rad), max RCM deviation 0.025 mm over 1768 RobotState samples; offline JointSolver: tip error 0.016 mm, RCM deviation 0.006 mm; RESULT: PASS (real UR5e, endoscope, Sensorium recording and policy not exercised)"
fixes: none to upstream; pixi 0.86.0 image (0.87.0 tag not published); demo reads roll from relative_pivot_rpy.x (rpy order)
image_size: 5.9 GB
build_minutes: 4
work_minutes: 45
date: "2026-12-16"
---

## Summary

The repository is a Pixi-managed ROS 2 Jazzy workspace (RoboStack) for a
laparoscopic surgical robot testbed: a ROS-free C++ RCM solver core
(`rcm_solvers`, Eigen + KDL, pybind11 bindings), ros2_control controller and
broadcaster plugins, launchers (including a hardware-free mock UR5e), input
devices, and companion repos (Sensorium recording, endoscope capture, sockets)
pinned in `sources.repos`. The locked environment (`pixi.lock`) installed and
the whole workspace built cleanly in Docker on the first real attempt. The demo
runs the paper's core contribution, delta-command RCM control of the UR5e, on the
supported mock robot, closed-loop, and checks that the tip follows the
commands while the pivot stays on the shaft. It passes.

## Repository

- Commit 54c3b32 ("Prepare public Surgical Robot Testbed release"), no tests in the repo.
- Build: `tools/fetch_sources.sh` (vcstool), `pixi install --locked -e ros2`,
  `pixi run --locked -e ros2 build` (cmake core, then colcon with `--executor sequential`).
- Run tasks: `mock`, `robot` (physical UR5e), `camera` (Blackmagic capture),
  `record-ui` (Sensorium), `model` (policy RPC; needs live stereo + state).
- Lambda haptic device needs the proprietary Force Dimension SDK (skipped by default).

## Steps

1. Read README, `pixi.toml`, tools scripts, controller README, mock launch and
   message definitions. No Dockerfile upstream, no unit tests.
2. Wrote root `Dockerfile` on the official Pixi image, non-root user `testbed`,
   `TESTBED_BUILD_JOBS=3`, `MAKEFLAGS=-j3`, `CMAKE_BUILD_PARALLEL_LEVEL=3`
   (colcon is already sequential). Containers run with `--cpus=3` and
   `-e NVIDIA_VISIBLE_DEVICES=void`.
3. First build: `ghcr.io/prefix-dev/pixi:0.87.0-noble: not found` (latest
   GitHub release, image not published) -> 0.86.0-noble. Lock file v7 accepted.
4. Build: fetch sources 7 s (all 4 pinned revisions match), `pixi install
   --locked -e ros2` ~110 s, build ~83 s (`Summary: 10 packages finished`).
   Split the COPY steps so that edits under `docker/` do not invalidate the
   environment layer; added `.dockerignore` (.git, .pixi, build, install, logs).
5. Demo scripts: `docker/solver_check.py` runs the `pyrcm_solvers.JointSolver`
   in an offline kinematic loop (100 Hz integration, FK from the bindings);
   `docker/rcm_demo.py` drives the mock robot through `/robot1/set_tip_pose`
   with stamped, sequenced commands (10 Hz receding horizon, 0.5 s horizon,
   3 s per goal) and measures from `/robot1/robot_state` the tip error, the
   shaft roll and the distance from the fixed reference pivot to the shaft line
   (tool0 origin along tool0 z). `docker/run_demo.sh` runs both, shuts the
   launch down and prints the final result.
6. First run: tip and RCM fine, but roll checks failed because I read
   `relative_pivot_rpy.z`; the broadcaster stores `(roll, pitch, yaw)`, so roll is
   `.x`. Fixed the demo; second run PASS.

## Result

```
[demo] 1/2 offline check of the ROS-free rcm_solvers Python bindings
[solver] JointSolver offline: commanded [0.0, 10.0, -5.0] mm, tip error 0.016 mm, max RCM deviation 0.0062 mm
[solver] OK
[demo] 2/2 mock UR5e (ros2_control GenericSystem) + joint RCM controller, ROS_DOMAIN_ID=9
[demo] initial tip (base frame) = [0.5082, -0.1904, 0.7316], pivot = [0.3403, -0.1535, 0.8337]
[demo] goal 1: tip [10.0, 0.0, 0.0] mm, roll 0.00 rad -> tip error 0.000 mm, roll 0.000 rad (ok)
[demo] goal 2: tip [10.0, 10.0, 0.0] mm, roll 0.00 rad -> tip error 0.000 mm, roll 0.000 rad (ok)
[demo] goal 3: tip [0.0, 10.0, -10.0] mm, roll 0.00 rad -> tip error 0.000 mm, roll 0.000 rad (ok)
[demo] goal 4: tip [0.0, 0.0, 0.0] mm, roll 0.00 rad -> tip error 0.000 mm, roll -0.000 rad (ok)
[demo] goal 5: tip [0.0, 0.0, 0.0] mm, roll 0.30 rad -> tip error 0.000 mm, roll 0.290 rad (ok)
[demo] max RCM deviation over 1768 state samples: 0.0251 mm
[demo] mock RCM check: PASS
[spawner-4] ... Configured and activated all the parsed controllers list : ['joint_state_broadcaster', 'rcm_broadcaster', 'joint_rcm_controller']!
[demo] RESULT: PASS
```

At shutdown `pal_statistics` prints "context cannot be slept with because it's
invalid" from the controller manager; harmless (ROS context already shut down).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/nct-tso-robotics__surgical-robot-testbed.git
cd nct-tso-robotics__surgical-robot-testbed
docker build --progress=plain -t osrr/nct-tso-robotics__surgical-robot-testbed:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=9 osrr/nct-tso-robotics__surgical-robot-testbed:demo
# keep the CSV trace and launch log:
docker run --rm -e DEMO_OUTPUT_DIR=/out -v "$PWD/out:/out" osrr/nct-tso-robotics__surgical-robot-testbed:demo
```

(The host directory for `/out` must be writable by UID 1000 inside the image.)

## Limitations / notes

- Only the supported simulator path is exercised. The paper's physical
  experiments (UR5e robots, endoscope capture, Sensorium recordings, teleoperation
  devices, policy inference) need hardware or live stereo input and were not
  reproduced; there are no paper numbers to compare against.
- The mock robot integrates commanded joint velocities ideally, so sub-micrometre
  tip errors and the 0.025 mm RCM deviation reflect the solver, not real
  dynamics. Roll reached 0.290 of 0.300 rad within the 3 s window (jerk-limited profile).
- CPU-only; no GPU needed. Build parallelism capped at 3 jobs.

## Reviewer note (main session, 2026-12-16)
Downgraded from success to partial. Only the hardware-free path was exercised: the mock UR5e with RCM control (5/5 goals, max RCM deviation 0.025 mm) and the offline JointSolver check. The platform's physical experiments (real UR5e robots, endoscope capture, Sensorium recording, teleoperation devices, policy RPC) need hardware, and no paper numbers were compared.
