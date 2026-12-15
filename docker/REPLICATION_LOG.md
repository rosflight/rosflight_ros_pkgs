---
venue: IROS
year: 2020
repo: rosflight__rosflight
url: https://github.com/rosflight/rosflight
commit: 5ef2013
paper: "ROSflight: A Lean Open-Source Research Autopilot"
languages: C++, Python
ros: ROS 2 Jazzy (upstream also supports Humble and Lyrical)
upstream_docker: "Dockerfile broken (dev container, builds nothing; with the documented HOST_UID=$(id -u) != 1000 it fails: useradd: user 'ubuntu' already exists)"
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.bash, docker/demo/flight_test.py, docker/demo/sil_multirotor_headless.launch.py
base_image: ros:jazzy-ros-base
gpu_required: "no"
data: none (software-in-the-loop simulation; firmware submodule fetched at the pinned commit)
demo: headless multirotor SIL sim (ROSflight firmware SIL board + rosflight_io over UDP + standalone dynamics); load firmware params, calibrate IMU, arm via RC, offboard attitude/throttle command, check take-off
run_command: docker build -f docker/Dockerfile.demo -t osrr/rosflight__rosflight:demo . && docker run --rm --cpus=3 -e ROS_DOMAIN_ID=86 -e NVIDIA_VISIBLE_DEVICES=void osrr/rosflight__rosflight:demo
result: partial
result_detail: "SIL multirotor: firmware armed (error_code 0), offboard control active, climbed 14.6 m in 3 s at throttle 0.5, max tilt < 0.1 deg, drift < 0.05 m; 4/4 consecutive runs PASS"
fixes: fetch rosflight_firmware submodule (and its lib/eigen) at the pinned commit in the Dockerfile; headless launch without RViz; wait for all_params_received before loading params; load only changed params to avoid an upstream rosflight_io bug (uninitialised PARAM_SET for unchanged values drops the next param, e.g. PRIMARY_MIXER); run SIL from a writable dir (rosflight_memory)
image_size: 1.65 GB
build_minutes: 4
work_minutes: 110
date: "2026-12-15"
---

## Summary

ROSflight is the lean research autopilot from BYU (firmware on the flight controller + ROS stack on the companion
computer). The repository at HEAD (`5ef2013`, Sep 2026) is the ROS 2 stack (`rosflight_ros_pkgs`; "ROSflight 2.0"),
not the ROS 1 version that existed at IROS 2020. A headless Docker image (ROS 2 Jazzy, CPU only) builds
`rosflight_msgs`, `rosflight_compat`, `rosflight_io` and `rosflight_sim` with the firmware submodule, and runs a
closed-loop software-in-the-loop flight test of the actual firmware code: parameter load, IMU calibration, arming via
the simulated RC switch, hand-over to offboard control and take-off. It passes reproducibly (4/4 runs) after working
around a parameter-loading race and an upstream `rosflight_io` bug that made it fail about half the time.

## Repository

- Paper: the repository has no citation or paper reference (README, docs and CHANGELOG were checked). The IROS 2020
  paper is identified from the reference list of the follow-up paper "ROSflight 2.0: Lean ROS 2-Based Autopilot
  for Unmanned Aerial Vehicles" (arXiv 2510.00995, same group), reference [5]: J. Jackson, D. Koch, T. Henrichsen,
  and T. McLain, "ROSflight: A lean open-source research autopilot", in 2020 IEEE/RSJ International Conference on
  Intelligent Robots and Systems (IROS), 2020, pp. 1173-1179, DOI 10.1109/IROS45743.2020.9341653.
- Packages: `rosflight_io` (MAVLink bridge node, serial/UDP, param manager), `rosflight_sim` (SIL board running the
  firmware, standalone multirotor/fixed-wing dynamics, sensors, simulated RC), `rosflight_msgs`, `rosflight_compat`,
  `rosflight_gcs`, `rosflight_rqt_plugins`, `rosflight_pkgs`.
- `rosflight_firmware` is a git submodule (commit `089cc401`), empty in the checkout; it has a `lib/eigen` submodule.
- Upstream `docker/Dockerfile` + `compose.yaml`: dev container on `osrf/ros:lyrical-desktop` that only installs
  dependencies and expects the workspace to be bind-mounted.

## Steps

1. Read README, package CMake files and launch files; the sim CMake requires `rosflight_firmware/.git`.
2. Upstream Dockerfile, as documented (`HOST_UID=$(id -u)`, here 1003), with a workspace context
   `ws/src/rosflight_ros_pkgs`: apt + rosdep succeed (~15 min, packages.ros.org slow), then
   `useradd: user 'ubuntu' already exists` (Ubuntu 24.04+ base images already have `ubuntu` at UID 1000; the
   script only skips `useradd` when the UID exists). Retried with the default `HOST_UID=1000`: builds (7.5 GB,
   ~20 min, mostly a full `apt-get upgrade` of the lyrical desktop image); image removed afterwards.
   Even when it builds, the image compiles nothing and has no demo, so I wrote my own image.
3. `docker/Dockerfile.demo` on `ros:jazzy-ros-base` (the CI distros are humble/jazzy/lyrical): copy the repo,
   `git fetch --depth 1` the firmware at the submodule commit, then `git submodule update --init` (Eigen from
   gitlab), rosdep for the four needed packages, `colcon build --parallel-workers 3 --packages-up-to rosflight_sim
   rosflight_io` with `MAKEFLAGS=-j3` (1 min 10 s). Containers run with `--cpus=3`. Non-root `USER demo`.
4. `docker/demo/sil_multirotor_headless.launch.py`: the upstream `common_nodes_standalone.launch.py` (SIL manager,
   SIL board, sensors, rosflight_io over UDP, rc.py) + multirotor forces & moments + standalone dynamics, without
   RViz. `flight_test.py` follows the upstream tutorial (`multirotor_init_firmware.launch.py`, `toggle_arm`,
   `toggle_override`, `/command`).
5. First run: `AMENT_TRACE_SETUP_FILES: unbound variable` (removed `set -u` from the script).
6. Run 1: not armed, `error_code=129` (invalid mixer + invalid failsafe). `param_load_from_file` returned success but
   no parameter changed: rosflight_io silently skips parameters it has not received from the firmware yet. Fix: poll
   `all_params_received` before loading.
7. Run 2: params set, but still `Unable to arm: Invalid mixer`. Interactive debugging in a container showed the
   procedure works by hand; the demo then passed about 1 in 2 runs. Comparing the logs of passing and failing runs:
   in failing runs `RC_NUM_CHN`, `PRIMARY_MIXER` and `MOTOR_RESISTANCE` were never confirmed, each the entry right
   after a parameter whose value was already correct (`FIXED_WING`, `RC_F_AXIS`, `NUM_MOTORS`). Cause in
   `rosflight_io/src/mavrosflight`: `ParamManager::set_param_value` pushes the `mavlink_message_t` into the send
   queue even when `Param::requestSet` did not fill it in (value unchanged), so an uninitialised packet is sent, and
   the SIL firmware drops the next PARAM_SET. Retrying the full file does not help. Fix in the demo (no upstream
   edit): read the YAML, compare with `param_get`, write a temporary YAML holding only differing values, load it
   and repeat until nothing differs (one pass is enough in practice: 50 of 70 differ, then 0).
8. Also: the SIL board writes `rosflight_memory/mem.bin` in the current directory (`mkdir: Permission denied` in
   `/rosflight_ws` as non-root); `run_demo.bash` now runs from the output directory.
9. Default throttle lowered from 0.7 to 0.5 (0.7 climbs about 16 m/s). 4 consecutive runs of the final image: PASS.

## Result

```
[demo] rosflight_io received all firmware parameters
[demo] parameters: 50 of 70 differ from the firmware values
[demo] param_load_from_file (attempt 1): success=True
[demo] parameters: 0 of 70 differ from the firmware values
[demo] mixer valid: True
[demo] calibrate_imu: success=True
[demo] toggle_arm: Arm switch enabled!
[demo] status after arm: armed=True failsafe=False error_code=0 rc_override=0x3c3
[demo] toggle_override: Override switch disabled!
[demo] status with offboard command: armed=True offboard=True rc_override=0x0
[demo] climbing: throttle=0.5 for 3.0 s (start z=-1.904 m, NED)
[demo] disarmed: armed=False
[demo] truth: climbed 14.59 m in 3.0 s, max tilt 0.03 deg, horizontal drift 0.01 m, 1200 truth samples
[demo] trajectory written to /tmp/rosflight_demo_ZwhA43/truth_trajectory.csv
[demo] check armed: ok
[demo] check offboard: ok
[demo] check climbed > 1 m: ok
[demo] check max tilt < 10 deg: ok
[demo] RESULT: PASS
```

Runs 7-10: climbed 14.59 / 14.60 / 14.62 / 14.59 m, max tilt 0.03-0.09 deg, all PASS, about 40 s each.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/rosflight__rosflight.git
cd rosflight__rosflight
docker build -f docker/Dockerfile.demo -t osrr/rosflight__rosflight:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=86 osrr/rosflight__rosflight:demo
# keep the sim log and trajectory CSV:
mkdir -p <out> && chmod 777 <out>
docker run --rm -e DEMO_OUTPUT_DIR=/out -v <out>:/out osrr/rosflight__rosflight:demo
# options: -e DEMO_THROTTLE=0.5 -e DEMO_CLIMB_SECONDS=3 -e DEMO_TIMEOUT=180
```

(On a host whose default Docker runtime is `nvidia`, add `-e NVIDIA_VISIBLE_DEVICES=void`.)

## Limitations / notes

- The code is the current ROS 2 stack (ROSflight 2.0), not the 2020 ROS 1 code described in the IROS 2020 paper.
  The paper's hardware flight experiments (real flight controllers, multirotor and fixed-wing) cannot be
  reproduced here; the demo checks the paper's central software claims instead: the same firmware code running in
  SIL, the rosflight_io MAVLink bridge, the RC/arming/offboard state machine, and the estimator and attitude
  controller keeping the vehicle level during take-off. No quantitative comparison with the paper was possible.
- Only the multirotor standalone sim was run; fixed-wing, RViz, rqt plugins and the GCS packages are not built.
- Upstream bug worth reporting: `ParamManager::set_param_value` / `Param::requestSet` sends an uninitialised MAVLink
  message for unchanged values, which loses the next parameter during `param_load_from_file` (non-deterministic;
  about half the runs here). The upstream `multirotor_init_firmware.launch.py` flow is affected too.
- Upstream Dockerfile: fails with any `HOST_UID` other than 1000 on Ubuntu 24.04+ based images (`ubuntu` user
  already exists at UID 1000); with the default 1000 it builds.
- GPU not used; CPU-only (`--cpus=3`, `-j3`).

## Reviewer note (main session, 2026-12-15)
Downgraded success → partial. The SIL multirotor demo shows the software stack working (firmware SIL, rosflight_io, arm/RC/offboard state machine, estimator and controller holding level during take-off), but no number from the paper was compared, and HEAD is the ROS 2 "ROSflight 2.0" code rather than the ROS 1 code the 2020 paper describes. The paper's hardware flight results cannot be reproduced here. The paper's DOI is 10.1109/IROS45743.2020.9341653, from the IEEE Xplore export for IROS 2020 (export2026.11.26-14.30.58.csv), where the title and authors match.
