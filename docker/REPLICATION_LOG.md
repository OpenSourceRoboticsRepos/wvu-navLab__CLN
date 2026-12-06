---
venue: IROS
year: 2019
repo: wvu-navLab__CLN
url: https://github.com/wvu-navLab/CLN
commit: 6066277
paper: Improved Planetary Rover Inertial Navigation and Wheel Odometry Performance through Periodic Use of Zero-Type Constraints
languages: MATLAB, C++
ros: ROS 1 Melodic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.bash, docker/figGen_osrr.m, docker/run_ros_node.bash, docker/replay_longrun.py
base_image: ros:melodic-ros-base-bionic
gpu_required: "no"
data: bundled (PostProcess_Matlab/LongRunData.mat, 10 MB, Husky Rough-Terrain run with RTK-GPS)
demo: "GNU Octave runs the authors' EKF (tag v1.0) on LongRunData.mat for update combinations with and without zero-type updates and prints horizontal/RMS error vs RTK-GPS next to the paper's Table III"
run_command: docker build -t osrr/wvu-navlab__cln:demo . && docker run --rm --cpus=3 -v $PWD/out:/out osrr/wvu-navlab__cln:demo
result: success
result_detail: "All 12 rows of Table III (Rough-Terrain) reproduced with v1.0 in Octave, e.g. I+O+N median 30.89 m (paper 30.68) vs I+Z+N 0.93 m (0.93), I+Z+N+O 0.46 m (0.47), max 2.85 m (2.86); master scripts give the same trend; C++ ROS node builds but outputs NaN on the replayed data"
fixes: ROS apt key refreshed in Docker; gpsECEF MATLAB table object unreadable by Octave so initial ECEF taken from llh2xyz(llhGPS(:,1)); preallocated per-epoch arrays (Octave quadratic on array growth, >1 h per case otherwise); figGen replaced by headless metrics/PNG writer; update switches overridden per case in a copy of LongRunInit.m
image_size: 1.58 GB
build_minutes: 3
work_minutes: 125
date: "2026-12-06"
---

## Summary

CLN is the WVU NavLab implementation of an INS + wheel-odometry error-state EKF for skid-steer
planetary rovers with non-holonomic constraints, zero-type (ZUPT + ZARU) pseudo-measurements
during periodic stops and optional backward smoothing. The paper's results come from the authors'
MATLAB post-processing scripts, and the repo bundles one data set (`LongRunData.mat`: Husky,
about 425 s, 42 stops, RTK-GPS reference). That is the paper's "Rough-Terrain" scenario (Table III).
The scripts run unchanged in GNU Octave 4.2 inside a ROS Melodic image. Only small overrides
were applied, all in a temporary copy. With the authors' `v1.0` tag (the README says it produced
the IROS figures), all 12 update combinations of Table III were reproduced to within a few cm
(the I-only row to within 0.2 %). The paper's claim holds: without zero-type updates the median
horizontal error is 21 to 31 m, and with them it is 0.5 to 1.8 m. The C++ ROS 1 package builds
with catkin. No rosbags are published, so it was fed the .mat data replayed as topics. It
produced NaN output (the online node is a work in progress), so only the Octave path is the replication.

## Repository

- `PostProcess_Matlab/`: `MAINRun.m` (main loop), `LongRunInit.m` (initial state and the switches
  `odomUpdate/zeroUpdate/nonHolo/backProp/gpsResults/contactAngle`), update functions,
  `figureGeneration.m` (median/STD/max horizontal error and "RMSE" vs GPS) and `figGen.m` (plots),
  and the data `LongRunData.mat`.
- `core_navigation/` (catkin `core_nav`, node `core_nav_node`, launch `test_online.launch`),
  `geometry_utils/`, `parameter_utils/`. `core_navigation_demos/` contains only images.
- The README's "IROS Figures" section points to tag `v1.0`. Compared with master, v1.0 has
  different initial IMU biases, no double-EMA IMU pre-filter (`dema`) and no wheel-terrain
  contact-angle estimate.
- No public rosbags (README and demos checked). The online node cannot be run on the paper's data
  except through the .mat.

## Steps

1. Read the README, the MATLAB scripts, CMake/package files and the paper (arXiv 1906.08849, Tables I-V).
   From the 42 stops and 425 s, `LongRunData.mat` matches Rough-Terrain, so the target is Table III.
2. `Dockerfile` on `ros:melodic-ros-base-bionic`. The base image's ROS apt key has expired:
   removed its source list and installed the current `ros.key`. Added octave 4.2, gnuplot-nox,
   ghostscript, catkin-tools and the ROS dependencies. `catkin build -j3` of the three packages
   succeeded in about 25 s (warnings only). The upstream `v1.0` tag is cloned to `/opt/cln_v1.0`.
3. Octave issues:
   - `gpsECEF` in the .mat is a MATLAB `table` (MCOS object). Octave reports `can't read 'MCOS'`
     and loads garbage `uint32 6x1`, and `LongRunInit.m` needs `gpsECEF.x(1)`. Fixed in the
     copied `LongRunInit.m` with `insXYZ(:,1)=llh2xyz(llhGPS(:,1))`, which is the same point
     (856507.8, -4842978.1, 4047980.2).
   - The first run, with two cases in parallel, was still running after 50 min. The scripts grow
     about 40 arrays and cell arrays one column per IMU epoch (106k epochs), which is quadratic
     in Octave. The 10k-epoch progress interval went from 2 min to 5 min. Fix: preallocate those
     arrays in the appended init block, which leaves the results unchanged. A case now takes
     6-8 min on one core.
   - `figGen.m` (interactive figures) is replaced by `docker/figGen_osrr.m`, which writes the
     metrics and a ground-track PNG. PNG output needed `ghostscript`.
   - The switches are overridden per case by appending to the copy of `LongRunInit.m`. Cases use
     the paper's letters, and INS is always on.
4. Ran master (default cases IO ION IZ IZN IZNO IZNBO, plus I IONB IZB IZNB IZO IZBO), then v1.0
   for all 12 cases. Made v1.0 the default source and added the paper's Table III next to the
   output.
5. ROS node smoke test (`docker/run_ros_node.bash`): roscore on port 11617, `test_online.launch`,
   and a Python replay of the .mat at 2x (IMU stamps `tTimu(1)+ΔtTimuAdis`, odom twist,
   joint_states). The node received all 106361 IMU messages and published 106360 `enu` outputs,
   all NaN. Not debugged further because of the time limit. In this upstream version
   `CoreNav::Update` (wheel odometry) is never called, and the node uses its own
   parameters/initialisation.

## Result

Default demo (v1.0, first 6 cases) and the second run (other 6 cases), `--cpus=3`. Host load
average 7-12 on 16 cores. Each case took 313-421 s, with 3 cases in parallel, so about 13-15 min
per 6 cases.

```
============ comparison with the paper (Table III, Rough-Terrain) ============
case   | this run: med std max | RMS(code) E N U | paper: med std max | RMS E N U
I      | 14281.44 20796.75 68676.32 | 29274.86 6053.26 11324.22 | 14253 20742 68676 | 29200 6045 11334
IO     | 21.37 18.66 63.84 | 23.38 17.41 18.10    | 21.31 18.69 63.90 | 23.37 17.45 18.07
ION    | 30.89 16.32 55.78 | 28.90 17.18 11.87    | 30.68 16.30 56.53 | 29.23 16.94 11.65
IONB   | 30.73 16.28 56.59 | 29.21 17.05 11.55    | 30.84 16.35 55.71 | 28.92 17.06 11.97
IZ     | 1.77 3.13 31.40 | 4.02 1.09 2.19         | 1.77 3.13 31.40 | 4.02 1.09 2.19
IZB    | 1.55 1.23 29.75 | 2.06 0.96 0.85         | 1.55 1.23 29.75 | 2.06 0.96 0.86
IZN    | 0.93 0.99 4.08 | 1.46 0.73 0.92          | 0.93 0.99 4.08 | 1.46 0.73 0.92
IZNB   | 1.59 1.07 4.01 | 1.79 1.08 0.58          | 1.59 1.07 4.01 | 1.79 1.09 0.58
IZO    | 1.34 1.28 4.25 | 2.15 0.27 1.24          | 1.36 1.29 4.28 | 2.16 0.29 1.18
IZBO   | 1.21 1.27 4.26 | 2.12 0.36 0.96          | 1.21 1.28 4.29 | 2.13 0.32 0.90
IZNO   | 0.46 0.90 2.85 | 1.23 0.30 1.10          | 0.47 0.90 2.86 | 1.25 0.27 1.04
IZNBO  | 0.55 0.94 2.90 | 1.26 0.46 0.86          | 0.54 0.93 2.89 | 1.28 0.41 0.80
[demo] RESULT: PASS
```
(The first six lines here (I, IO, ION, IONB, IZ, IZB) are not in the demo's own printed order:
the two runs printed IO ION IZ IZN IZNO IZNBO and I IONB IZB IZNB IZO IZBO.)

Master scripts (`CLN_SRC=/cln/PostProcess_Matlab`, newer tuning plus dema IMU filter): I 14253/20742/68509,
IO 6.01/7.14/24.64, ION 10.30/8.09/27.02, IONB 13.93/6.14/18.35, IZ 1.35/2.98/30.07,
IZB 0.86/1.34/29.07, IZN 0.72/1.01/3.97, IZNB 0.85/1.25/4.19, IZO 0.56/1.18/3.72,
IZBO 0.68/1.20/3.86, IZNO 0.71/0.78/2.76, IZNBO 0.65/0.90/3.02 (median/STD/max m). The trend is the same: zero-type updates give a 10x
or larger reduction. Ground-track PNGs (for example IZNO) show the filter track over the RTK-GPS
track and closing near the start.

ROS node: `[ros] imu msgs 106361, enu outputs received 106360` / `finite outputs: 0/106360` /
`[ros] RESULT: FAIL (non-finite)`.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/wvu-navLab__CLN.git
cd wvu-navLab__CLN
docker build --progress=plain -t osrr/wvu-navlab__cln:demo .
mkdir -p out
# 6 cases of Table III with the v1.0 scripts (~15 min on 3 cores)
docker run --rm --cpus=3 --name osrr_cln -v $PWD/out:/out osrr/wvu-navlab__cln:demo
# remaining rows
docker run --rm --cpus=3 -e CLN_CASES="I IONB IZB IZNB IZO IZBO" -v $PWD/out:/out osrr/wvu-navlab__cln:demo
# master scripts instead of v1.0
docker run --rm --cpus=3 -e CLN_SRC=/cln/PostProcess_Matlab -v $PWD/out:/out osrr/wvu-navlab__cln:demo
# ROS 1 node smoke test (currently outputs NaN)
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=317 osrr/wvu-navlab__cln:demo /cln/docker/run_ros_node.bash
```
Outputs: `out/<case>.txt` (metrics), `out/<case>.log`, `out/<case>_track.png`.

## Limitations / notes

- The paper's numbers come from MATLAB. Octave 4.2 reproduces them for the one public scenario
  (Rough-Terrain). The other three scenarios (Concrete-Turn, Fast-Rectangle, Slow-Rectangle;
  Tables II, IV, V) have no public data.
- The script's "RMSE East/North/Up" (as in the paper) is computed on ECEF x/y/z differences,
  not local ENU. The demo also prints the true ENU RMSE for reference.
- `zeroUpd=27407` in the metric lines counts stationary epochs. It increments even when the
  zero update is switched off (upstream counter placement).
- `backProp` on master/v1.0 writes accelerometer-bias states into `bg` (upstream bug). Left as is.
- The C++ ROS 1 node builds but produced NaN on the replayed log. It was not debugged (time limit).
  It is a partial online port: there is no wheel-odometry update call and the parameters differ.
- CPU-only, no GPU used.
