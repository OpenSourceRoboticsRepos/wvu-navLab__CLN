# CLAUDE.md

## What this is

CLN (WVU NavLab), code for Kilic et al., "Improved Planetary Rover Inertial Navigation and Wheel
Odometry Performance through Periodic Use of Zero-Type Constraints", IROS 2019
(DOI 10.1109/IROS40897.2019.8967634, arXiv:1906.08849).

It is a 15-state error-state EKF (attitude, velocity, position LLH, accel bias, gyro bias) for a
skid-steer rover: INS mechanization in the local navigation frame aided by wheel-odometry
(rear-wheel speed + heading rate, integrated between odometry epochs), non-holonomic constraints
(zero lateral/vertical body velocity), zero-type pseudo-measurements during periodic stops
(ZUPT + ZARU) and optional backward smoothing (RTS-like) between stops.

Two implementations:

- `PostProcess_Matlab/` -- the authors' post-processing scripts (the paper's results). Entry
  `MAINRun.m` -> `odom.m` (wheel speeds), `LongRunInit.m` (initial state/covariance and the
  update switches `odomUpdate`, `zeroUpdate`, `nonHolo`, `backProp`, `gpsResults`,
  `contactAngle`), `dema.m` (double-EMA IMU filter), main loop (`AttUpdate`, `VelUpdate`,
  `PosUpdate`, `insErrorStateModel_LNF`, `getQins`, `odomUpt`, `nonHolonomic`, `zeroUpd`,
  `smoothback`), then `figureGeneration.m` (median/STD/max horizontal error and RMSE vs. the RTK
  GPS reference) and `figGen.m` (plots). Data: `LongRunData.mat` (Husky rover, ~425 s, 250 Hz
  ADIS16495 IMU, 10 Hz odometry/wheel joints, RTK-GPS resampled at odometry epochs, 42 stops,
  i.e. the paper's "Rough-Terrain" scenario, Table III).
  The README says tag `v1.0` was used for the IROS figures (differs from master in the initial
  biases, no `dema` IMU filtering, and no wheel/terrain contact-angle estimation).
- `core_navigation/` (ROS 1 catkin package `core_nav`, node `core_nav_node`) -- an online C++
  port (work in progress). Subscribes `/imu/dataAdis` (sensor_msgs/Imu),
  `/husky_velocity_controller/odom` (nav_msgs/Odometry), `/joint_states`; publishes
  `position`, `velocity`, `attitude`, `enu` (geometry_msgs/PointStamped) under
  `/core_nav/core_nav/`. In this version it propagates the INS and applies non-holonomic and
  ZUPT/ZARU updates (stop detection: odom linear.x < 0.004); `CoreNav::Update` (wheel odometry)
  is implemented but never called. Config: `config/parameters.yaml`, `config/init_params.yaml`,
  launch `launch/test_online.launch`.
- `geometry_utils/`, `parameter_utils/` -- helper catkin packages (Berkeley-style headers).
- `core_navigation_demos/` -- only documentation images.

No rosbags are published; the only data is `PostProcess_Matlab/LongRunData.mat`.

## Build / run (native)

```
mkdir -p ws/src && ln -s $PWD/{core_navigation,geometry_utils,parameter_utils} ws/src/
cd ws && catkin build -j3 && source devel/setup.bash
roslaunch core_nav test_online.launch
```
MATLAB: `cd PostProcess_Matlab; MAINRun` (needs a MATLAB that loads the `table` object
`gpsECEF` in the .mat; Octave cannot, see below).

## Docker (replication)

`Dockerfile` (ROS Melodic, Ubuntu 18.04, Octave 4.2, catkin build of the three packages, upstream
`v1.0` tag cloned to `/opt/cln_v1.0`). Helpers in `docker/`:

- `docker/run_demo.bash` (default CMD): copies `PostProcess_Matlab` to `/tmp/cln_<case>`,
  overrides the update switches at the end of `LongRunInit.m` for each case of `CLN_CASES`
  (letters as in the paper: O odometry, Z zero-type, N non-holonomic, B backward smoothing; INS
  always on), replaces the `gpsECEF` (MATLAB table, unreadable by Octave) initial ECEF position
  by `llh2xyz(llhGPS(:,1))`, replaces `figGen.m` by `docker/figGen_osrr.m` (writes metrics
  `/out/<case>.txt` and a ground-track PNG), preallocates the per-epoch arrays (Octave is
  quadratic on MATLAB-style array growth), runs up to 3 cases in parallel, prints the results
  next to the paper's Table III and `[demo] RESULT: PASS|FAIL`. Default source is the v1.0 tag
  (`CLN_SRC=/opt/cln_v1.0/PostProcess_Matlab`, reproduces Table III to within ~0.1 m);
  `CLN_SRC=/cln/PostProcess_Matlab` runs master.
- `docker/run_ros_node.bash` + `docker/replay_longrun.py`: ROS master on port 11300+ROS_DOMAIN_ID,
  launches `core_nav_node`, replays LongRunData as IMU/odom/joint topics (original stamps,
  faster than real time) and compares `/core_nav/core_nav/enu` with GPS.

```
docker build --progress=plain -t osrr/wvu-navlab__cln:demo .
docker run --rm --cpus=3 -v $PWD/out:/out osrr/wvu-navlab__cln:demo
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=317 osrr/wvu-navlab__cln:demo /cln/docker/run_ros_node.bash
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/wvu-navlab__cln:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/wvu-navlab__cln:demo osrr/wvu-navlab__cln:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
