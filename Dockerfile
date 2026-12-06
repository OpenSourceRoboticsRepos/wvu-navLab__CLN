# CLN (IROS 2019, Kilic et al.) -- INS + wheel odometry error-state EKF with
# non-holonomic and zero-type (zero-velocity / zero-angular-rate) updates.
#
# Image: ROS 1 Melodic (Ubuntu 18.04, era of the paper) with the three catkin
# packages built (core_nav, geometry_utils, parameter_utils) and GNU Octave for
# the authors' MATLAB post-processing (PostProcess_Matlab/, bundled rover log
# LongRunData.mat with RTK-GPS reference).
#
# Build:
#   docker build --progress=plain -t osrr/wvu-navlab__cln:demo .
#
# Default demo (headless, CPU only, self-terminating, ~15 min on 3 cores): runs
# the authors' filter (tag v1.0, which the README says produced the IROS
# figures; cloned into /opt/cln_v1.0 at build time) in GNU Octave on the bundled
# LongRunData.mat (= the paper's Rough-Terrain run) for six update combinations,
# with and without zero-type updates, prints median/STD/max horizontal error and
# RMS error vs RTK-GPS next to the paper's Table III, and "[demo] RESULT: PASS|FAIL".
#   docker run --rm --cpus=3 --name osrr_cln -v $PWD/out:/out osrr/wvu-navlab__cln:demo
#
# Choose combinations (I always on; O=odometry, Z=zero-type, N=non-holonomic,
# B=backward smoothing; all 12 rows of Table III are known), e.g.:
#   docker run --rm --cpus=3 -e CLN_CASES="ION IZNO" osrr/wvu-navlab__cln:demo
#
# Same comparison with the current master scripts of this repository:
#   docker run --rm --cpus=3 -e CLN_SRC=/cln/PostProcess_Matlab osrr/wvu-navlab__cln:demo
#
# ROS node smoke test (replays LongRunData.mat as /imu/dataAdis, odometry and
# /joint_states through the C++ core_nav_node; ROS master on port 11617):
#   docker run --rm --cpus=3 -e ROS_DOMAIN_ID=317 osrr/wvu-navlab__cln:demo /cln/docker/run_ros_node.bash

FROM ros:melodic-ros-base-bionic

ENV DEBIAN_FRONTEND=noninteractive

# The ROS apt signing key in old images expired (2025): refresh it.
RUN rm -f /etc/apt/sources.list.d/ros1-latest.list /usr/share/keyrings/ros1-latest-archive-keyring.gpg \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates gnupg \
    && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu bionic main" > /etc/apt/sources.list.d/ros1.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        build-essential git python-catkin-tools libeigen3-dev \
        ros-melodic-tf ros-melodic-tf2-ros ros-melodic-geometry-msgs ros-melodic-sensor-msgs \
        ros-melodic-nav-msgs ros-melodic-message-generation ros-melodic-message-runtime \
        ros-melodic-rosbag python-scipy python-numpy \
        octave gnuplot-nox ghostscript \
    && rm -rf /var/lib/apt/lists/*

COPY . /cln
# Authors' v1.0 tag (README: "To generate the same figures in the paper, use v.1.0")
RUN git clone -q https://github.com/wvu-navLab/CLN /opt/cln_v1.0 && cd /opt/cln_v1.0 && git checkout -q v1.0

# catkin workspace with the three packages (max 3 jobs)
RUN mkdir -p /ws/src && cd /ws/src \
    && ln -s /cln/core_navigation /cln/geometry_utils /cln/parameter_utils . \
    && . /opt/ros/melodic/setup.sh && cd /ws \
    && catkin config --extend /opt/ros/melodic -DCMAKE_BUILD_TYPE=Release \
    && catkin build -j3 --no-status

ENV CLN_SRC=/opt/cln_v1.0/PostProcess_Matlab \
    CLN_CASES="IO ION IZ IZN IZNO IZNBO" \
    ROS_MASTER_URI=http://localhost:11617
WORKDIR /cln
CMD ["/cln/docker/run_demo.bash"]
