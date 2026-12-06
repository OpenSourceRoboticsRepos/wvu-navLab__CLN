#!/bin/bash
# ROS 1 smoke test: run core_nav_node (C++) on LongRunData.mat replayed as ROS topics.
set -e
source /opt/ros/melodic/setup.bash
source /ws/devel/setup.bash
PORT=$((11300 + ${ROS_DOMAIN_ID:-317}))
export ROS_MASTER_URI=http://localhost:$PORT ROS_HOSTNAME=localhost
# export the arrays to a plain v7 .mat readable by scipy (gpsECEF is a MATLAB table: skipped)
octave-cli -q --eval "warning('off','all'); load /cln/PostProcess_Matlab/LongRunData.mat; tTwheel=double(timeSecWheel)+double(timeNsecWheel)*1e-9; save('-v7','/tmp/longrun_v7.mat','tTimuAdis','tTimu','tTodom','tTwheel','Ax','Ay','Az','Gx','Gy','Gz','lin_x','ang_z','frontLeftVel','frontRightVel','rearLeftVel','rearRightVel','ENUGPS');" 2>/dev/null
roscore -p $PORT > /tmp/roscore.log 2>&1 &
sleep 4
roslaunch -p $PORT core_nav test_online.launch > /tmp/core_nav.log 2>&1 &
sleep 4
python /cln/docker/replay_longrun.py ${REPLAY_RATE:-2.0}
rc=$?
grep -m3 -i "error\|fail" /tmp/core_nav.log || true
kill %2 %1 2>/dev/null; wait 2>/dev/null
exit $rc
