#!/usr/bin/env python
"""Replay LongRunData (exported by run_ros_node.bash to /tmp/longrun_v7.mat) into
core_nav_node and record its /core_nav/core_nav/enu output.

IMU -> /imu/dataAdis (sensor_msgs/Imu, raw Ax..Gz, original stamps)
odom twist lin_x/ang_z -> /husky_velocity_controller/odom (nav_msgs/Odometry)
wheel velocities -> /joint_states (order front_left, front_right, rear_left, rear_right)
The node uses header stamps for dt, so data are played faster than real time
(RATE x) while keeping the original stamps.
Note: the upstream node runs INS + non-holonomic + ZUPT/ZARU (when the odom
forward speed < 0.004 m/s); CoreNav::Update (wheel-odometry update) is never
called in this upstream version, so this corresponds to the paper's I+Z+N case.
"""
import sys, time, math
import numpy as np
import scipy.io
import rospy
from sensor_msgs.msg import Imu, JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PointStamped

RATE = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0
d = scipy.io.loadmat('/tmp/longrun_v7.mat', squeeze_me=True)
ti = d['tTimu'][0] + (d['tTimuAdis'] - d['tTimuAdis'][0]); to = d['tTodom']; tw = d['tTwheel']
A = np.vstack([d['Ax'], d['Ay'], d['Az'], d['Gx'], d['Gy'], d['Gz']]).T[:len(ti)]
enu_gps = d['ENUGPS']
out = []
def cb(m):
    out.append((m.header.stamp.to_sec(), m.point.x, m.point.y, m.point.z))

rospy.init_node('longrun_replay')
pi = rospy.Publisher('/imu/dataAdis', Imu, queue_size=1000)
po = rospy.Publisher('/husky_velocity_controller/odom', Odometry, queue_size=100)
pj = rospy.Publisher('/joint_states', JointState, queue_size=100)
rospy.Subscriber('/core_nav/core_nav/enu', PointStamped, cb, queue_size=100000)
time.sleep(3.0)
events = [(t, 0, k) for k, t in enumerate(ti)] + [(t, 1, k) for k, t in enumerate(to)] + \
         [(t, 2, k) for k, t in enumerate(tw)]
events.sort()
t0 = events[0][0]; w0 = time.time()
for n, (t, typ, k) in enumerate(events):
    if rospy.is_shutdown():
        break
    lag = (t - t0) / RATE - (time.time() - w0)
    if lag > 0:
        time.sleep(lag)
    st = rospy.Time.from_sec(t)
    if typ == 0:
        m = Imu(); m.header.stamp = st; m.header.frame_id = 'imu_link'
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = A[k, 0:3]
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = A[k, 3:6]
        pi.publish(m)
    elif typ == 1:
        m = Odometry(); m.header.stamp = st
        m.twist.twist.linear.x = d['lin_x'][k]; m.twist.twist.angular.z = d['ang_z'][k]
        m.pose.pose.orientation.w = 1.0
        po.publish(m)
    else:
        m = JointState(); m.header.stamp = st
        m.name = ['front_left_wheel', 'front_right_wheel', 'rear_left_wheel', 'rear_right_wheel']
        m.velocity = [d['frontLeftVel'][k], d['frontRightVel'][k], d['rearLeftVel'][k], d['rearRightVel'][k]]
        pj.publish(m)
    if n % 20000 == 0:
        print('[ros] replayed %d/%d messages, enu outputs %d' % (n, len(events), len(out))); sys.stdout.flush()
time.sleep(3.0)
print('[ros] imu msgs %d, enu outputs received %d' % (len(ti), len(out)))
if len(out) < 0.5 * len(ti):
    print('[ros] RESULT: FAIL (too few outputs)'); sys.exit(1)
e = np.array(out)
fin = np.isfinite(e[:, 1:4]).all(axis=1)
print('[ros] finite outputs: %d/%d; final ENU %s' % (fin.sum(), len(e), np.round(e[-1, 1:4], 2)))
print('[ros] GPS final ENU %s' % np.round(enu_gps[:, -1], 2))
# horizontal error vs GPS at odometry epochs (GPS is resampled at odom epochs)
n = min(len(to), enu_gps.shape[1])
ex = np.interp(to[:n], e[:, 0], e[:, 1]); ey = np.interp(to[:n], e[:, 0], e[:, 2])
h = np.hypot(ex - enu_gps[0, :n], ey - enu_gps[1, :n])
print('[ros] ROS node (I+Z+N) horizontal error vs GPS: median %.2f m, std %.2f, max %.2f, final %.2f m'
      % (np.median(h), np.std(h, ddof=1), h.max(), h[-1]))
print('[ros] RESULT: PASS' if fin.all() else '[ros] RESULT: FAIL (non-finite)')
