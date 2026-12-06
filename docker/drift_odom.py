#!/usr/bin/env python3
"""Turn the Cow-and-Lady Vicon pose into a *drifting odometry* TF for voxgraph.

Ground truth T_W_B(t) comes from /kinect/vrpn_client/estimated_transform (Vicon).
Published odometry: T_O_B(t) = D(t) * T_W_B(t), with D(t) a world-frame drift that grows
linearly in time: translation (vx, vy, vz) * dt and yaw rotation wz * dt about the start
position (dt = t - t0). At t0 the odom frame coincides with the Vicon world frame, so voxgraph's
mission frame is directly comparable with Vicon. Both ground truth and drifting odometry are
written to CSV for the evaluation (eval_traj.py).
"""
import math, os, rospy, tf2_ros
import numpy as np
from geometry_msgs.msg import TransformStamped


def quat_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1 - 2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1 - 2*(x*x+y*y)]])


def R_to_quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w


class Drift:
    def __init__(self):
        self.v = np.array([rospy.get_param('~vx', 0.03), rospy.get_param('~vy', 0.02), rospy.get_param('~vz', 0.0)])
        self.wz = rospy.get_param('~wz', 0.002)
        self.odom_frame = rospy.get_param('~odom_frame', 'odom')
        self.base_frame = rospy.get_param('~base_frame', 'base_drift')
        out = rospy.get_param('~out_dir', '/data/out')
        os.makedirs(out, exist_ok=True)
        self.f_gt = open(os.path.join(out, 'traj_gt.csv'), 'w')
        self.f_od = open(os.path.join(out, 'traj_odom.csv'), 'w')
        for f in (self.f_gt, self.f_od):
            f.write('t,x,y,z,qx,qy,qz,qw\n')
        self.t0 = None; self.p0 = None
        self.br = tf2_ros.TransformBroadcaster()
        rospy.Subscriber(rospy.get_param('~gt_topic', '/kinect/vrpn_client/estimated_transform'),
                         TransformStamped, self.cb, queue_size=1000)
        rospy.on_shutdown(self.close)

    def close(self):
        self.f_gt.close(); self.f_od.close()

    def cb(self, m):
        t = m.header.stamp.to_sec()
        p = np.array([m.transform.translation.x, m.transform.translation.y, m.transform.translation.z])
        q = (m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w)
        if self.t0 is None:
            self.t0, self.p0 = t, p.copy()
        dt = t - self.t0
        a = self.wz * dt
        Rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
        p_o = self.p0 + Rz.dot(p - self.p0) + self.v * dt
        R_o = Rz.dot(quat_to_R(q))
        q_o = R_to_quat(R_o)
        o = TransformStamped()
        o.header.stamp = m.header.stamp
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.transform.translation.x, o.transform.translation.y, o.transform.translation.z = p_o
        (o.transform.rotation.x, o.transform.rotation.y, o.transform.rotation.z, o.transform.rotation.w) = q_o
        self.br.sendTransform(o)
        self.f_gt.write('%.6f,%f,%f,%f,%f,%f,%f,%f\n' % ((t,) + tuple(p) + q))
        self.f_od.write('%.6f,%f,%f,%f,%f,%f,%f,%f\n' % ((t,) + tuple(p_o) + q_o))


if __name__ == '__main__':
    rospy.init_node('drift_odom')
    Drift()
    rospy.spin()
