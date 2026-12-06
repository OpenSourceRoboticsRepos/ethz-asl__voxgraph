#!/usr/bin/env python3
"""Position ATE of the drifting odometry and of voxgraph's optimized trajectory vs Vicon.

Usage: eval_traj.py <out_dir>   (reads traj_gt.csv, traj_odom.csv, pose_history.bag)
As in the paper (rpg_trajectory_evaluation, align_type posyaw), the RMSE is over positions only;
reported both without alignment (frames coincide at t0 by construction) and after a 4-DoF
(translation + yaw) least-squares alignment.
"""
import sys, os, math
import numpy as np
import rosbag

out = sys.argv[1]
def load(p):
    return np.loadtxt(os.path.join(out, p), delimiter=',', skiprows=1, ndmin=2)
gt, od = load('traj_gt.csv'), load('traj_odom.csv')
vg = []
with rosbag.Bag(os.path.join(out, 'pose_history.bag')) as b:
    for _, m, _ in b.read_messages():
        vg.append([m.header.stamp.to_sec(), m.pose.position.x, m.pose.position.y, m.pose.position.z])
vg = np.array(sorted(vg))
t = vg[:, 0]
t = t[(t >= gt[0, 0]) & (t <= gt[-1, 0])]
interp = lambda A: np.stack([np.interp(t, A[:, 0], A[:, i]) for i in (1, 2, 3)], 1)
P_gt, P_od = interp(gt), interp(od)
P_vg = np.stack([np.interp(t, vg[:, 0], vg[:, i]) for i in (1, 2, 3)], 1)

def align_posyaw(P, Q):
    """Find yaw R and t minimizing |R P + t - Q| (rpg 'posyaw')."""
    mp, mq = P.mean(0), Q.mean(0)
    A, B = P - mp, Q - mq
    H = A[:, :2].T.dot(B[:, :2])
    yaw = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    R = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    return (R.dot(P.T)).T + (mq - R.dot(mp))

rmse = lambda P: float(np.sqrt(np.mean(np.sum((P - P_gt) ** 2, 1))))
fin = lambda P: float(np.linalg.norm(P[-1] - P_gt[-1]))
length = float(np.sum(np.linalg.norm(np.diff(P_gt, axis=0), axis=1)))
print('[eval] poses compared: %d over %.1f s, ground-truth path length %.2f m' % (len(t), t[-1] - t[0], length))
for name, P in (('drifting odometry', P_od), ('voxgraph', P_vg)):
    print('[eval] %-18s ATE RMSE raw %.3f m | posyaw-aligned %.3f m | final position error %.3f m'
          % (name, rmse(P), rmse(align_posyaw(P, P_gt)), fin(P)))
a, b = rmse(align_posyaw(P_od, P_gt)), rmse(align_posyaw(P_vg, P_gt))
print('[eval] ATE_ODOM=%.4f ATE_VOXGRAPH=%.4f REDUCTION=%s' % (a, b, '%.1f%%' % (100 * (1 - b / a)) if a > 0 else 'n/a'))
