#!/usr/bin/env python3
"""ATE of the saved trajectories under other alignments than the one of evaluate.py. Information only, no PASS or FAIL.

Usage: compare_alignments.py <data dir> <output dir>      (after run_demo.sh, same folders)

Position and yaw: rotation about the vertical and translation, least squares over the positions. The estimate is in NED
(z down) and the ground truth has z up, so the estimate is turned by 180 deg about its x axis first.
The last column leaves out the ground truth of log 2 after 190 s (17 of 289 poses of TURTLMap). This was found by looking
at the results; the attitude of the IMU agrees with the motion capture there, so these poses are not known to be invalid.
"""
import os
import sys

import numpy as np

import evaluate

FLIP = np.diag([1.0, -1.0, -1.0])
END = {1: np.inf, 2: 190.0}


def errors(pairs, scale, rot, trans):
    p_es, q_es, p_gt, q_gt = pairs
    tf = evaluate.transformations
    pose = np.eye(4)
    pose[:3, :3] = rot
    q_al = np.array([tf.quaternion_from_matrix(pose.dot(tf.matrix_from_quaternion(q))) for q in q_es])
    e_trans, _, e_rot, _, _ = evaluate.compute_trajectory_errors.compute_absolute_error(
        scale * p_es.dot(np.asarray(rot).T) + trans, q_al, p_gt, q_gt)
    return "%6.3f %6.2f" % (evaluate.rmse(e_trans), evaluate.rmse(e_rot))


def position_yaw(pairs):
    source, target = pairs[0].dot(FLIP), pairs[2]
    cov = (target - target.mean(axis=0)).T.dot(source - source.mean(axis=0))
    yaw = np.arctan2(cov[1, 0] - cov[0, 1], cov[0, 0] + cov[1, 1])
    rot = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]]).dot(FLIP)
    return 1.0, rot, target.mean(axis=0) - rot.dot(pairs[0].mean(axis=0))


def main():
    data, out = sys.argv[1:3]
    print("ATE, RMSE in m and deg       |     paper     | first valid pose | SE(3), all poses | pos.+yaw, all poses "
          "| pos.+yaw, log 2 up to 190 s")
    for log in (1, 2):
        folder = os.path.join(out, "log%d" % log)
        if not os.path.isdir(folder):
            continue
        truth = np.loadtxt(os.path.join(data, "log%d" % log, "stamped_groundtruth.txt"))
        for run in sorted(os.listdir(folder)):
            for method, name in (("turtlmap", "turtlmap_trajectory.txt"), ("dvl_odometry", "dvl_odometry.txt")):
                path = os.path.join(folder, run, name)
                if not os.path.isfile(path):
                    continue
                pairs = evaluate.load_pairs(path, truth)
                early = evaluate.load_pairs(path, truth[truth[:, 0] < truth[0, 0] + END[log]])
                p_es, q_es, p_gt, q_gt = pairs
                cells = [errors(pairs, *evaluate.align_utils.alignTrajectory(p_es, p_gt, q_es, q_gt, "se3", n)) for n in (1, -1)]
                cells += [errors(pairs, *position_yaw(pairs)), errors(early, *position_yaw(early))]
                print("log %d %-6s %-12s | %5.2f %5.2f | " % ((log, run, method) + evaluate.PAPER[log][method]) + " | ".join(cells))


if __name__ == "__main__":
    main()
