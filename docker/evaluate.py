#!/usr/bin/env python3
"""ATE of the saved trajectories against motion capture with the functions of rpg_trajectory_evaluation (the tool of
the paper) and the figures of Table II of the paper.

Usage: evaluate.py <data dir> <output dir>      with <output dir>/log<N>/run<M>/turtlmap_trajectory.txt

* turtlmap_node writes the quaternion as w x y z; the tool and stamped_groundtruth.txt use x y z w.
* Alignment: SE(3) on the first valid pose (Section IV-C of the paper); SE(3) on all poses is printed too.
* Valid pose: vertical body axis within 20 deg of the vertical. In log 2 the ground truth has frames with a flipped body.
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.environ.get("RPG_EVALUATION", "/opt/rpg_trajectory_evaluation/src/rpg_trajectory_evaluation"))
import align_utils  # noqa: E402
import associate_timestamps  # noqa: E402
import compute_trajectory_errors  # noqa: E402
import transformations  # noqa: E402

PAPER = {1: {"turtlmap": (0.18, 3.72), "dvl_odometry": (1.84, 7.52)},
         2: {"turtlmap": (0.26, 4.22), "dvl_odometry": (0.99, 6.52)}}
TOLERANCE = 1.5
MAX_TILT = 20.0


def rmse(values):
    return float(np.sqrt(np.mean(np.square(values))))


def load_pairs(estimate_file, truth, valid_only=True):
    """Associated (within 0.02 s, the default of the tool) positions and x y z w quaternions."""
    estimate = np.loadtxt(estimate_file)
    window = (truth[:, 0] > estimate[0, 0] - 1) & (truth[:, 0] < estimate[-1, 0] + 1)
    truth = truth[window]
    matches = np.array(associate_timestamps.associate(list(estimate[:, 0]), list(truth[:, 0]), 0.0, 0.02))
    est, ref = estimate[matches[:, 0]], truth[matches[:, 1]]
    if valid_only:
        x, y = ref[:, 4], ref[:, 5]
        tilt = np.degrees(np.arccos(np.clip(-(1 - 2 * (x * x + y * y)), -1, 1)))  # the body z axis points down
        est, ref = est[tilt <= MAX_TILT], ref[tilt <= MAX_TILT]
    return est[:, 1:4], est[:, [5, 6, 7, 4]], ref[:, 1:4], ref[:, 4:8]


def ate(pairs, aligned_frames):
    p_es, q_es, p_gt, q_gt = pairs
    scale, rot, trans = align_utils.alignTrajectory(p_es, p_gt, q_es, q_gt, "se3", aligned_frames)
    p_al = scale * p_es.dot(np.asarray(rot).T) + trans
    pose = np.eye(4)
    pose[:3, :3] = rot
    q_al = np.array([transformations.quaternion_from_matrix(pose.dot(transformations.matrix_from_quaternion(q)))
                     for q in q_es])
    e_trans, _, e_rot, _, _ = compute_trajectory_errors.compute_absolute_error(p_al, q_al, p_gt, q_gt)
    return rmse(e_trans), rmse(e_rot)


def main():
    data, out = sys.argv[1:3]
    ok, table = True, {}
    for log in (1, 2):
        folder = os.path.join(out, "log%d" % log)
        runs = sorted(os.listdir(folder)) if os.path.isdir(folder) else []
        if not runs:
            continue
        truth = np.loadtxt(os.path.join(data, "log%d" % log, "stamped_groundtruth.txt"))
        finished = [r for r in runs if os.path.isfile(os.path.join(folder, r, "turtlmap_trajectory.txt"))]
        if len(finished) < len(runs):
            print("[eval] log %d: %d of %d runs crashed" % (log, len(runs) - len(finished), len(runs)))
            ok = False
        if not finished:
            continue
        medians = {}
        for method in ("turtlmap", "dvl_odometry"):
            rows = []
            for run in finished:
                name = "turtlmap_trajectory.txt" if method == "turtlmap" else "dvl_odometry.txt"
                path = os.path.join(folder, run, name)
                pairs = load_pairs(path, truth)
                first, every = ate(pairs, 1), ate(pairs, -1)
                raw = ate(load_pairs(path, truth, valid_only=False), 1)
                rows.append(first)
                table["log%d/%s/%s" % (log, run, method)] = {
                    "poses": len(pairs[0]), "first_pose": first, "all_poses": every, "unfiltered_first_pose": raw}
                print("[eval] log %d %-5s %-12s n=%4d | first-pose alignment %.3f m %6.2f deg | all-pose alignment "
                      "%.3f m %6.2f deg | unfiltered truth %.3f m %6.2f deg"
                      % ((log, run, method, len(pairs[0])) + first + every + raw))
            medians[method] = np.median(np.array(rows), axis=0)
            print("[eval] log %d MEDIAN %-12s %.3f m %.2f deg (paper: %.2f m %.2f deg)"
                  % ((log, method) + tuple(medians[method]) + PAPER[log][method]))
        limit = [TOLERANCE * v for v in PAPER[log]["turtlmap"]]
        checks = [medians["turtlmap"][0] <= limit[0], medians["turtlmap"][1] <= limit[1],
                  medians["turtlmap"][0] < medians["dvl_odometry"][0]]
        print("[eval] log %d: ATEpos <= %.2f m: %s; ATErot <= %.2f deg: %s; better position than DVL odometry: %s"
              % (log, limit[0], checks[0], limit[1], checks[1], checks[2]))
        ok = ok and all(checks)
    with open(os.path.join(out, "ate.json"), "w") as handle:
        json.dump(table, handle, indent=1)
    ok = ok and bool(table)
    print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
