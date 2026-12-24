#!/usr/bin/env python3
"""Flatness of the Voxblox mesh of the tank bottom (stand-in for Table IV: the CAD reference is not public).

Usage: evaluate_map.py <data dir> <run dir> <1|2>     (run dir with mesh.ply and turtlmap_trajectory.txt)

The mesh is moved to the motion-capture frame with the alignment of the trajectory. The vertices over the flat part of
the tank (x from 12 to 26 m, where the DVL altitude, the DVL position on the robot and motion capture give a level
bottom at z = -2.94 m, +-0.05 m) are compared with
  a) the horizontal plane at that height, and  b) the plane fitted to the vertices themselves (robust fit).
"""
import sys

import numpy as np

import evaluate

BOTTOM_Z = -2.94
X_RANGE = (12.0, 26.0)


def read_ply_vertices(path):
    with open(path, "rb") as handle:
        count, binary, props = 0, False, []
        element = ""
        for raw in iter(handle.readline, b"end_header\n"):
            words = raw.decode().split()
            if words[0] == "format":
                binary = words[1] != "ascii"
            elif words[0] == "element":
                element = words[1]
                if element == "vertex":
                    count = int(words[2])
            elif words[0] == "property" and element == "vertex":
                props.append((words[2], {"float": "<f4", "uchar": "u1", "double": "<f8"}[words[1]]))
        if binary:
            data = np.frombuffer(handle.read(count * np.dtype(props).itemsize), dtype=np.dtype(props))
            return np.column_stack([data["x"], data["y"], data["z"]]).astype(float)
        rows = [handle.readline().split()[:3] for _ in range(count)]
        return np.array(rows, dtype=float)


def main():
    data, run, log = sys.argv[1:4]
    truth = np.loadtxt("%s/log%s/stamped_groundtruth.txt" % (data, log))
    p_es, q_es, p_gt, q_gt = evaluate.load_pairs(run + "/turtlmap_trajectory.txt", truth)
    vertices = read_ply_vertices(run + "/mesh.ply")
    paper = {"1": 0.019, "2": 0.040}[log]
    for name, frames in (("first pose", 1), ("all poses", -1)):
        _, rot, trans = evaluate.align_utils.alignTrajectory(p_es, p_gt, q_es, q_gt, "se3", frames)
        points = vertices.dot(np.asarray(rot).T) + trans
        points = points[(points[:, 0] > X_RANGE[0]) & (points[:, 0] < X_RANGE[1])]
        level = np.abs(points[:, 2] - BOTTOM_Z)
        design = np.column_stack([points[:, :2], np.ones(len(points))])
        weight = np.ones(len(points))
        for _ in range(30):  # iteratively reweighted least squares (L1)
            fit = np.linalg.lstsq(design * weight[:, None], points[:, 2] * weight, rcond=None)[0]
            weight = 1 / np.sqrt(np.maximum(np.abs(points[:, 2] - design.dot(fit)), 1e-3))
        plane = np.abs(points[:, 2] - design.dot(fit)) / np.sqrt(1 + fit[0] ** 2 + fit[1] ** 2)
        print("[map] log %s, aligned on %-10s: %d of %d vertices; extent %.1f x %.1f m; mean distance to the level bottom "
              "%.3f m (median %.3f), to the fitted plane %.3f m (median %.3f; slope %.2f deg); paper %.3f m (CAD reference)"
              % (log, name, len(points), len(vertices), np.ptp(points[:, 0]), np.ptp(points[:, 1]), level.mean(),
                 np.median(level), plane.mean(), np.median(plane),
                 np.degrees(np.arctan(np.hypot(fit[0], fit[1]))), paper))


if __name__ == "__main__":
    main()
