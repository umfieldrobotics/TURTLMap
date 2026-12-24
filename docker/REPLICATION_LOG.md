---
venue: IROS
year: 2024
repo: umfieldrobotics__TURTLMap
url: https://github.com/umfieldrobotics/TURTLMap
commit: fb6ee52
paper: "TURTLMap: Real-time Localization and Dense Mapping of Low-texture Underwater Environments with a Low-cost Unmanned Underwater Vehicle"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/fetch_data.sh, docker/run_demo.sh, docker/run_log.sh, docker/turtlmap_headless.launch, docker/record_dvl_odometry.py, docker/evaluate.py, docker/evaluate_map.py, docker/compare_alignments.py
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: "downloaded, the authors' two public logs with motion-capture ground truth (Google Drive): 1.1 GB for the localization, 7.7 GB with the point clouds"
demo: both logs in real time through the GTSAM localization (DVL, IMU, barometer), then ATE against motion capture with rpg_trajectory_evaluation; optional Voxblox map
run_command: "docker build -t turtlmap:demo . && bash docker/fetch_data.sh <data> && docker run --rm -v <data>:/data:ro -v <out>:/out turtlmap:demo"
result: partial
result_detail: "FAIL on the criterion set before the runs (alignment on the first valid MoCap pose, as in the paper's text; median of 3 runs): ATE 0.553 m / 7.65 deg (log 1, paper 0.18 / 3.72) and 0.855 m / 8.97 deg (log 2, paper 0.26 / 4.22). With SE(3) alignment on all poses: 0.201 m / 3.27 deg and 0.380 m / 5.66 deg; with position and yaw on all poses the DVL odometry of log 1 also agrees (1.85 m, paper 1.84); without the pseudo velocity 0.307 m and 0.481 m (paper 0.32 and 0.40). DVL odometry is 2.8 to 6 times worse in position. Both maps built in real time; median distance to a fitted plane 0.03 m (stand-in, CAD reference not public)"
fixes: "headless launch without RViz; -DEIGEN_INITIALIZE_MATRICES_BY_ZERO for an uninitialised sum in the DVL factor (optimized build aborted with 'Error is NaN' in 2 of 3 runs); playback stopped 1 s before the IMU data end (the node aborts afterwards); quaternion order of the saved trajectory changed to x y z w for the evaluation; packages.ros.org instead of snapshots.ros.org; dependencies pinned"
image_size: 4.9 GB
build_minutes: 16
work_minutes: 95
date: "2026-12-24"
---

## Summary

TURTLMap estimates the pose of a BlueROV2 with a GTSAM fixed-lag factor graph (DVL velocity, IMU, barometer) and feeds it by tf to
Voxblox, which fuses the ZED point clouds. The released code was built with its own instructions (GTSAM 4.2, pinned dependencies) and
run in real time on both public logs of the paper, at least three times each.

- The localization runs to the end of both logs and is much better than the DVL's own odometry.
- The pass criterion was written before the first run and uses the alignment that the paper describes (first valid motion-capture
  pose). It **fails** on both logs: 0.55 m and 0.86 m instead of 0.18 m and 0.26 m.
- With an alignment on all poses log 1 is close to the paper (0.20 m / 3.3 deg against 0.18 m / 3.7 deg) and so is the position error
  without pseudo velocity (0.31 m against 0.32 m). Log 2 stays above the paper (0.38 m / 5.7 deg against 0.26 m / 4.2 deg).
- Found afterwards: with position and yaw aligned on all poses, the DVL odometry of log 1 also agrees (1.85 m / 7.7 deg against
  1.84 m / 7.5 deg). Log 2 comes near the paper only without its last 17 poses, and we know no reason to leave them out.
- The maps show the beach, the flat bottom and the survey pattern of Fig. 8. The CAD reference of Table IV is not public.

The result is `partial`: the criterion failed, the UKF baseline is not in the repository, and Table IV could be checked with a stand-in only.

## Repository

ROS 1 package `turtlmap` (2,662 lines of C++): `turtlmap_node` with four sensor callbacks and a keyframe thread, configuration in
`param/br2config.yaml`, one launch file with bag player, RViz and Voxblox. No Docker files, no tests, no evaluation script.
Commit fb6ee52, branch main (the other branch is the web page). Issues 1-11 were read; 10 and 11 matter here (below).

Dependencies (`install/turtlmap_ros_https.rosinstall` gives branches only; commits of December 2026, pinned in the Dockerfile):

| package | commit | package | commit |
| --- | --- | --- | --- |
| umfieldrobotics/voxblox (turtlmap_changes) | 70539243 | ethz-asl/glog_catkin | 40a9edad |
| umfieldrobotics/bluerov_visualizer (turtlmap_release) | 05699be1 | ethz-asl/gflags_catkin | fc38fc52 |
| umfieldrobotics/dvl-a50-ros-driver (release) | e7ae7cc4 | ethz-asl/protobuf_catkin | 721a6cc1 |
| catkin/catkin_simple | 0e62848b | ethz-asl/minkindr | 564f1263 |
| ethz-asl/eigen_catkin | 3323b388 | ethz-asl/minkindr_ros | 5528b042 |
| ethz-asl/eigen_checks | 22a6247a | uzh-rpg/rpg_trajectory_evaluation | 8c8ceec5 |

GTSAM: tag 4.2, `GTSAM_TANGENT_PREINTEGRATION=OFF`, `GTSAM_USE_SYSTEM_EIGEN=ON`, march=native off. numpy_eigen, catkin_boost_python_buildtool
and catkin_grpc of the list are not needed by any built package and were left out.

## Steps

1. **Data.** File sizes were read before the download: log1 0.38 + 0.10 + 3.62 GB, log2 0.55 + 0.08 + 2.94 GB, ground truth 1.8 and 0.9 MB.
   All files came from the public links without a quota block.
2. **Pass criterion, written before the image was built and before any run** (text as written then):

   > Bags in real time, start offsets 20 s (log 1) and 15 s (log 2), unchanged config, at least 3 runs per log, metric of
   > rpg_trajectory_evaluation (RMSE, SE(3) alignment on the first valid MoCap pose, as in Section IV-C). PASS when the MEDIAN over the runs
   > has, for both logs: (a) ATEpos <= 1.5 x paper: 0.27 m (log 1), 0.39 m (log 2); (b) ATErot <= 1.5 x paper: 5.58 deg (log 1), 6.33 deg
   > (log 2); (c) ATEpos lower than that of the DVL odometry, evaluated in the same way. Secondary, not part of PASS: the ablation without
   > pseudo velocity has a higher ATEpos (Table III); mean distance map - flat bottom <= 0.04 m / 0.08 m (Table IV; a plane is a stand-in).
   >
   > Valid pose (added before any run of the authors' code): vertical body axis within 20 deg of the vertical, from the ground-truth file alone.

3. **Ground truth conventions** (question of the open issue 11), checked with the raw IMU and DVL data before the runs:
   - Columns are `stamp x y z qx qy qz qw`: with this order the vertical body axis is 165-180 deg from the z axis in log 1; as `qw qx qy qz`
     the tilt would go from 2 to 177 deg. `turtlmap_node` writes `qw qx qy qz` (`PosegraphBackendOnline.cpp:45`), so the order must be
     changed before the evaluation tool reads the file.
   - The body frame of the ground truth is the `base_link` of the saved trajectory: median rotation between them (IMU attitude, dead-reckoned
     DVL track aligned to the ground truth) 0.7 / 0.3 / 1.0 deg in log 1 and 0.8 / 0.9 / -0.6 deg in log 2.
   - Clock: with the raw IMU attitude (header stamps) and offsets from -0.3 to 0.3 s in steps of 0.05 s, the attitude of the ground truth
     fits best at 0 s in both logs (residual 2.8 and 5.1 deg; with the order `qw qx qy qz` 5.6 and 6.9 deg). This fit also puts the body
     axes within 3 deg of `base_link` and about 118 deg from the axes of the IMU. The origin of the body was not determined.
   - In log 2 some segments have a flipped attitude (50-180 deg off), also the very first one. This is why validity had to be defined;
     289 of 341 associated poses of log 2 are valid, all 1,058 of log 1.
4. **Build.** 15 min with 3 jobs; no error. Only the ROS package source had to be changed (snapshots.ros.org gives 403).
5. **First run (log 1, -O2 build): abort at the end.** `IndeterminantLinearSystemException ... Symbol: v296`, before the trajectory could be saved.
   The IMU bag ends 7 s (log 1) and 17 s (log 2) before `logN.bag`; the second keyframe without IMU data makes the system singular.
   The playback now stops 1 s before the last IMU message (331 s and 264 s of playback); the ground truth ends earlier in both logs.
6. **Second and third abort: "Error is NaN"** (`Posegraph.cpp:982`) at keyframe 31 (log 1) and 27 (log 2). The same check is discussed in issue 10,
   where the maintainers explain the failure by a rank-deficient system; the cause found here may be one of several.
   Cause here: `PreintegratedVelocityMeasurementsDvlOnly::predict()` sums into `gtsam::Point3 predicted_position;` (`VelocityIntegrationFactor.cpp:44`).
   In GTSAM 4.2 `Point3` is an Eigen vector and starts with whatever is in memory. In a direct test of the
   factor (-O2 build) evaluations of the same residual differed by about 0.23 m (true first component 0.14 m); with zero
   initialisation they are equal. The plain `catkin build` of the instructions
   (no build type, no optimization) happened to work in 6 of 6 runs, but its results vary (log 1: 0.190, 0.206, 0.221 m), while the build with
   `-DEIGEN_INITIALIZE_MATRICES_BY_ZERO` gives the same value every time (0.201 m). The image uses this flag; the source is not changed.
   The one-line change `gtsam::Point3 predicted_position(0, 0, 0);` in a scratch copy, built with -O2 and no other flag, does the same: 3 of 3 runs
   per log without abort, 0.201 m and 0.380 m (all poses), 0.553 m and 0.855 m (first valid pose).
7. **Main runs**: 3 per log with the final build, 3 per log with the plain build of the instructions, up to 10 runs at a time in one container
   of 3 CPUs, each with its own ROS master (load about 1 CPU). The default demo was run once more alone from the final image.
8. **Ablations** (Table III): `using_pseudo_dvl: false` in a copy of the configuration, 3 runs per log; constant uncertainty by a scratch copy of the
   source with 0.02 instead of `fom*4` (the paper does not give its constant), 1 run per log.
9. **Jacobian and weight of the DVL factor.** `DvlOnlyFactor::evaluateError` puts the derivatives with respect to the translation (-I and Ri^T Rj) in
   columns 0-2 (`VelocityIntegrationFactor.h:168-175`). In GTSAM the tangent vector of `Pose3` is rotation first, so they belong in columns 3-5, and
   columns 0-2 of the first pose hold the skew matrix of Ri^T (pj - pi); the numerical derivative confirms it (the bias Jacobian is right).
   With corrected Jacobians (and the one-line initialisation, -O2, 3 runs per log) the ATE is 0.211 m / 0.371 m instead of 0.201 m / 0.380 m (all poses).
   The covariance built from the DVL figure of merit is used: it is the noise model of `DvlOnlyFactor`. But a second factor between the same poses,
   a `BetweenFactor` with the same integrated DVL motion and constant sigmas (0.01 rad, 0.1 m; `Posegraph.cpp:621-628`), does not depend on it.
   Runs with other constants (1 per log, all poses, m):

   | value instead of `fom*4` | released Jacobian, log 1 / log 2 | corrected Jacobian, log 1 / log 2 |
   | --- | --- | --- |
   | `fom*4` (median 0.014) | 0.201 / 0.380 | 0.211 / 0.371 |
   | 0.0002 | 0.201 / 0.379 | not run |
   | 0.02 | 0.201 / 0.380 | 0.208 / 0.372 |
   | 2.0 | 0.201 / 0.379 | 0.201 / 0.379 |

   So in the released code the weight of this factor has practically no effect on these two logs, over four orders of magnitude; with
   corrected Jacobians it has a small one (up to 10 mm). The gain of Table III over a constant uncertainty (0.23 to 0.18 m, 0.28 to 0.26 m) was not seen.
10. **Mapping**: both logs with the point clouds in real time, 1 run each (about 1.2 CPUs for the two together), then `docker/evaluate_map.py`.

## Result

Default demo from the final image (1 run per log; `container exit 1` is the FAIL):

```
[eval] log 1 run1  turtlmap     n=1058 | first-pose alignment 0.553 m   7.65 deg | all-pose alignment 0.201 m   3.27 deg | unfiltered truth 0.553 m   7.65 deg
[eval] log 1 MEDIAN turtlmap     0.553 m 7.65 deg (paper: 0.18 m 3.72 deg)
[eval] log 1 run1  dvl_odometry n= 522 | first-pose alignment 3.347 m  10.98 deg | all-pose alignment 1.199 m  30.59 deg | unfiltered truth 3.347 m  10.98 deg
[eval] log 1 MEDIAN dvl_odometry 3.347 m 10.98 deg (paper: 1.84 m 7.52 deg)
[eval] log 1: ATEpos <= 0.27 m: False; ATErot <= 5.58 deg: False; better position than DVL odometry: True
[eval] log 2 run1  turtlmap     n= 289 | first-pose alignment 0.855 m   8.97 deg | all-pose alignment 0.380 m   5.66 deg | unfiltered truth 4.272 m  71.55 deg
[eval] log 2 MEDIAN turtlmap     0.855 m 8.97 deg (paper: 0.26 m 4.22 deg)
[eval] log 2 run1  dvl_odometry n= 234 | first-pose alignment 2.373 m  10.31 deg | all-pose alignment 1.255 m   8.12 deg | unfiltered truth 3.833 m  79.02 deg
[eval] log 2 MEDIAN dvl_odometry 2.373 m 10.31 deg (paper: 0.99 m 6.52 deg)
[eval] log 2: ATEpos <= 0.39 m: False; ATErot <= 6.33 deg: False; better position than DVL odometry: True
[demo] RESULT: FAIL
container exit 1
```

ATE (RMSE, position in m / rotation in deg), median of 3 runs where not said otherwise. The first column of our results is the criterion.

| | paper | first valid pose (criterion) | all poses |
| --- | --- | --- | --- |
| Log 1 TURTLMap (Table II) | 0.18 / 3.72 | 0.553 / 7.65 | 0.201 / 3.27 |
| Log 2 TURTLMap | 0.26 / 4.22 | 0.855 / 8.97 | 0.380 / 5.66 |
| Log 1 TURTLMap, plain build of the instructions | 0.18 / 3.72 | 0.568 / 7.68 | 0.206 / 3.29 |
| Log 2 TURTLMap, plain build of the instructions | 0.26 / 4.22 | 0.853 / 8.97 | 0.379 / 5.64 |
| Log 1 DVL odometry | 1.84 / 7.52 | 3.347 / 10.98 | 1.199 / 30.59 |
| Log 2 DVL odometry | 0.99 / 6.52 | 2.373 / 10.31 | 1.255 / 8.12 |
| Log 1 without pseudo velocity (Table III) | 0.32 / 5.44 | 0.560 / 7.85 | 0.307 / 3.08 |
| Log 2 without pseudo velocity | 0.40 / 4.72 | 0.774 / 9.35 | 0.481 / 5.90 |
| Log 1 constant DVL uncertainty (1 run) | 0.23 / 3.63 | 0.553 / 7.65 | 0.201 / 3.27 |
| Log 2 constant DVL uncertainty (1 run) | 0.28 / 4.42 | 0.855 / 8.97 | 0.380 / 5.66 |
| UKF baseline | 0.48 / 11.86 and 0.36 / 15.8 | not in the repository | |

Criterion: (a) and (b) fail for both logs, (c) holds for both. The ablation without pseudo velocity is worse in position with the all-pose
alignment on both logs, as in the paper; with the first-pose alignment log 2 is even better without it.

Why the alignment matters: one pose fixes the whole frame, and the motion-capture attitude varies by several degrees between
neighbouring poses. For log 1, a single-pose alignment at 60 different poses gives 0.23 to 1.13 m (median 0.32 m); for log 2 0.39 to 1.51 m.

**Search for the evaluation behind Table II** (after the FAIL, for information; the criterion and its result do not change). The paper
names the first valid motion-capture pose; the documentation names only the tool, whose default without a configuration file is Sim(3) on
all poses; issues 2 and 8 say nothing about it. The durations of Table I (352 s and 280 s) are those of the IMU bags. TURTLMap, RMSE in m / deg:

| alignment | log 1 (paper 0.18 / 3.72) | log 2 (paper 0.26 / 4.22) |
| --- | --- | --- |
| SE(3), first valid pose (criterion) | 0.553 / 7.65 | 0.855 / 8.97 |
| SE(3), first 5 s | 0.432 / 5.54 | 0.974 / 13.17 |
| SE(3), first continuous segment (25.6 s and 6.5 s) | 0.312 / 3.57 | 0.957 / 12.95 |
| SE(3), first 60 s | 0.314 / 3.62 | 0.780 / 10.88 |
| position and yaw, first valid pose | 0.387 / 3.98 | 0.831 / 8.60 |
| position and yaw, first segment | 0.312 / 3.50 | 0.890 / 11.77 |
| SE(3), all poses | 0.201 / 3.27 | 0.380 / 5.66 |
| Sim(3), all poses (default of the tool) | 0.200 / 3.27 | 0.378 / 5.66 |
| position and yaw, all poses | 0.203 / 3.39 | 0.380 / 5.74 |
| the same, mean instead of RMSE | 0.188 / 2.73 | 0.245 / 4.32 |
| position and yaw, all poses, log 2 only up to 190 s | 0.203 / 3.39 | 0.277 / 4.51 |

Time offsets of the ground truth from -0.4 to 0.4 s and the unfiltered ground truth do not help either. Nor does the start of the bags
(1 run each): 17 and 23 s in log 1 and 12 and 18 s in log 2 change the ATE with all poses by 4 mm at most; from 0 s the node aborts in both logs. Position and yaw on all poses is the
only one that also gives the DVL odometry of the paper in log 1:

| position and yaw, all poses | log 1 | paper | log 2 | log 2 up to 190 s | paper |
| --- | --- | --- | --- | --- | --- |
| TURTLMap | 0.203 / 3.39 | 0.18 / 3.72 | 0.380 / 5.74 | 0.277 / 4.51 | 0.26 / 4.22 |
| DVL odometry | 1.846 / 7.67 | 1.84 / 7.52 | 1.343 / 5.99 | 1.029 / 6.17 | 0.99 / 6.52 |
| without pseudo velocity | 0.309 / 3.21 | 0.32 / 5.44 | 0.482 / 5.97 | 0.416 / 5.03 | 0.40 / 4.72 |

Two reservations. This alignment is not the one the paper describes. The limit of 190 s was found by looking at the results: the
last 17 associated poses of log 2 (191 to 197 s after the start of the ground truth) have errors of about 1 m. Their tilt (12 to 15 deg) agrees
with the IMU to about 1 deg, so they do not look like invalid motion capture. Which poses and which alignment were used for
Table II is a question for the authors. `docker/compare_alignments.py` prints these columns; a separate script (NumPy only) gives the same values.

Map (Table IV: 0.019 m and 0.040 m against the CAD model of the bottom, not public). **Stand-in reference**: a plane, for the part of the tank with x
from 12 to 26 m; the level (-2.94 m) comes from DVL altitude, DVL position on the robot and motion capture.

```
[map] log 1, aligned on first pose: 126529 of 155737 vertices; extent 14.0 x 11.0 m; mean distance to the level bottom 0.478 m (median 0.377), to the fitted plane 0.126 m (median 0.034; slope 6.57 deg); paper 0.019 m (CAD reference)
[map] log 1, aligned on all poses : 126839 of 155737 vertices; extent 14.0 x 11.2 m; mean distance to the level bottom 0.167 m (median 0.094), to the fitted plane 0.126 m (median 0.033; slope 0.34 deg); paper 0.019 m (CAD reference)
[map] log 2, aligned on first pose: 128198 of 159625 vertices; extent 14.0 x 13.7 m; mean distance to the level bottom 0.251 m (median 0.218), to the fitted plane 0.054 m (median 0.032; slope 2.74 deg); paper 0.040 m (CAD reference)
[map] log 2, aligned on all poses : 125792 of 159625 vertices; extent 14.0 x 13.0 m; mean distance to the level bottom 0.088 m (median 0.071), to the fitted plane 0.050 m (median 0.032; slope 0.97 deg); paper 0.040 m (CAD reference)
```

The median distance to the fitted plane is 0.03 m in both logs. The mean of log 1 (0.126 m) is dominated by false points up to 3 m below
the bottom. Voxblox needed 6 to 8 ms per cloud and a mesh update 3 ms (desktop CPU; the paper reports about 0.02 s on the Jetson).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/umfieldrobotics__TURTLMap.git
cd umfieldrobotics__TURTLMap
docker build -t turtlmap:demo .
bash docker/fetch_data.sh <data>              # 1.1 GB; add "with_zed" for the maps (7.7 GB)
mkdir -p <out> && chmod 777 <out>
docker run --rm -e RUNS=3 -v <data>:/data:ro -v <out>:/out turtlmap:demo
# the same runs under other alignments (no PASS or FAIL)
docker run --rm -v <data>:/data:ro -v <out>:/out:ro turtlmap:demo python3 /opt/turtlmap_docker/compare_alignments.py /data /out
# maps (needs the logN_zed.bag files)
docker run --rm -e MAPPING=true -v <data>:/data:ro -v <out>:/out turtlmap:demo
```

One pass over both logs takes about 11 minutes (real time). The replication ran with 3 CPUs and 3 build jobs
(`--build-arg JOBS=<n>` changes the number of jobs).

## Limitations / notes

- The criterion was not changed after the FAIL; the other alignments are shown as a second reading only.
- Added after the first runs: the end of the playback (before the IMU data end) and the zero-initialisation flag. Neither changes the
  source code; the plain build gives the same errors within its own scatter.
- Definition of a valid pose for log 2 is ours (20 deg). Without it the first-pose alignment of log 2 is meaningless (4.27 m, 71.6 deg).
- Not reproduced: UKF [7] (not released here), ORB-SLAM3 and SVin2 (the paper reports failure only), Table IV with the CAD reference,
  run times on the Jetson.
- The three main runs, the ablations and the plain-build runs used scratch copies of the workspace on the same image layers; the published
  image (same source and flags as the main runs) gave the same values in its own run. The image was built once more from a fresh clone
  (2 jobs, 18 min); its default demo gave 0.553 m / 7.65 deg and 0.854 m / 8.97 deg.
- `launch/turtlmap.launch` names the third bag `logX_zed-001.bag`; the files on the Drive are `logX_zed.bag`.
- `turtlmap_node` does not stop on SIGINT (the keyframe thread waits for a new keyframe); roslaunch has to kill it.
- The host was shared with other jobs; run times are only indicative. No GPU was used.

## Reviewer note (2026-12-24)

The errors of the runs behind the table (main runs, plain build, both ablations, corrected Jacobians, final demo with its DVL odometry) were recomputed from the saved trajectories with a separate script (NumPy only, own association and alignment);
they agree with the log to 1 mm and 0.02 deg. The zero-initialised runs repeat to 1 mm, the plain build gives 0.190 to 0.221 m on log 1.
Checked in the source: `predict()` sums into a `gtsam::Point3` that is never set (`VelocityIntegrationFactor.cpp:44`), and the numerical derivatives
of the factor are of the order of 10^4 without initialisation and right with it; the translation derivatives of `DvlOnlyFactor` stand in the rotation columns.
The paper says "according to the first valid MoCap pose", so the criterion follows the text; with the alignment on all poses log 1 is close to the paper
(0.201 against 0.18 m) and log 2 is not (0.380 against 0.26 m). The result stays **partial**.
