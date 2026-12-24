# TURTLMap (IROS 2024) - ROS 1 Noetic, CPU only.
# Localization (GTSAM factor graph on DVL + IMU + barometer) and mapping (Voxblox) on the two public logs.
#
# Build (the GTSAM layer takes most of the time):
#   docker build -t turtlmap:demo .
#
# Data (Google Drive folders of docs/data_preparation.md), kept in the authors' names:
#   <data>/log1/{log1.bag,log1_imu.bag,log1_zed.bag,stamped_groundtruth.txt}
#   <data>/log2/{log2.bag,log2_imu.bag,log2_zed.bag,stamped_groundtruth.txt}
#   bash docker/fetch_data.sh <data>            # 1.1 GB, enough for the localization
#   bash docker/fetch_data.sh <data> with_zed   # 7.7 GB, also the point clouds for the map
#
# Run (localization of both logs, in real time, then the ATE against motion capture):
#   docker run --rm -v <data>:/data:ro -v <out>:/out turtlmap:demo
# <out> must be writable by user id 1000. See docker/run_demo.sh for the options. The demo ends with exit code 1 (FAIL):
# our criterion, fixed before the first run, is not met. docker/compare_alignments.py prints the ATE under other alignments:
#   docker run --rm -v <data>:/data:ro -v <out>:/out:ro turtlmap:demo \
#       python3 /opt/turtlmap_docker/compare_alignments.py /data /out

FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive
# Number of parallel build jobs: docker build --build-arg JOBS=8 ...
ARG JOBS=3

# snapshots.ros.org (the ROS source of the base image) answers 403: use packages.ros.org with the current key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL --retry 10 https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        autoconf automake libtool unzip git python3-catkin-tools python3-numpy python3-scipy python3-matplotlib \
        libyaml-cpp-dev libgflags-dev libgoogle-glog-dev libprotobuf-dev protobuf-compiler \
        qtbase5-dev ros-noetic-rviz ros-noetic-interactive-markers ros-noetic-tf-conversions \
        ros-noetic-eigen-conversions ros-noetic-stereo-msgs ros-noetic-xacro ros-noetic-robot-state-publisher \
    && rm -rf /var/lib/apt/lists/*

# GTSAM 4.2 with the options of docs/installation.md (tests and examples not built).
RUN curl -fsSL --retry 10 https://github.com/borglab/gtsam/archive/refs/tags/4.2.tar.gz -o /tmp/gtsam.tar.gz \
    && mkdir /tmp/gtsam && tar -xzf /tmp/gtsam.tar.gz -C /tmp/gtsam --strip-components=1 \
    && cmake -S /tmp/gtsam -B /tmp/gtsam/build -DCMAKE_BUILD_TYPE=Release \
        -DGTSAM_TANGENT_PREINTEGRATION=OFF -DGTSAM_USE_SYSTEM_EIGEN=ON -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF \
        -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
    && make -C /tmp/gtsam/build -j${JOBS} install && ldconfig && rm -rf /tmp/gtsam /tmp/gtsam.tar.gz

# Packages of install/turtlmap_ros_https.rosinstall that turtlmap and voxblox_ros need, at the commits of
# their branches in December 2026 (numpy_eigen, catkin_boost_python_buildtool and catkin_grpc are not used).
RUN mkdir -p /catkin_ws/src && cd /catkin_ws/src \
    && fetch() { git init -q "$1" && git -C "$1" fetch -q --depth 1 "https://github.com/$2.git" "$3" \
                 && git -C "$1" checkout -q FETCH_HEAD; } \
    && fetch catkin_simple catkin/catkin_simple 0e62848b12da76c8cc58a1add42b4f894d1ac21e \
    && fetch dvl-a50-ros-driver umfieldrobotics/dvl-a50-ros-driver e7ae7cc41620e6f3ffdbd32d7a357eec809dcca5 \
    && fetch bluerov_visualizer umfieldrobotics/bluerov_visualizer 05699be111364d194b018524e626828564cc4956 \
    && fetch voxblox umfieldrobotics/voxblox 70539243aa3c2a75f1d8c1344bcd46ba2544dbea \
    && fetch eigen_catkin ethz-asl/eigen_catkin 3323b388540fa95ec9da6f9cd887f70ead055edb \
    && fetch eigen_checks ethz-asl/eigen_checks 22a6247a3df11bc285d43d1a030f4e874a413997 \
    && fetch gflags_catkin ethz-asl/gflags_catkin fc38fc525f7d48881aebb27a7b9978453556bbd4 \
    && fetch glog_catkin ethz-asl/glog_catkin 40a9edadd15c59f8b57dc947d0135b0a007ea10b \
    && fetch minkindr ethz-asl/minkindr 564f12639a8447d4d3e5e7707851424302941056 \
    && fetch minkindr_ros ethz-asl/minkindr_ros 5528b042124fe056a7cf53f96c8b39e1e32ec2b9 \
    && fetch protobuf_catkin ethz-asl/protobuf_catkin 721a6cc17e7e937e7accfb88a9967b26134db6f9

# The optimization flags keep assert() active, as in the plain "catkin build" of the instructions.
RUN cd /catkin_ws && catkin config --extend /opt/ros/noetic \
        --cmake-args -DCMAKE_BUILD_TYPE=Release "-DCMAKE_CXX_FLAGS_RELEASE=-O2" \
    && catkin build --no-status -j${JOBS} -p1 voxblox_ros

COPY CMakeLists.txt package.xml /catkin_ws/src/TURTLMap/
COPY include /catkin_ws/src/TURTLMap/include
COPY src /catkin_ws/src/TURTLMap/src
COPY srv /catkin_ws/src/TURTLMap/srv
COPY param /catkin_ws/src/TURTLMap/param
COPY launch /catkin_ws/src/TURTLMap/launch
# PreintegratedVelocityMeasurementsDvlOnly::predict() sums into a gtsam::Point3 that is never set to zero; with GTSAM 4.2
# a Point3 is an Eigen vector without initial value, and the optimized build then can abort with "Error is NaN".
# EIGEN_INITIALIZE_MATRICES_BY_ZERO gives it the intended start value without a change of the source.
RUN cd /catkin_ws && catkin build --no-status -j${JOBS} -p1 --no-deps turtlmap --cmake-args -DCMAKE_BUILD_TYPE=Release \
        "-DCMAKE_CXX_FLAGS_RELEASE=-O2 -DEIGEN_INITIALIZE_MATRICES_BY_ZERO"

# Evaluation tool named in the paper and in docs/data_preparation.md (used as a Python library).
RUN git init -q /opt/rpg_trajectory_evaluation && cd /opt/rpg_trajectory_evaluation \
    && git fetch -q --depth 1 https://github.com/uzh-rpg/rpg_trajectory_evaluation.git \
        8c8ceec55c5c5094a6494208cfc5f54afe0bbc4d && git checkout -q FETCH_HEAD

COPY docker /opt/turtlmap_docker
RUN useradd -m -u 1000 turtlmap && mkdir -p /data /out && chown turtlmap /out
ENV ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1
USER turtlmap
CMD ["bash", "/opt/turtlmap_docker/run_demo.sh"]
