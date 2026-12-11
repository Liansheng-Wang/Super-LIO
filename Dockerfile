# Super-LIO (RA-L 2026) -- ROS 2 Humble, CPU only, with FAST-LIO2 (ROS2 branch) as baseline.
#
# Build:
#   docker build -t osrr/liansheng-wang__super-lio:demo .
#
# Fetch the paper's public NTU VIRAL sequence(s) (4.5 GB zip each from the official
# Hugging Face mirror, no account) and convert LiDAR+IMU topics to a ROS 2 bag in /data:
#   docker run --rm -v $PWD/ntu_data:/data osrr/liansheng-wang__super-lio:demo \
#       /superlio/docker/fetch_ntu.sh eee_01 [nya_01 ...]
#
# Run the demo (default CMD): Super-LIO on /data/eee_01 at 1x replay, then FAST-LIO2 on the
# same bag (the paper replays at 5x; pass rate 5 for that -- FAST-LIO2 cannot keep up at 5x here); prints ATE RMSE vs. Leica ground truth, per-scan runtime,
# peak RSS, and "[demo] RESULT: PASS|FAIL":
#   docker run --rm --name osrr_superlio -e ROS_DOMAIN_ID=265 \
#       -v $PWD/ntu_data:/data osrr/liansheng-wang__super-lio:demo
#   docker run ... osrr/liansheng-wang__super-lio:demo /superlio/docker/run_demo.sh nya_01 5 superlio
#     args: <sequence> <replay rate> <methods: superlio,fastlio>
#
# Results (TUM trajectories, logs, summary) are written to /data/results/<seq>/.

FROM ros:humble

# at most ~3 compile jobs in total (busy shared host): one package at a time, make -j3
ARG MAKEFLAGS=-j3
ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1 \
    MAKEFLAGS=${MAKEFLAGS}

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git curl unzip procps \
        libgoogle-glog-dev libtbb-dev libeigen3-dev libpcl-dev \
        ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-tf2-ros \
        ros-humble-rosbag2-storage-default-plugins \
        python3-pip python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# rosbags: pure-python ROS1 bag -> ROS2 bag conversion of the NTU VIRAL data
RUN python3 -m pip install "rosbags==0.10.11"

# FAST-LIO2 ROS2 port subscribes the IMU with depth 10 and the LiDAR with best-effort depth 5:
# on this busy host it dropped IMU messages and diverged on NTU VIRAL eee_01 (~100 s in, also at 1x),
# so the baseline's subscription queues are enlarged (2000 IMU / 100 reliable LiDAR); algorithm untouched.
# Workspace: Super-LIO (basic + super_lio), message-only livox_ros_driver2 stub, FAST-LIO2 ROS2
COPY . /superlio
ARG FASTLIO_COMMIT=cc3c9e8b1469b33b8072764d6db2348ed6dc597f
ARG IKDTREE_COMMIT=e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4
RUN mkdir -p /ws/src && cd /ws/src \
    && ln -s /superlio/src/basic basic \
    && ln -s /superlio/src/super_lio super_lio \
    && ln -s /superlio/docker/livox_ros_driver2 livox_ros_driver2 \
    && mkdir fast_lio && curl -fsSL https://codeload.github.com/hku-mars/FAST_LIO/tar.gz/${FASTLIO_COMMIT} \
       | tar xz --strip-components=1 -C fast_lio \
    && curl -fsSL https://codeload.github.com/hku-mars/ikd-Tree/tar.gz/${IKDTREE_COMMIT} \
       | tar xz --strip-components=1 -C fast_lio/include/ikd-Tree \
    && rm -rf fast_lio/doc \
    && sed -i -e 's/create_subscription<sensor_msgs::msg::Imu>(imu_topic, 10, imu_cbk)/create_subscription<sensor_msgs::msg::Imu>(imu_topic, rclcpp::QoS(2000), imu_cbk)/' \
              -e 's/create_subscription<sensor_msgs::msg::PointCloud2>(lid_topic, rclcpp::SensorDataQoS(), standard_pcl_cbk)/create_subscription<sensor_msgs::msg::PointCloud2>(lid_topic, rclcpp::QoS(100), standard_pcl_cbk)/' \
              fast_lio/src/laserMapping.cpp \
    && grep -q "QoS(2000), imu_cbk" fast_lio/src/laserMapping.cpp

RUN . /opt/ros/humble/setup.sh && cd /ws \
    && colcon build --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release \
       --event-handlers console_direct+ \
    && rm -rf build log

RUN chmod +x /superlio/docker/*.sh /superlio/docker/*.py
ENV FASTRTPS_DEFAULT_PROFILES_FILE=/superlio/docker/fastdds.xml
WORKDIR /ws
ENTRYPOINT ["/superlio/docker/entrypoint.sh"]
CMD ["/superlio/docker/run_demo.sh", "eee_01", "1", "superlio,fastlio"]
