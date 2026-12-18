# MRIO (2-stage Multi-Radar Inertial Odometry, ROS 2) in a CPU-only container.
#
# No dataset is released with the repository, so the demo drives the unmodified upstream nodes
# (filter_and_merge_pcl, estimate_ego_velocity_from_doppler, ekf_stage1, ekf_stage2, mapping)
# plus the upstream Pioneer static-TF launch with a synthetic 6-radar + biased-IMU stream
# (docker/sim_radar_imu.py) and scores the odometry against the simulated ground truth.
#
# Build:   docker build -t osrr/ltu-rai__mrio:demo .
#
# Run the headless demo (~2.5 min; full MRIO, then stage 2 alone for comparison):
#          docker run --rm -e ROS_DOMAIN_ID=84 osrr/ltu-rai__mrio:demo
#   -> prints per-run metrics and "[demo] RESULT: PASS|FAIL"
#
# Single run / options:
#          docker run --rm osrr/ltu-rai__mrio:demo ros2 launch /ws/src/MRIO/docker/demo.launch.py stage1:=true
#          docker run --rm -e MRIO_DEMO_OUT=/out -v "$PWD/out:/out" osrr/ltu-rai__mrio:demo   # keep CSV/JSON
#
# On real data (rosbag with /ti_mmwave_[0-5]/radar_scan_pcl and /vectornav/imu), start the nodes
# exactly as the upstream tmuxinator file does (python3 <node>.py --ros-args --params-file ...).

ARG ROS_DISTRO=humble
FROM ros:${ROS_DISTRO}-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    MAKEFLAGS=-j3

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-numpy python3-yaml python3-sklearn \
        ros-${ROS_DISTRO}-tf-transformations \
        ros-${ROS_DISTRO}-tf2-ros-py \
        ros-${ROS_DISTRO}-sensor-msgs-py \
        ros-${ROS_DISTRO}-example-interfaces \
    && rm -rf /var/lib/apt/lists/*

COPY . /ws/src/MRIO
WORKDIR /ws

RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && colcon build --parallel-workers 3 --base-paths src/MRIO --event-handlers console_direct+ \
    && chmod +x /ws/src/MRIO/docker/*.sh /ws/src/MRIO/docker/*.py

RUN useradd --create-home --shell /bin/bash mrio
USER mrio
ENV HOME=/home/mrio

ENTRYPOINT ["/ws/src/MRIO/docker/entrypoint.sh"]
CMD ["/ws/src/MRIO/docker/run_demo.sh"]
