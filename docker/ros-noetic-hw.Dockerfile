FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        ros-noetic-ros-control \
        ros-noetic-ros-controllers \
        ros-noetic-hardware-interface \
        ros-noetic-controller-interface \
        ros-noetic-controller-manager \
        ros-noetic-control-toolbox \
        ros-noetic-transmission-interface \
        ros-noetic-joint-limits-interface \
        ros-noetic-joint-state-controller \
        ros-noetic-realtime-tools \
        ros-noetic-imu-complementary-filter \
        ros-noetic-imu-filter-madgwick \
        ros-noetic-socketcan-interface \
        ros-noetic-urdf \
        ros-noetic-xacro \
        ros-noetic-pluginlib \
        ros-noetic-dynamic-reconfigure \
        ros-noetic-roslint \
        ros-noetic-tf \
        ros-noetic-tf2-ros \
        ros-noetic-tf2-geometry-msgs \
        ros-noetic-gazebo-ros \
        ros-noetic-gazebo-ros-control \
        ros-noetic-robot-state-publisher \
        ros-noetic-rviz && \
    rm -rf /var/lib/apt/lists/*

CMD ["bash"]
