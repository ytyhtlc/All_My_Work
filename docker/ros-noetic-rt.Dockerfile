FROM dynamicx-ros:noetic-hw-v1

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        python3-catkin-tools \
        ros-noetic-teleop-twist-keyboard \
        ros-noetic-navigation \
        ros-noetic-robot-localization \
        ros-noetic-rqt-plot \
        ros-noetic-rqt-reconfigure \
        can-utils \
        iproute2 \
        vim && \
    rm -rf /var/lib/apt/lists/*

CMD ["bash"]
