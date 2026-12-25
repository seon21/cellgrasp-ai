FROM osrf/ros:humble-desktop
SHELL ["/bin/bash", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-moveit ros-humble-moveit-configs-utils \
    ros-humble-ros2-control ros-humble-ros2-controllers \
    ros-humble-joint-state-publisher-gui ros-humble-xacro \
    python3-colcon-common-extensions liburdfdom-tools \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
CMD ["bash"]
