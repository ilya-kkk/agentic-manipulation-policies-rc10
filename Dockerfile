ARG ROS_BASE=ros:jazzy-ros-base
FROM ${ROS_BASE}
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions python3-numpy python3-scipy python3-matplotlib xvfb xauth ffmpeg \
    mesa-utils libgl1-mesa-dri ros-jazzy-rviz2 ros-jazzy-robot-state-publisher ros-jazzy-xacro \
    ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-joint-state-broadcaster \
    ros-jazzy-joint-trajectory-controller ros-jazzy-moveit-ros-move-group ros-jazzy-moveit-planners \
    ros-jazzy-moveit-kinematics ros-jazzy-moveit-ros-visualization ros-jazzy-moveit-simple-controller-manager \
    ros-jazzy-moveit-configs-utils ros-jazzy-moveit-ros-perception ros-jazzy-pilz-industrial-motion-planner \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
