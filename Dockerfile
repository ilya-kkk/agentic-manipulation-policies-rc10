ARG ROS_BASE=ros:jazzy-ros-base
FROM ${ROS_BASE}
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions python3-numpy python3-scipy python3-matplotlib \
    python3-opencv python3-yaml git ca-certificates xvfb xauth ffmpeg \
    mesa-utils libgl1-mesa-dri ros-jazzy-rviz2 ros-jazzy-robot-state-publisher ros-jazzy-xacro \
    ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-joint-state-broadcaster \
    ros-jazzy-joint-trajectory-controller ros-jazzy-moveit-ros-move-group ros-jazzy-moveit-planners \
    ros-jazzy-moveit-kinematics ros-jazzy-moveit-ros-visualization ros-jazzy-moveit-simple-controller-manager \
    ros-jazzy-moveit-configs-utils ros-jazzy-moveit-ros-perception ros-jazzy-pilz-industrial-motion-planner \
    ros-jazzy-rosidl-default-generators \
    && rm -rf /var/lib/apt/lists/*
ARG AMP_SHA=d887c5f2accb258a633cd6d3db308adc677a7a27
RUN git init /opt/ml-amp \
    && git -C /opt/ml-amp remote add origin https://github.com/apple-aiml-research/ml-amp.git \
    && git -C /opt/ml-amp sparse-checkout set --cone src \
    && git -C /opt/ml-amp fetch --depth 1 origin "${AMP_SHA}" \
    && git -C /opt/ml-amp checkout --detach FETCH_HEAD \
    && test "$(git -C /opt/ml-amp rev-parse HEAD)" = "${AMP_SHA}"
WORKDIR /ws
ARG RC10_BUILD_SHA=unknown
LABEL org.opencontainers.image.revision=$RC10_BUILD_SHA
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
