# syntax=docker/dockerfile:1
# Standard ROS 2 Humble desktop image (Ubuntu 22.04, incl. RViz2, rosdep,
# colcon). No VNC/noVNC: the GUI is shown via WSLg/X11 (see docker-compose.yml).
FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=humble

# Step 1: all ROS / MoveIt packages in one layer
RUN apt-get update && apt-get install -y --no-install-recommends \
        git \
        ros-humble-moveit \
        ros-humble-moveit-servo \
        ros-humble-ros2-control \
        ros-humble-ros2-controllers \
        ros-humble-gripper-controllers \
        ros-humble-rmw-cyclonedds-cpp \
        ros-humble-joint-state-publisher \
        # moveit2_tutorials is built in the overlay; its libraries must live in the image
        ros-humble-moveit-ros-perception \
        ros-humble-moveit-visual-tools \
        ros-humble-rviz-visual-tools \
        ros-humble-moveit-task-constructor-core \
        ros-humble-moveit-task-constructor-capabilities \
        ros-humble-moveit-task-constructor-visualization \
        ros-humble-moveit-hybrid-planning \
        ros-humble-moveit-resources-panda-moveit-config \
        ros-humble-moveit-configs-utils \
    && rm -rf /var/lib/apt/lists/*

# Step 2: build the xArm workspace into the image
WORKDIR /home/ubuntu/ros2_ws
RUN git clone --depth 1 --recursive \
        https://github.com/xArm-Developer/xarm_ros2.git src/xarm_ros2

# apt-get update is required here: rosdep installs missing deps via apt.
RUN apt-get update \
    && rosdep update --rosdistro humble \
    && rosdep install --from-paths src --ignore-src -y --rosdistro humble \
    && rm -rf /var/lib/apt/lists/* \
    && /bin/bash -c "source /opt/ros/humble/setup.bash && colcon build --symlink-install"

# Directories mounted by docker-compose.yml
RUN mkdir -p /home/ubuntu/src /home/ubuntu/scene_objects /home/ubuntu/overlay_ws/src

# Step 3: copy config files (changes here trigger a fast rebuild)
COPY cyclonedds.xml /cyclonedds.xml
COPY entrypoint.sh /entrypoint.sh
# Strip Windows CRLF line endings as a safety net (Git autocrlf on Windows).
RUN sed -i 's/\r$//' /entrypoint.sh && chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
