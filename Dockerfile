# syntax=docker/dockerfile:1
# Standard ROS 2 Humble desktop image (Ubuntu 22.04, incl. RViz2, rosdep,
# colcon). No VNC/noVNC: the GUI is shown via WSLg/X11 (see docker-compose.yml).
FROM osrf/ros:humble-desktop

# Keep package-install prompts disabled during builds, not interactive sessions.
ARG DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble

# ROS setup scripts require Bash; propagate failures in any build-time pipelines.
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# Step 1: install ROS / MoveIt, Qt6/PySide6 runtime libs, and overlay-tutorial dependencies in one layer.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        git \
        libegl1 \
        libopengl0 \
        libxcb-cursor0 \
        python3-pip \
        ros-humble-gripper-controllers \
        ros-humble-joint-state-publisher \
        ros-humble-moveit \
        ros-humble-moveit-configs-utils \
        ros-humble-moveit-hybrid-planning \
        ros-humble-moveit-resources-panda-moveit-config \
        ros-humble-moveit-ros-perception \
        ros-humble-moveit-servo \
        ros-humble-moveit-task-constructor-capabilities \
        ros-humble-moveit-task-constructor-core \
        ros-humble-moveit-task-constructor-visualization \
        ros-humble-moveit-visual-tools \
        ros-humble-rmw-cyclonedds-cpp \
        ros-humble-ros2-control \
        ros-humble-ros2-controllers \
        ros-humble-rviz-visual-tools \
    && rm -rf /var/lib/apt/lists/*

# Step 2: build the xArm workspace into the image
WORKDIR /home/ubuntu/ros2_ws
RUN git clone --branch humble --depth 1 --recursive \
        https://github.com/xArm-Developer/xarm_ros2.git src/xarm_ros2

# apt-get update is required here: rosdep installs missing deps via apt.
RUN apt-get update \
    && rosdep update --rosdistro humble \
    && rosdep install --from-paths src --ignore-src -y --rosdistro humble \
    && rm -rf /var/lib/apt/lists/* \
    && source /opt/ros/${ROS_DISTRO}/setup.bash \
    && colcon build --symlink-install

# Directories mounted by docker-compose.yml
RUN mkdir -p /home/ubuntu/src /home/ubuntu/scene_objects /home/ubuntu/overlay_ws/src

# Python-pakketten voor het damspel en de GUI: damregels, xArm-SDK en PySide6
COPY UI/requirements.txt /tmp/ui-requirements.txt
RUN pip3 install --no-cache-dir -r /tmp/ui-requirements.txt xarm-python-sdk \
    && rm -f /tmp/ui-requirements.txt

# Apply our documented vendor change after the expensive dependency layers.
# Rebuild only xarm_planner; edits to the patch reuse the original workspace build.
COPY patches/xarm-planner-velocity-scale.patch /tmp/xarm-planner-velocity-scale.patch
# Windows CRLF in het patchbestand laat 'git apply' falen: eerst verwijderen.
RUN sed -i 's/\r$//' /tmp/xarm-planner-velocity-scale.patch \
    && git -C src/xarm_ros2 apply --check /tmp/xarm-planner-velocity-scale.patch \
    && git -C src/xarm_ros2 apply /tmp/xarm-planner-velocity-scale.patch \
    && source /opt/ros/${ROS_DISTRO}/setup.bash \
    && source install/setup.bash \
    && colcon build --symlink-install --packages-select xarm_planner

# Step 3: copy config files (changes here trigger a fast rebuild)
COPY cyclonedds.xml entrypoint.sh /
# Strip Windows CRLF line endings as a safety net (Git autocrlf on Windows).
RUN sed -i 's/\r$//' /entrypoint.sh && chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]