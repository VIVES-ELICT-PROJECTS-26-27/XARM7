# xArm7 ROS 2 Development Environment

A Docker-based development environment for the xArm7 robotic arm using ROS 2 Humble and MoveIt 2. The container can be launched either in servo mode or in planner mode. For both modes you can either control a simulation or the real robot. 

## Introduction

### Planner
https://github.com/user-attachments/assets/cb43e891-b189-4561-9a3b-d466995449d2

> **Drag the interactive marker to set a goal pose, then click "Plan & Execute"**

### Servo

Moveit Servo facilitates realtime control of the robot arm. The servo accepts invidual joint velocities, desired velocity of the end effector or the desired pose of the end effector.   
Read the explanation on the [moveit page](https://moveit.picknik.ai/main/doc/examples/realtime_servo/realtime_servo_tutorial.html).

### Reading List
* Read the [beginner ROS tutorial](https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools.html)
* Watch the [MoveIt Introduction Video](https://youtu.be/7KvF7Dj7bz0)
* Read the [MoveIt quickstart](https://moveit.picknik.ai/main/doc/tutorials/quickstart_in_rviz/quickstart_in_rviz_tutorial.html)
* Understand the [MoveIt ecosystem](https://picknik.ai/hardware-ecosystem/)

## Prerequisites

* Ubuntu/Linux, or Windows 10/11 with **WSL2** and **WSLg** (included in Windows 11, or Windows 10 build 21364+)
* Docker (on Windows: Docker Desktop with **Settings → Resources → WSL Integration** enabled for your WSL distro)
* Optional (Windows): [VS Code](https://code.visualstudio.com/) with the **WSL** extension

### Windows setup (WSL2 required)

On Windows, **WSL2 is required**. Clone and run this repository inside the WSL2 Linux filesystem (for example `~/XARM7`, **not** under `/mnt/c` or `/mnt/d`):

```bash
# Inside your WSL2 (Ubuntu) terminal
git clone https://github.com/hans-naert/xARM7.git ~/XARM7
cd ~/XARM7
code .                  # opens the repo in VS Code via the WSL extension
docker compose build
docker compose run --rm xarm7-ctl planner
```

This must be done inside WSL2 because RViz requires the WSLg display socket, the Linux container expects `LF` line endings and Linux file permissions, and `colcon` builds are much faster on the Linux filesystem.

### Installation

```bash
# Build the container

docker compose build
```

### Optional: Create your own scripts
Create your own scripts in the `src` directory. Launch a container with the MoveIt servo or with the MoveIt planner and then attach a bash shell to your running container. Run your scripts from the shell with `python3 /home/ubuntu/src/your_script.py`

The following example scripts are already present:
* `keypad_ctrl.py` a controller that takes numeric keypad controls and moves the robot. (requires MoveIt servo)
* `simple_move.py` a simple script that moves the robot to a predefined position. (requires MoveIt Path Planner)
* `simple_move_velocity.py` the same move with configurable velocity scaling. (requires MoveIt Path Planner)
* `spawn_cube.py` a script that spawns a marker object into rviz. (Useful for simulations with objects)

### Configuring straight-line speed

`simple_move.py` continues to work unchanged. To choose a speed in Python, run
`src/simple_move_velocity.py` and edit its `VELOCITY_SCALE` constant (default
`0.05`). Values must be floating-point numbers in `(0, 1]`: `0.05` means 5% of
the configured joint velocity limits, not a fixed TCP speed in m/s.

The Docker build applies the documented vendor patch in
[`patches/xarm-planner-velocity-scale.patch`](patches/xarm-planner-velocity-scale.patch)
and rebuilds only `xarm_planner`. It preserves both ROS nodes, the
`PlanSingleStraight` service definition, the existing C++ planning overload,
and the acceleration scaling of `0.1`. The planner starts with the existing
velocity scaling of `0.3`. Rebuild the image after updating this patch:

```bash
docker compose build xarm7-ctl
```

Start a new planner container using the rebuilt image, then run this in an
attached shell with ROS sourced:

```bash
python3 /home/ubuntu/src/simple_move_velocity.py
```

You can also configure speed externally and use the original script:

```bash
ros2 param set /xarm_planner_node velocity_scale 0.05
python3 /home/ubuntu/src/simple_move.py
```

`velocity_scale` is a shared planner parameter: it affects subsequent
straight-line planning requests until changed or the planner restarts.
Changing it does not retime an already computed trajectory. Joint and pose
planning retain their previous scaling because the patch restores MoveIt's
internal scaling after each Cartesian planning call, including on failure.
This requires a MoveIt version that forwards Cartesian velocity scaling;
the current Humble image uses MoveIt 2.5.10.

### Optional: Add your own ROS packages
You can create or import your own packages in the `packages/` directory. These packages will be built inside `overlay_ws` in the docker container. Build them inside the container on initial use and afterwards every time you add a new package. The result is kept for the next container:

```bash
docker exec -it hn-xarm7-sim-xarm7-ctl-run-<id> bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
cd /home/ubuntu/overlay_ws
colcon build --symlink-install
source install/setup.bash
```
Launch the container with the MoveIt servo or MoveIt planner. Attach a bash shell to the running container and run `ros2 run your_package your_node`

### Optional: Build the MoveIt tutorials
To learn more about MoveIt you can try some of the tutorials. Read the instructions to launch relevant pick and place tutorials, they can be found in `doc/A01_pick_place_tutorials.md`.  Clone the Humble branch of the MoveIt tutorials into `tutorials/`:

```bash
mkdir -p tutorials
git clone -b humble --depth 1 https://github.com/moveit/moveit2_tutorials.git tutorials/moveit2_tutorials
```

Do not import `moveit2_tutorials.repos`. That clones MoveIt from source and rebuilds it beside the packages already installed in the image.

`tutorials/` is mounted into the same `overlay_ws` as `packages/`. Build it once inside the container, and again when you add a tutorial package. C++ edits need another build. The result is kept for the next container:

```bash
docker exec -it hn-xarm7-sim-xarm7-ctl-run-<id> bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
cd /home/ubuntu/overlay_ws
colcon build --symlink-install
source install/setup.bash
```

These examples launch the Panda arm, not the xArm.

### Optional: Scene Objects
Add scene objects in the directory `scene objects`. This directory is mounted onto docker container so that objects in this directory can be loaded into the MotionPlanning pane in RVIZ. 

## Running the container
### Launch Modes
You can choose the appplications that are launched in the container

1. MoveIt Planner
2. MoveIt Servo
3. Empty Container
4. Attach a shell to a running container

### 1. MoveIt Planner
```
docker compose run --rm xarm7-ctl planner
```

Without an ip address after the planner parameter creates a simulator. It launches:

* **RViz2** - Visualization and motion planning interface
* **MoveIt 2** - Motion planning framework
* **ros2_control** - Robot controller interface

To connect to a physical xArm7:

```bash
docker compose run --rm xarm7-ctl planner <robot_ip>
```

For example:

```bash
docker compose run --rm xarm7-ctl planner 192.168.1.237
```

The computer running Docker must be able to reach the robot over the network.

```bash
ping 192.168.1.237
```

### 2. MoveIt Servo
```
docker compose run --rm xarm7-ctl servo
```

Without an IP address, this starts a simulation. It launches:

* **RViz2** - Visualization
* **MoveIt Servo** - Streams Cartesian velocity to the arm
* **ros2_control** - Robot controller interface

To connect to a physical xArm7:

```bash
docker compose run --rm xarm7-ctl servo <robot_ip>
```

For example:

```bash
docker compose run --rm xarm7-ctl servo 192.168.1.237
```

The computer running Docker must be able to reach the robot over the network.

```bash
ping 192.168.1.237
```
In a second shell inside that container, hold a key to jog the arm:

```bash
docker exec -it hn-xarm7-sim-xarm7-ctl-run-<id> bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
python3 /home/ubuntu/src/keypad_ctrl.py
```

| Key | Motion |
|-----|--------|
| `8` / `2` | forward / backward |
| `4` / `6` | left / right |
| `-` / `+` | up / down |

`q` quits. Releasing a key stops that motion.

### 3. Empty Container
To start a ROS-configured Bash shell in a **new** container:

```bash
docker compose run --rm xarm7-ctl bash
```

### 4. Attach shell to running container
You can also open a new shell in an **already running** container:

```bash
docker exec -it hn-xarm7-sim-xarm7-ctl-run-<id> bash

# Source ROS inside the new shell
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash

# Optionally source your custom packages
source /home/ubuntu/overlay_ws/install/setup.bash

# Launch your python script (Example - requires moveit planner)
python3 /home/ubuntu/src/simple_move.py

# Optionally launch a custom ROS node (Example - requires moveit servo)
ros2 run keypad_ctrl keypad_ctrl
```

## Moving the Robot with the Planner

### Method 1: RViz Interactive Markers (Recommended)

1. In RViz, look for the **interactive marker** (colored sphere/arrows) at the robot's end effector

2. **Drag the marker** to set a target pose

3. Click **"Plan & Execute"** in the MotionPlanning panel (left side)

### Method 2: MoveIt Motion Planning Panel

1. In RViz's **MotionPlanning** panel:

   * Go to the **"Planning"** tab
   * Set **Goal State** to a predefined pose or "random valid"
   * Click **"Plan"** to preview the trajectory
   * Click **"Execute"** to move the robot

### Method 3: Command Line (ros2 action)

Open a terminal inside the container:

```bash
docker exec -it hn-xarm7-sim-xarm7-ctl-run-<id> bash
```

Then send a joint trajectory goal:

```bash
# Source the workspace
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash

# Move to a specific joint configuration (7 joints, in radians)
ros2 action send_goal /xarm7_traj_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{
    trajectory: {
      joint_names: [joint1, joint2, joint3, joint4, joint5, joint6, joint7],
      points: [
        { positions: [0.0, 0.0, 0.0, 0.5, 0.0, 0.5, 0.0], time_from_start: { sec: 3 } }
      ]
    }
  }"
```

### Method 4: Python Script

Python scripts can use ROS 2 and the xArm planner services to plan and execute robot motions.

## Running MoveIT Tutorials

This works only after the tutorials have been installed as described in [Optional: Build the MoveIt tutorials](#optional-build-the-moveit-tutorials). These demos start a Panda arm, so run them from a bash container, not with `planner` or `servo`.

If you built the overlay in the shell you are using, load it. It was not on the path when that container started:

```bash
source /home/ubuntu/overlay_ws/install/setup.bash
```

A later `docker compose run --rm xarm7-ctl bash` sources the overlay for you.

Each tutorial page has a "Running the Code" section with the exact launch line. The Humble pages are at [moveit.picknik.ai/humble](https://moveit.picknik.ai/humble/index.html). The same text is in the clone, for example `tutorials/moveit2_tutorials/doc/examples/move_group_interface/move_group_interface_tutorial.rst`.

From inside the container, list what this build installed:

```bash
find $(ros2 pkg prefix moveit2_tutorials)/share/moveit2_tutorials -name '*.launch.py'
ros2 pkg executables moveit2_tutorials
```

A tutorial that brings up RViz by itself is a single command:

```bash
ros2 launch moveit2_tutorials demo.launch.py
```

A tutorial that talks to a running MoveIt session needs two shells in the same container. The Move Group C++ Interface page says:

```bash
ros2 launch moveit2_tutorials move_group.launch.py
```

```bash
docker exec -it hn-xarm7-sim-xarm7-ctl-run-<id> bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
source /home/ubuntu/overlay_ws/install/setup.bash
ros2 launch moveit2_tutorials move_group_interface_tutorial.launch.py
```

`docker exec` does not run the entrypoint, so that second shell needs all three `source` lines. On the host, run `xhost +local:docker` first if RViz reports that it cannot connect to the display.

## Useful Commands

```bash
# Enter an already running container
docker exec -it hn-xarm7-sim-xarm7-ctl-run-<id> bash

# List available topics
ros2 topic list

# View joint states
ros2 topic echo /joint_states

# List available actions
ros2 action list

# Check controller status
ros2 control list_controllers

# Check the architecture
ros2 rqt_graph rqt_graph
```

## File Structure

```text
XARM7/

├── docker-compose.yml   # Container configuration
├── Dockerfile           # Image build instructions
├── cyclonedds.xml       # DDS configuration (optional)
├── entrypoint.sh        # Startup script
├── packages/            # ROS packages added to the overlay workspace
├── tutorials/           # MoveIt tutorials, built in the same overlay
├── src/                 # User scripts / development code
├── scene_objects/       # Object files, mounted at /home/ubuntu/scene_objects
└── README.md            # This file
```

## Troubleshooting

### RViz doesn't display / black screen
* **On Windows:** If RViz fails with `qt.qpa.xcb: could not connect to display`, make sure you are running `docker compose` inside a **WSL2 terminal**, not from PowerShell (from PowerShell, the WSLg mounts `/tmp/.X11-unix` and `/mnt/wslg` are empty).
* **On Linux / WSL2:** Check that the display variable is set:
```bash
echo $DISPLAY
```
The container must have access to the same X display as the host.
If RViz reports that it cannot connect to the display, allow local Docker containers to access the X server:

```bash
xhost +local:docker
```
The permission can later be revoked with:
```bash
xhost -local:docker
```
If necessary, software rendering can also be tested with:
```bash
export LIBGL_ALWAYS_SOFTWARE=1
```

### Nodes crash with SIGABRT
* Check Docker has enough memory (Settings → Resources → 4GB+)
* Ensure `ipc: host` is set in docker-compose.yml

### Cannot connect to robot
Check that the robot is reachable from inside the container:

```bash
ping <robot_ip>
```

Check that ROS receives the physical robot state:

```bash
ros2 topic echo /joint_states
```

When using the real robot configuration, RViz should reflect the joint state reported by the physical robot.

## Stopping
If the container was started with `docker compose run --rm`, stop it with `Ctrl+C`.
To stop containers started by the Compose project:

```bash
docker compose down
```

Run this command from the directory containing `docker-compose.yml`.

## License
This project uses:
* [xarm_ros2](https://github.com/xArm-Developer/xarm_ros2) - xArm ROS 2 packages
* [MoveIt 2](https://moveit.ros.org/) - Motion planning framework
* [ROS 2 Humble](https://docs.ros.org/en/humble/) - Robot Operating System

