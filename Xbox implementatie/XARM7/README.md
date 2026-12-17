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

* Ubuntu/Linux or Windows 10/11 with WSL2
* Docker
* For WSL2: WSLg (included in Windows 11, or Windows 10 build 21364+)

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
* `spawn_cube.py` a script that spawns a marker object into rviz. (Useful for simulations with objects)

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
To learn more about MoveIt you can try some of the tutorials. Clone the Humble branch of the MoveIt tutorials into `tutorials/`:

```bash
mkdir -p tutorials
git clone -b humble --depth 1 https://github.com/ros-planning/moveit2_tutorials.git tutorials/moveit2_tutorials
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
3. Hybrid Planner + Servo
4. Empty Container
5. Attach a shell to a running container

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

### Hybrid Planner + Servo

For applications that need both planned moves and joystick jogging, start the shared hybrid bringup:

```bash
docker compose build xarm7-ctl

# Simulation
docker compose run --rm xarm7-ctl hybrid

# Physical xArm
docker compose run --rm xarm7-ctl hybrid 192.168.1.237

# Physical xArm, explicitly enable startup movement to the simple_move.py pose
docker compose run --rm xarm7-ctl hybrid 192.168.1.237 auto_home_real:=true
```

Simulation automatically moves to the pose defined in `src/simple_move.py` once the planner services are available. For a physical xArm, this startup movement is disabled by default; pass `auto_home_real:=true` only when the workspace is clear and you intend the robot to move. The startup move uses the shared motion arbiter. This starts the planner bringup once, adds its MoveIt Servo server to that robot/MoveIt setup, and starts the motion arbiter. The planner and Servo publish through the same xArm trajectory controller. Do not start the separate `planner` and `servo` modes together.

In another shell attached to that same container, run a planner-based checker script and/or the Xbox controller:

```bash
python3 /home/ubuntu/src/dammen_continue.py
python3 /home/ubuntu/src/xbox_ctrl.py
```

If Servo reports that the arm is very close to a singularity and stops, first move the simulated arm to the keypad controller's ready pose. Run `python3 /home/ubuntu/src/keypad_ctrl.py`, wait for the arm to finish moving, then press `q` and start the Xbox controller. The fake arm's initial joint pose can be singular, so jogging may be halted until it is repositioned.

The arbiter grants motion to only one client at a time. Checker scripts hold the lease across a complete move; Xbox Servo holds it while the deadman is held. Hold LB to jog, press A for a partial checker grip, and press B to open the G2 gripper. When a checker is within 35 mm of the simulated gripper, A attaches the nearest `Cylinder_*` object to `link_tcp` in the MoveIt scene; B detaches it at its current simulated position. This explicit scene update is needed because the simulator has no physics-based grasping. The shared gripper positions follow the xArm ROS joint convention: `0.0` is open and `0.85` is fully closed. Checker scripts use `0.55` as an initial grip position for nominal 30 mm pieces; verify the fit in simulation and calibrate it for the actual pieces before hardware use. This is position control, not force limiting. Planner-based checker scripts also command the physical gripper when picking and placing pieces. If a motion operation fails unexpectedly, its lease may stay locked rather than allowing a second controller to move an arm whose state is uncertain. Before recovering/restarting the hybrid bringup, verify the arm is stopped. Do not bypass the arbiter with direct trajectory actions, planner services, Servo topics, or SDK commands while another client owns the arm. This software coordination is not a substitute for the robot's emergency stop.

`volledig_bord_3.py` controls the physical arm through the xArm SDK rather than the planner services; it is also lease-gated, but requires a reachable physical robot and should not be used as the simulated-arm example.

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

### 4. Empty Container
To start a ROS-configured Bash shell in a **new** container:

```bash
docker compose run --rm xarm7-ctl bash
```

### 5. Attach shell to running container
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
Check that the display variable is set:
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

