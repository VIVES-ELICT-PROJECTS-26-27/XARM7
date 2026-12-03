"""Helpers for commanding the xArm parallel gripper trajectory controller."""

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectoryPoint


GRIPPER_ACTION = "/xarm_gripper_traj_controller/follow_joint_trajectory"
GRIPPER_JOINT = "drive_joint"
GRIPPER_ACTION_TIMEOUT = 10.0
GRIPPER_OPEN_POSITION = 0.0
GRIPPER_GRIP_POSITION = 0.55
GRIPPER_FULLY_CLOSED_POSITION = 0.85


def command_gripper(node, position):
    """Move the G2 drive joint and raise if the action does not succeed."""
    if not GRIPPER_OPEN_POSITION <= position <= GRIPPER_FULLY_CLOSED_POSITION:
        raise ValueError(
            "Gripper position must be between "
            f"{GRIPPER_OPEN_POSITION} and {GRIPPER_FULLY_CLOSED_POSITION}"
        )

    clients = getattr(node, "_gripper_action_clients", None)
    if clients is None:
        clients = {}
        node._gripper_action_clients = clients
    if GRIPPER_ACTION not in clients:
        clients[GRIPPER_ACTION] = ActionClient(
            node, FollowJointTrajectory, GRIPPER_ACTION
        )
    client = clients[GRIPPER_ACTION]
    if not client.wait_for_server(timeout_sec=5.0):
        raise RuntimeError(f"Gripper action unavailable: {GRIPPER_ACTION}")

    point = JointTrajectoryPoint()
    point.positions = [position]
    point.time_from_start.sec = 1

    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = [GRIPPER_JOINT]
    goal.trajectory.points = [point]

    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(
        node, future, timeout_sec=GRIPPER_ACTION_TIMEOUT
    )
    if not future.done():
        raise TimeoutError("Timed out sending the gripper command")

    goal_handle = future.result()
    if goal_handle is None or not goal_handle.accepted:
        raise RuntimeError("Gripper command was rejected")

    result_future = goal_handle.get_result_async()
    rclpy.spin_until_future_complete(
        node, result_future, timeout_sec=GRIPPER_ACTION_TIMEOUT
    )
    if not result_future.done():
        raise TimeoutError("Timed out waiting for gripper movement")

    wrapped_result = result_future.result()
    if (
        wrapped_result is None
        or wrapped_result.status != GoalStatus.STATUS_SUCCEEDED
        or wrapped_result.result is None
        or wrapped_result.result.error_code
        != FollowJointTrajectory.Result.SUCCESSFUL
    ):
        error = (
            wrapped_result.result.error_string
            if wrapped_result is not None and wrapped_result.result is not None
            else "no action result"
        )
        raise RuntimeError(f"Gripper movement failed: {error}")
