#!/usr/bin/env python3

import rclpy
from geometry_msgs.msg import Pose
from xarm_msgs.srv import PlanSingleStraight, PlanExec

from motion_arbiter import motion_lease_for

rclpy.init()
node = rclpy.create_node("test_move")

try:
    plan = node.create_client(PlanSingleStraight, "/xarm_straight_plan")
    execute = node.create_client(PlanExec, "/xarm_exec_plan")

    for client, service_name in (
        (plan, "/xarm_straight_plan"),
        (execute, "/xarm_exec_plan"),
    ):
        node.get_logger().info(f"Waiting for {service_name}")
        if not client.wait_for_service(timeout_sec=120.0):
            raise TimeoutError(f"timed out waiting for {service_name}")

    target = Pose()
    target.position.x = 0.4
    target.position.y = 0.0
    target.position.z = 0.3

    target.orientation.x = 1.0
    target.orientation.w = 0.0

    req = PlanSingleStraight.Request()
    req.target = target

    node.get_logger().info("Planning the startup home pose")
    with motion_lease_for(node, "checkers").hold():
        future = plan.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=120.0)
        if not future.done():
            raise TimeoutError("timed out planning the startup home pose")

        response = future.result()
        if response is None or not response.success:
            raise RuntimeError("MoveIt could not plan the target pose")

        exec_req = PlanExec.Request()
        exec_req.wait = True
        future = execute.call_async(exec_req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=120.0)
        if not future.done():
            raise TimeoutError("timed out executing the startup home pose")

        result = future.result()
        if result is None or not result.success:
            raise RuntimeError("MoveIt failed to execute the target pose")
    node.get_logger().info("Startup home pose reached")
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()