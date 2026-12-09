#!/usr/bin/env python3

import rclpy
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParameters
from geometry_msgs.msg import Pose
from xarm_msgs.srv import PlanSingleStraight, PlanExec

rclpy.init()
node = rclpy.create_node("test_move")

plan = node.create_client(PlanSingleStraight, "/xarm_straight_plan")
execute = node.create_client(PlanExec, "/xarm_exec_plan")

plan.wait_for_service()
execute.wait_for_service()

# Fraction of the configured joint velocity limits, valid in (0, 1].
VELOCITY_SCALE = 0.2
settings = node.create_client(SetParameters, "/xarm_planner_node/set_parameters")
settings.wait_for_service()
speed_req = SetParameters.Request(parameters=[
    Parameter("velocity_scale", value=VELOCITY_SCALE).to_parameter_msg()
])
future = settings.call_async(speed_req)
rclpy.spin_until_future_complete(node, future)
if not future.result().results[0].successful:
    raise RuntimeError(future.result().results[0].reason)

target = Pose()
target.position.x = 0.4
target.position.y = 0.3
target.position.z = 0.5

target.orientation.x = 1.0
target.orientation.w = 0.0

req = PlanSingleStraight.Request()
req.target = target

future = plan.call_async(req)
rclpy.spin_until_future_complete(node, future)

if future.result() is None or not future.result().success:
    raise RuntimeError("Straight-line planning failed; check the planner logs")

exec_req = PlanExec.Request()
exec_req.wait = True

future = execute.call_async(exec_req)
rclpy.spin_until_future_complete(node, future)
if future.result() is None or not future.result().success:
    raise RuntimeError(
        "Trajectory execution failed; check robot mode/state and controller logs"
    )

rclpy.shutdown()
