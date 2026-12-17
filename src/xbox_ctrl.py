#!/usr/bin/env python3
"""Jog an xArm7 with an Xbox controller exposed by the Linux xpad driver."""

import argparse
import copy
import glob
import math
import os
import select
import struct
import threading
import time

import rclpy
from geometry_msgs.msg import Pose, TwistStamped
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    PlanningScene,
    PlanningSceneComponents,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from gripper_control import (
    GRIPPER_GRIP_POSITION,
    GRIPPER_OPEN_POSITION,
    command_gripper,
)
from motion_arbiter import MotionLeaseClient


WORLD_FRAME = "world"
EEF_LINK = "link_tcp"
CHECKER_PREFIX = "Cylinder_"
PICKUP_TOLERANCE_M = 0.035
TOUCH_LINKS = [
    "link6",
    "link7",
    "link_eef",
    "link_tcp",
    "xarm_gripper_base_link",
    "left_outer_knuckle",
    "left_finger",
    "left_inner_knuckle",
    "right_outer_knuckle",
    "right_finger",
    "right_inner_knuckle",
]


class XboxController(Node):
    RATE = 30.0
    DEADZONE = 0.12
    ENABLE_BUTTON = 4  # Left bumper; must be held to move.
    GRIPPER_GRIP_BUTTON = 0  # A
    GRIPPER_OPEN_BUTTON = 1  # B
    AXIS_LEFT_X = 0
    AXIS_LEFT_Y = 1
    AXIS_LEFT_TRIGGER = 2
    AXIS_RIGHT_X = 3
    AXIS_RIGHT_Y = 4
    AXIS_RIGHT_TRIGGER = 5
    AXIS_DPAD_Y = 7
    START_SERVICE = "/servo_server/start_servo"
    STOP_SERVICE = "/servo_server/stop_servo"
    TWIST_TOPIC = "/servo_server/delta_twist_cmds"
    FRAME = "link_base"

    def __init__(self, device, linear_speed, angular_speed):
        super().__init__("xbox_ctrl")
        self._device = device
        self._linear_speed = linear_speed
        self._angular_speed = angular_speed
        self._axes = {}
        self._enabled = False
        self._servo_active = False
        self._retain_lease = False
        self._lease = MotionLeaseClient(self, "xbox")
        self._publisher = self.create_publisher(TwistStamped, self.TWIST_TOPIC, 10)
        self._get_scene_client = self.create_client(
            GetPlanningScene, "/get_planning_scene"
        )
        self._apply_scene_client = self.create_client(
            ApplyPlanningScene, "/apply_planning_scene"
        )

        self._tf_node = rclpy.create_node("xbox_grasp_tf")
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self._tf_node)
        self._tf_executor = SingleThreadedExecutor()
        self._tf_executor.add_node(self._tf_node)
        self._tf_thread = threading.Thread(
            target=self._tf_executor.spin, daemon=True
        )
        self._tf_thread.start()

    def run(self):
        try:
            if not os.path.exists(self._device):
                raise FileNotFoundError(
                    f"Controller device {self._device} not found. "
                    "Check that xpad is connected and /dev/input is mounted."
                )

            period = 1.0 / self.RATE
            print(
                f"Reading {self._device}. Hold left bumper (LB) to enable motion; "
                "press A for a partial checker grip and B to open the gripper. "
                "Press Ctrl+C to quit."
            )
            with open(self._device, "rb", buffering=0) as joystick:
                while rclpy.ok():
                    readable, _, _ = select.select([joystick], [], [], period)
                    if readable:
                        self._read_events(joystick)
                    self._publish_motion()
        finally:
            try:
                self._publish((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
                if self._servo_active:
                    try:
                        self._stop_servo()
                    except (RuntimeError, TimeoutError):
                        self._retain_lease = True
                        raise
            finally:
                if self._lease.held and not self._retain_lease:
                    self._lease.release()
                elif self._lease.held:
                    self.get_logger().critical(
                        "Xbox lease retained after an uncertain arm/gripper state; "
                        "verify the arm is stopped before recovering the arbiter."
                    )
                self._tf_executor.shutdown(timeout_sec=1.0)
                self._tf_thread.join(timeout=1.0)
                self._tf_node.destroy_node()

    def _read_events(self, joystick):
        while select.select([joystick], [], [], 0)[0]:
            event = joystick.read(8)
            if len(event) != 8:
                raise OSError(f"Controller {self._device} disconnected")
            _, value, event_type, number = struct.unpack("<IhBB", event)
            event_type &= ~0x80  # Ignore the initial-state flag.
            if event_type == 0x02:
                self._axes[number] = max(-1.0, min(1.0, value / 32767.0))
            elif event_type == 0x01:
                if number == self.ENABLE_BUTTON:
                    if value == 1 and not self._enabled:
                        if not self._lease.acquire():
                            self.get_logger().warning(
                                "Arm is busy; Xbox motion was not enabled."
                            )
                            continue
                        self._servo_active = True
                        self._start_servo()
                        self._enabled = True
                        print("Deadman held: motion enabled")
                    elif value == 0 and self._enabled:
                        self._enabled = False
                        print("Deadman released: stopping")
                        self._publish((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
                        self._stop_servo()
                        self._lease.release()
                elif value == 1 and self._enabled:
                    if number == self.GRIPPER_GRIP_BUTTON:
                        self._move_gripper(GRIPPER_GRIP_POSITION)
                    elif number == self.GRIPPER_OPEN_BUTTON:
                        self._move_gripper(GRIPPER_OPEN_POSITION)

    def _move_gripper(self, position):
        try:
            command_gripper(self, position)
        except (RuntimeError, TimeoutError):
            self._retain_lease = True
            raise

        try:
            if position == GRIPPER_GRIP_POSITION:
                self._attach_nearest_checker()
            elif position == GRIPPER_OPEN_POSITION:
                self._detach_checker()
        except (RuntimeError, TimeoutError) as error:
            self.get_logger().error(
                f"Gripper moved, but checker scene synchronization failed: {error}"
            )

    def _get_planning_scene(self):
        if not self._get_scene_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("MoveIt service /get_planning_scene is unavailable")

        request = GetPlanningScene.Request()
        request.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
            | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        )
        future = self._get_scene_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done():
            raise TimeoutError("Timed out reading the MoveIt planning scene")
        response = future.result()
        if response is None:
            raise RuntimeError("MoveIt returned no planning scene")
        return response.scene

    def _apply_planning_scene(self, scene):
        if not self._apply_scene_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("MoveIt service /apply_planning_scene is unavailable")

        request = ApplyPlanningScene.Request()
        request.scene = scene
        future = self._apply_scene_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done():
            raise TimeoutError("Timed out updating the MoveIt planning scene")
        response = future.result()
        if response is None:
            raise RuntimeError("MoveIt returned no planning-scene update response")
        if not response.success:
            self.get_logger().warning(
                "MoveIt reported the scene update as unsuccessful; verifying state."
            )

    def _lookup_transform_pose(self, target_frame, source_frame):
        try:
            transform = self._tf_buffer.lookup_transform(
                target_frame,
                source_frame,
                Time(),
                timeout=Duration(seconds=1.0),
            ).transform
        except TransformException as error:
            raise RuntimeError(
                f"Could not transform {source_frame} into {target_frame}: {error}"
            ) from error

        pose = Pose()
        pose.position.x = transform.translation.x
        pose.position.y = transform.translation.y
        pose.position.z = transform.translation.z
        pose.orientation = transform.rotation
        return pose

    @staticmethod
    def _identity_pose():
        pose = Pose()
        pose.orientation.w = 1.0
        return pose

    @staticmethod
    def _quaternion(orientation):
        quaternion = (
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w,
        )
        norm = math.sqrt(sum(value * value for value in quaternion))
        if norm < 1e-12:
            return 0.0, 0.0, 0.0, 1.0
        return tuple(value / norm for value in quaternion)

    @staticmethod
    def _multiply_quaternions(first, second):
        ax, ay, az, aw = first
        bx, by, bz, bw = second
        return (
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        )

    @staticmethod
    def _rotate_vector(quaternion, vector):
        x, y, z, w = quaternion
        vx, vy, vz = vector
        tx = 2.0 * (y * vz - z * vy)
        ty = 2.0 * (z * vx - x * vz)
        tz = 2.0 * (x * vy - y * vx)
        return (
            vx + w * tx + y * tz - z * ty,
            vy + w * ty + z * tx - x * tz,
            vz + w * tz + x * ty - y * tx,
        )

    @classmethod
    def _compose_poses(cls, first, second):
        first_rotation = cls._quaternion(first.orientation)
        second_rotation = cls._quaternion(second.orientation)
        translated = cls._rotate_vector(
            first_rotation,
            (second.position.x, second.position.y, second.position.z),
        )

        result = Pose()
        result.position.x = first.position.x + translated[0]
        result.position.y = first.position.y + translated[1]
        result.position.z = first.position.z + translated[2]
        (
            result.orientation.x,
            result.orientation.y,
            result.orientation.z,
            result.orientation.w,
        ) = cls._multiply_quaternions(first_rotation, second_rotation)
        return result

    @classmethod
    def _geometry_poses(cls, collision_object):
        local_poses = collision_object.primitive_poses
        if not local_poses:
            local_poses = [cls._identity_pose() for _ in collision_object.primitives]
        return [
            cls._compose_poses(collision_object.pose, local_pose)
            for local_pose in local_poses
        ]

    @staticmethod
    def _checker_objects(objects):
        return [
            item
            for item in objects
            if item.object.id.startswith(CHECKER_PREFIX)
        ]

    def _attach_nearest_checker(self):
        scene_state = self._get_planning_scene()
        attached_checkers = self._checker_objects(
            scene_state.robot_state.attached_collision_objects
        )
        if attached_checkers:
            self.get_logger().warning(
                f"{attached_checkers[0].object.id} is already attached."
            )
            return

        link_from_world = self._lookup_transform_pose(EEF_LINK, WORLD_FRAME)
        tcp_in_world = self._lookup_transform_pose(WORLD_FRAME, EEF_LINK)
        nearest = None
        nearest_distance = PICKUP_TOLERANCE_M
        for item in scene_state.world.collision_objects:
            if not item.id.startswith(CHECKER_PREFIX) or not item.primitives:
                continue
            geometry_poses = self._geometry_poses(item)
            if not geometry_poses:
                continue
            center = geometry_poses[0]
            distance = math.dist(
                (center.position.x, center.position.y, center.position.z),
                (
                    tcp_in_world.position.x,
                    tcp_in_world.position.y,
                    tcp_in_world.position.z,
                ),
            )
            if distance < nearest_distance:
                nearest = item
                nearest_distance = distance

        if nearest is None:
            self.get_logger().warning(
                "No checker is close enough to the gripper to attach "
                f"(pickup tolerance {PICKUP_TOLERANCE_M:.3f} m)."
            )
            return

        attached = AttachedCollisionObject()
        attached.link_name = EEF_LINK
        attached.touch_links = TOUCH_LINKS
        attached.object = copy.deepcopy(nearest)
        attached.object.header.frame_id = EEF_LINK
        attached.object.pose = self._identity_pose()
        attached.object.primitive_poses = [
            self._compose_poses(
                link_from_world,
                world_pose,
            )
            for world_pose in self._geometry_poses(nearest)
        ]
        attached.object.operation = CollisionObject.ADD

        remove_from_world = CollisionObject()
        remove_from_world.id = nearest.id
        remove_from_world.operation = CollisionObject.REMOVE

        update = PlanningScene()
        update.is_diff = True
        update.world.collision_objects = [remove_from_world]
        update.robot_state.is_diff = True
        update.robot_state.attached_collision_objects = [attached]
        self._apply_planning_scene(update)

        updated_state = self._get_planning_scene()
        if not any(
            item.object.id == nearest.id
            for item in updated_state.robot_state.attached_collision_objects
        ):
            restore = PlanningScene()
            restore.is_diff = True
            restore.world.collision_objects = [copy.deepcopy(nearest)]
            self._apply_planning_scene(restore)
            raise RuntimeError(f"MoveIt did not attach checker {nearest.id}")

        self.get_logger().info(f"Attached checker {nearest.id} to {EEF_LINK}.")

    def _detach_checker(self):
        scene_state = self._get_planning_scene()
        attached_checkers = self._checker_objects(
            scene_state.robot_state.attached_collision_objects
        )
        if not attached_checkers:
            return

        attached = attached_checkers[0]
        world_from_link = self._lookup_transform_pose(WORLD_FRAME, EEF_LINK)
        released = copy.deepcopy(attached.object)
        released.header.frame_id = WORLD_FRAME
        released.pose = self._identity_pose()
        released.primitive_poses = [
            self._compose_poses(world_from_link, pose)
            for pose in self._geometry_poses(attached.object)
        ]
        released.operation = CollisionObject.ADD

        remove_from_robot = AttachedCollisionObject()
        remove_from_robot.link_name = attached.link_name
        remove_from_robot.object.id = attached.object.id
        remove_from_robot.object.operation = CollisionObject.REMOVE

        update = PlanningScene()
        update.is_diff = True
        update.world.collision_objects = [released]
        update.robot_state.is_diff = True
        update.robot_state.attached_collision_objects = [remove_from_robot]
        self._apply_planning_scene(update)

        updated_state = self._get_planning_scene()
        still_attached = any(
            item.object.id == attached.object.id
            for item in updated_state.robot_state.attached_collision_objects
        )
        present_in_world = any(
            item.id == attached.object.id
            for item in updated_state.world.collision_objects
        )
        if still_attached or not present_in_world:
            raise RuntimeError(
                f"MoveIt did not release checker {attached.object.id} into the world"
            )

        self.get_logger().info(f"Released checker {attached.object.id}.")

    @classmethod
    def _axis(cls, axes, number, invert=False):
        value = axes.get(number, 0.0)
        if invert:
            value = -value
        magnitude = abs(value)
        if magnitude <= cls.DEADZONE:
            return 0.0
        return (1.0 if value > 0 else -1.0) * (
            (magnitude - cls.DEADZONE) / (1.0 - cls.DEADZONE)
        )

    def _publish_motion(self):
        if not self._enabled:
            self._publish((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
            return

        linear = (
            self._axis(self._axes, self.AXIS_LEFT_Y, invert=True) * self._linear_speed,
            self._axis(self._axes, self.AXIS_LEFT_X, invert=True) * self._linear_speed,
            self._axis(self._axes, self.AXIS_DPAD_Y, invert=True) * self._linear_speed,
        )
        left_trigger = max(
            0.0, (self._axes.get(self.AXIS_LEFT_TRIGGER, -1.0) + 1.0) / 2.0
        )
        right_trigger = max(
            0.0, (self._axes.get(self.AXIS_RIGHT_TRIGGER, -1.0) + 1.0) / 2.0
        )
        angular = (
            (left_trigger - right_trigger) * self._angular_speed,
            self._axis(self._axes, self.AXIS_RIGHT_Y, invert=True) * self._angular_speed,
            self._axis(self._axes, self.AXIS_RIGHT_X) * self._angular_speed,
        )
        self._publish(linear, angular)

    def _publish(self, linear, angular):
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.FRAME
        message.twist.linear.x, message.twist.linear.y, message.twist.linear.z = linear
        message.twist.angular.x, message.twist.angular.y, message.twist.angular.z = angular
        self._publisher.publish(message)

    def _start_servo(self):
        self._call_servo_service(self.START_SERVICE, "start")
        self._servo_active = True

    def _stop_servo(self):
        self._call_servo_service(self.STOP_SERVICE, "stop")
        self._servo_active = False

    def _call_servo_service(self, service_name, action):
        client = self.create_client(Trigger, service_name)
        if not client.wait_for_service(timeout_sec=15.0):
            raise RuntimeError(f"service {service_name} is unavailable")

        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=15.0)
        if not future.done():
            raise TimeoutError(f"timed out calling {service_name}")
        response = future.result()
        if response is None or not response.success:
            message = response.message if response else ""
            raise RuntimeError(message or f"MoveIt Servo failed to {action}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--device",
        default=None,
        help="Linux joystick device (default: first /dev/input/js* device)",
    )
    parser.add_argument("--linear-speed", type=float, default=0.05, help="maximum m/s")
    parser.add_argument("--angular-speed", type=float, default=0.3, help="maximum rad/s")
    args = parser.parse_args()

    devices = sorted(glob.glob("/dev/input/js*"))
    device = args.device or (devices[0] if devices else "/dev/input/js0")
    if args.linear_speed <= 0 or args.angular_speed <= 0:
        parser.error("speeds must be greater than zero")

    rclpy.init()
    controller = None
    try:
        controller = XboxController(device, args.linear_speed, args.angular_speed)
        controller.run()
    except KeyboardInterrupt:
        pass
    finally:
        if controller is not None:
            controller.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
