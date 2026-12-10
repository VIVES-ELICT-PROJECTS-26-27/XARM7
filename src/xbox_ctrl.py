#!/usr/bin/env python3
"""Jog an xArm7 with an Xbox controller exposed by the Linux xpad driver."""

import argparse
import glob
import os
import select
import struct
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from std_srvs.srv import Trigger

from gripper_control import (
    GRIPPER_GRIP_POSITION,
    GRIPPER_OPEN_POSITION,
    command_gripper,
)
from motion_arbiter import MotionLeaseClient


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

    def run(self):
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
        try:
            with open(self._device, "rb", buffering=0) as joystick:
                while rclpy.ok():
                    readable, _, _ = select.select([joystick], [], [], period)
                    if readable:
                        self._read_events(joystick)
                    self._publish_motion()
        finally:
            self._publish((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
            if self._servo_active:
                self._stop_servo()
            if self._lease.held and not self._retain_lease:
                self._lease.release()
            elif self._lease.held:
                self.get_logger().critical(
                    "Xbox lease retained after an uncertain gripper command; "
                    "verify the arm is stopped before recovering the arbiter."
                )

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
