#!/usr/bin/env python3
"""Exclusive motion lease shared by planner, Servo, and SDK clients."""

import argparse
from contextlib import contextmanager
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Trigger


OWNERS = ("checkers", "xbox", "keypad", "sdk")
SERVICE_ROOT = "/motion_arbiter"
SERVICE_TIMEOUT = 5.0


class MotionLeaseBusy(RuntimeError):
    """Raised when another motion source owns the arm."""


class MotionLeaseClient:
    def __init__(self, node, owner):
        if owner not in OWNERS:
            raise ValueError(f"unknown motion lease owner: {owner}")
        self._node = node
        self._owner = owner
        self._depth = 0
        self._acquire_name = f"{SERVICE_ROOT}/acquire/{owner}"
        self._release_name = f"{SERVICE_ROOT}/release/{owner}"
        self._acquire_client = node.create_client(
            Trigger, self._acquire_name
        )
        self._release_client = node.create_client(
            Trigger, self._release_name
        )

    @property
    def held(self):
        return self._depth > 0

    def acquire(self, wait=False):
        if self._depth:
            self._depth += 1
            return True

        waiting_logged = False
        while True:
            response = self._call(
                self._acquire_client, self._acquire_name, "acquire"
            )
            if response.success:
                self._depth = 1
                return True
            if not wait:
                return False
            if not waiting_logged:
                self._node.get_logger().info(
                    f"Waiting for arm lease held by {response.message}"
                )
                waiting_logged = True
            time.sleep(0.1)

    def release(self):
        if self._depth == 0:
            raise RuntimeError(f"{self._owner} does not own the motion lease")
        if self._depth > 1:
            self._depth -= 1
            return

        response = self._call(
            self._release_client, self._release_name, "release"
        )
        if not response.success:
            raise RuntimeError(response.message or "motion lease release failed")
        self._depth = 0

    @contextmanager
    def hold(self, wait=True):
        if not self.acquire(wait=wait):
            raise MotionLeaseBusy(f"arm is busy; {self._owner} motion was not started")
        try:
            yield
        except BaseException:
            self._node.get_logger().critical(
                "Motion lease retained after an error; verify the arm is stopped "
                "before manually recovering the arbiter."
            )
            raise
        else:
            self.release()

    def _call(self, client, service_name, action):
        if not client.wait_for_service(timeout_sec=SERVICE_TIMEOUT):
            raise RuntimeError(f"motion arbiter service {service_name} is unavailable")

        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(
            self._node, future, timeout_sec=SERVICE_TIMEOUT
        )
        if not future.done():
            raise TimeoutError(f"timed out trying to {action} motion lease")
        response = future.result()
        if response is None:
            raise RuntimeError(f"motion arbiter failed to {action} motion lease")
        return response


def motion_lease_for(node, owner):
    clients = getattr(node, "_motion_lease_clients", None)
    if clients is None:
        clients = {}
        node._motion_lease_clients = clients
    if owner not in clients:
        clients[owner] = MotionLeaseClient(node, owner)
    return clients[owner]


class MotionArbiter(Node):
    def __init__(self):
        super().__init__("motion_arbiter")
        self._owner = None
        self._lock = threading.Lock()
        self._services = []
        for owner in OWNERS:
            self._services.append(
                self.create_service(
                    Trigger,
                    f"{SERVICE_ROOT}/acquire/{owner}",
                    lambda request, response, owner=owner: self._acquire(
                        owner, response
                    ),
                )
            )
            self._services.append(
                self.create_service(
                    Trigger,
                    f"{SERVICE_ROOT}/release/{owner}",
                    lambda request, response, owner=owner: self._release(
                        owner, response
                    ),
                )
            )
        self.get_logger().info("Motion arbiter ready")

    def _acquire(self, owner, response):
        with self._lock:
            if self._owner is not None:
                response.success = False
                response.message = f"arm is owned by {self._owner}"
                return response
            self._owner = owner
            response.success = True
            response.message = f"lease granted to {owner}"
            self.get_logger().info(response.message)
            return response

    def _release(self, owner, response):
        with self._lock:
            if self._owner != owner:
                response.success = False
                response.message = (
                    f"{owner} cannot release lease owned by {self._owner or 'nobody'}"
                )
                return response
            self._owner = None
            response.success = True
            response.message = f"lease released by {owner}"
            self.get_logger().info(response.message)
            return response


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    rclpy.init()
    arbiter = MotionArbiter()
    try:
        rclpy.spin(arbiter)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        arbiter.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
