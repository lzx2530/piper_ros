#!/usr/bin/env python3
import argparse
import sys
import time

import rclpy
from controller_manager import (
    configure_controller,
    list_controllers,
    load_controller,
    switch_controllers,
)
from rclpy.node import Node


def controller_state_map(node, manager_name, service_timeout, call_timeout):
    response = list_controllers(
        node,
        manager_name,
        service_timeout=service_timeout,
        call_timeout=call_timeout,
    )
    return {controller.name: controller.state for controller in response.controller}


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "controller_names",
        nargs="+",
        default=["arm_controller", "gripper_controller", "gripper8_controller"],
    )
    parser.add_argument(
        "--controller-manager",
        default="/controller_manager",
    )
    parser.add_argument(
        "--controller-manager-timeout",
        type=float,
        default=180.0,
    )
    parser.add_argument(
        "--service-call-timeout",
        type=float,
        default=180.0,
    )
    parser.add_argument(
        "--switch-timeout",
        type=float,
        default=30.0,
    )
    command_line_args = rclpy.utilities.remove_ros_args(args=sys.argv)[1:]
    parsed = parser.parse_args(args=command_line_args)
    service_timeout = min(max(parsed.service_call_timeout, 10.0), 30.0)

    rclpy.init(args=args)
    node = Node("controller_bringup")

    deadline = time.monotonic() + parsed.controller_manager_timeout
    manager_name = parsed.controller_manager

    try:
      while time.monotonic() < deadline:
        try:
          state_map = controller_state_map(
              node,
              manager_name,
              service_timeout=service_timeout,
              call_timeout=parsed.service_call_timeout,
          )
        except Exception as exc:
          node.get_logger().info(
              f"Waiting for controller manager services: {exc}"
          )
          time.sleep(1.0)
          continue

        for controller_name in parsed.controller_names:
          controller_state = state_map.get(controller_name)
          if controller_state is None:
            try:
              response = load_controller(
                  node,
                  manager_name,
                  controller_name,
                  service_timeout=service_timeout,
                  call_timeout=parsed.service_call_timeout,
              )
              if response.ok:
                node.get_logger().info(f"Loaded controller {controller_name}")
            except Exception as exc:
              node.get_logger().warn(
                  f"Load attempt for {controller_name} did not finish cleanly: {exc}"
              )

        state_map = controller_state_map(
            node,
            manager_name,
            service_timeout=service_timeout,
            call_timeout=parsed.service_call_timeout,
        )

        for controller_name in parsed.controller_names:
          controller_state = state_map.get(controller_name)
          if controller_state == "unconfigured":
            try:
              response = configure_controller(
                  node,
                  manager_name,
                  controller_name,
                  service_timeout=service_timeout,
                  call_timeout=parsed.service_call_timeout,
              )
              if response.ok:
                node.get_logger().info(f"Configured controller {controller_name}")
            except Exception as exc:
              node.get_logger().warn(
                  f"Configure attempt for {controller_name} did not finish cleanly: {exc}"
              )

        state_map = controller_state_map(
            node,
            manager_name,
            service_timeout=service_timeout,
            call_timeout=parsed.service_call_timeout,
        )
        to_activate = [
            controller_name
            for controller_name in parsed.controller_names
            if state_map.get(controller_name) == "inactive"
        ]
        if to_activate:
          try:
            response = switch_controllers(
                node,
                manager_name,
                [],
                to_activate,
                True,
                True,
                parsed.switch_timeout,
                call_timeout=parsed.service_call_timeout,
            )
            if response.ok:
              node.get_logger().info(f"Activated controllers {to_activate}")
          except Exception as exc:
            node.get_logger().warn(
                f"Activation attempt for {to_activate} did not finish cleanly: {exc}"
            )

        state_map = controller_state_map(
            node,
            manager_name,
            service_timeout=service_timeout,
            call_timeout=parsed.service_call_timeout,
        )
        if all(state_map.get(name) == "active" for name in parsed.controller_names):
          node.get_logger().info("All requested controllers are active")
          return 0

        time.sleep(1.0)

      node.get_logger().error("Timed out waiting for controllers to become active")
      return 1
    finally:
      node.destroy_node()
      if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
