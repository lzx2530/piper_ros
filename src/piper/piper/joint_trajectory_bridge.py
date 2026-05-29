#!/usr/bin/env python3

import math
import threading
import time
from typing import Dict, List, Optional

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration as RclpyDuration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


class JointTrajectoryBridge(Node):
    def __init__(self) -> None:
        super().__init__("joint_trajectory_bridge")

        self.declare_parameter("command_topic", "/joint_command")
        self.declare_parameter("state_topic", "/joint_states")
        self.declare_parameter("arm_action_name", "/arm_controller/follow_joint_trajectory")
        self.declare_parameter("gripper_action_name", "/gripper_controller/follow_joint_trajectory")
        # Keep arm completion tolerance aligned with MoveIt's start-state checks so
        # segmented trajectories do not finish "early" and fail at the next stage.
        self.declare_parameter("position_tolerance", 0.008)
        self.declare_parameter("gripper_position_tolerance", 0.005)
        self.declare_parameter("goal_time_tolerance_sec", 8.0)
        self.declare_parameter("hold_command_sec", 0.25)
        self.declare_parameter("arm_min_command_interval_sec", 0.12)
        self.declare_parameter("arm_publish_period_sec", 0.04)
        self.declare_parameter("arm_hold_republish_sec", 0.20)
        self.declare_parameter("gripper_hold_republish_sec", 0.05)

        self.command_topic = self.get_parameter("command_topic").get_parameter_value().string_value
        self.state_topic = self.get_parameter("state_topic").get_parameter_value().string_value
        self.arm_action_name = self.get_parameter("arm_action_name").get_parameter_value().string_value
        self.gripper_action_name = self.get_parameter("gripper_action_name").get_parameter_value().string_value
        self.position_tolerance = self.get_parameter("position_tolerance").get_parameter_value().double_value
        self.gripper_position_tolerance = (
            self.get_parameter("gripper_position_tolerance").get_parameter_value().double_value
        )
        self.goal_time_tolerance_sec = (
            self.get_parameter("goal_time_tolerance_sec").get_parameter_value().double_value
        )
        self.hold_command_sec = self.get_parameter("hold_command_sec").get_parameter_value().double_value
        self.arm_min_command_interval_sec = (
            self.get_parameter("arm_min_command_interval_sec").get_parameter_value().double_value
        )
        self.arm_publish_period_sec = (
            self.get_parameter("arm_publish_period_sec").get_parameter_value().double_value
        )
        self.arm_hold_republish_sec = (
            self.get_parameter("arm_hold_republish_sec").get_parameter_value().double_value
        )
        self.gripper_hold_republish_sec = (
            self.get_parameter("gripper_hold_republish_sec").get_parameter_value().double_value
        )

        self.callback_group = ReentrantCallbackGroup()
        self.command_publisher = self.create_publisher(JointState, self.command_topic, 10)
        self.state_subscription = self.create_subscription(
            JointState,
            self.state_topic,
            self._handle_joint_state,
            10,
            callback_group=self.callback_group,
        )

        self._latest_joint_state: Optional[JointState] = None
        self._state_lock = threading.Lock()
        self._command_lock = threading.Lock()
        self._last_command_state: Optional[Dict[str, float]] = None
        self._active_goal_lock = threading.Lock()
        self._active_goal: Optional[ServerGoalHandle] = None

        self.arm_action_server = ActionServer(
            self,
            FollowJointTrajectory,
            self.arm_action_name,
            execute_callback=self._execute_goal,
            goal_callback=self._handle_goal,
            cancel_callback=self._handle_cancel,
            callback_group=self.callback_group,
        )
        self.gripper_action_server = ActionServer(
            self,
            FollowJointTrajectory,
            self.gripper_action_name,
            execute_callback=self._execute_goal,
            goal_callback=self._handle_goal,
            cancel_callback=self._handle_cancel,
            callback_group=self.callback_group,
        )

    def _handle_joint_state(self, message: JointState) -> None:
        with self._state_lock:
            self._latest_joint_state = message

    def _handle_goal(self, goal_request: FollowJointTrajectory.Goal) -> GoalResponse:
        if goal_request.multi_dof_trajectory.joint_names:
            self.get_logger().warn("Rejecting multi-dof trajectory goal")
            return GoalResponse.REJECT

        if not goal_request.trajectory.joint_names or not goal_request.trajectory.points:
            self.get_logger().warn("Rejecting empty trajectory goal")
            return GoalResponse.REJECT

        with self._active_goal_lock:
            if self._active_goal is not None:
                self.get_logger().warn("Rejecting trajectory goal because another goal is active")
                return GoalResponse.REJECT

        self.get_logger().info(
            "Accepted trajectory goal for joints=%s points=%d"
            % (
                ",".join(goal_request.trajectory.joint_names),
                len(goal_request.trajectory.points),
            )
        )
        return GoalResponse.ACCEPT

    def _handle_cancel(self, _: ServerGoalHandle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _execute_goal(self, goal_handle: ServerGoalHandle) -> FollowJointTrajectory.Result:
        with self._active_goal_lock:
            self._active_goal = goal_handle

        try:
            result = self._run_trajectory(goal_handle)
        finally:
            with self._active_goal_lock:
                if self._active_goal == goal_handle:
                    self._active_goal = None

        return result

    def _run_trajectory(self, goal_handle: ServerGoalHandle) -> FollowJointTrajectory.Result:
        goal = goal_handle.request
        trajectory = goal.trajectory
        joint_names = list(trajectory.joint_names)

        state = self._wait_for_joint_state(2.0)
        if state is None:
            return self._abort_result(
                goal_handle,
                FollowJointTrajectory.Result.INVALID_GOAL,
                "Timed out waiting for /joint_states feedback before execution.",
            )

        state_map = self._joint_state_to_map(state)
        missing_joints = [joint for joint in joint_names if joint not in state_map]
        if missing_joints:
            return self._abort_result(
                goal_handle,
                FollowJointTrajectory.Result.INVALID_JOINTS,
                "Missing joints in feedback: " + ", ".join(missing_joints),
            )

        start_time = time.monotonic()
        previous_time = 0.0
        is_gripper_only = self._is_gripper_only_goal(joint_names)
        if not is_gripper_only:
            result = self._stream_arm_trajectory(goal_handle, joint_names, trajectory.points, state_map)
            if result is not None:
                return result

        final_point = trajectory.points[-1]
        if is_gripper_only:
            last_publish_time: Optional[float] = None
            total_points = len(trajectory.points)
            for point_index, point in enumerate(trajectory.points):
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    return self._result(
                        FollowJointTrajectory.Result.SUCCESSFUL,
                        "Trajectory goal canceled.",
                    )

                point_time = self._duration_to_sec(point.time_from_start)
                sleep_duration = max(0.0, point_time - previous_time)
                if sleep_duration > 0.0:
                    time.sleep(sleep_duration)
                previous_time = point_time

                latest_state = self._copy_latest_state_map()
                if latest_state is None:
                    latest_state = dict(state_map)

                command = self._build_joint_state_command(joint_names, point, latest_state)
                self.command_publisher.publish(command)
                last_publish_time = time.monotonic()

                actual_point = self._extract_actual_point(joint_names)
                self._publish_feedback(goal_handle, joint_names, point, actual_point, point_time)

            final_point_time = self._duration_to_sec(final_point.time_from_start)
            gripper_wait_deadline = time.monotonic() + max(
                0.5,
                min(2.0, final_point_time + self.hold_command_sec),
            )
            while time.monotonic() <= gripper_wait_deadline:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    return self._result(
                        FollowJointTrajectory.Result.SUCCESSFUL,
                        "Trajectory goal canceled.",
                    )

                actual_point = self._extract_actual_point(joint_names)
                if actual_point is not None and self._goal_reached(joint_names, final_point, actual_point):
                    hold_command = self._build_joint_state_command(
                        joint_names,
                        final_point,
                        self._copy_latest_state_map(),
                    )
                    self.command_publisher.publish(hold_command)
                    time.sleep(max(0.0, self.hold_command_sec))
                    goal_handle.succeed()
                    return self._result(
                        FollowJointTrajectory.Result.SUCCESSFUL,
                        "Gripper trajectory executed successfully.",
                    )

                hold_command = self._build_joint_state_command(
                    joint_names,
                    final_point,
                    self._copy_latest_state_map(),
                )
                self.command_publisher.publish(hold_command)
                time.sleep(max(0.01, self.gripper_hold_republish_sec))

            hold_command = self._build_joint_state_command(
                joint_names,
                final_point,
                self._copy_latest_state_map(),
            )
            self.command_publisher.publish(hold_command)
            time.sleep(max(0.0, self.hold_command_sec))
            actual_point = self._extract_actual_point(joint_names)
            return self._abort_result(
                goal_handle,
                FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED,
                self._format_goal_timeout_error(
                    "gripper joints",
                    joint_names,
                    final_point,
                    actual_point,
                ),
            )

        goal_time_tolerance = self._duration_to_sec(goal.goal_time_tolerance)
        if goal_time_tolerance <= 0.0:
            goal_time_tolerance = self.goal_time_tolerance_sec
        deadline = start_time + self._duration_to_sec(final_point.time_from_start) + goal_time_tolerance

        while time.monotonic() <= deadline:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return self._result(
                    FollowJointTrajectory.Result.SUCCESSFUL,
                    "Trajectory goal canceled.",
                )

            actual_point = self._extract_actual_point(joint_names)
            if actual_point is not None and self._goal_reached(joint_names, final_point, actual_point):
                hold_command = self._build_joint_state_command(joint_names, final_point, self._copy_latest_state_map())
                self.command_publisher.publish(hold_command)
                time.sleep(max(0.0, self.hold_command_sec))
                goal_handle.succeed()
                return self._result(
                    FollowJointTrajectory.Result.SUCCESSFUL,
                    "Trajectory executed successfully.",
                )

            hold_command = self._build_joint_state_command(
                joint_names,
                final_point,
                self._copy_latest_state_map(),
            )
            self.command_publisher.publish(hold_command)
            time.sleep(max(0.02, self.arm_hold_republish_sec))

        return self._abort_result(
            goal_handle,
            FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED,
            self._format_goal_timeout_error(
                "joints",
                joint_names,
                final_point,
                self._extract_actual_point(joint_names),
            ),
        )

    def _stream_arm_trajectory(
        self,
        goal_handle: ServerGoalHandle,
        joint_names: List[str],
        points: List[JointTrajectoryPoint],
        initial_state: Dict[str, float],
    ) -> Optional[FollowJointTrajectory.Result]:
        if not points:
            return self._abort_result(
                goal_handle,
                FollowJointTrajectory.Result.INVALID_GOAL,
                "Empty arm trajectory.",
            )

        start_time = time.monotonic()
        final_time = max(0.0, self._duration_to_sec(points[-1].time_from_start))
        publish_period = max(0.01, self.arm_publish_period_sec)
        next_publish_time = start_time

        while True:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return self._result(
                    FollowJointTrajectory.Result.SUCCESSFUL,
                    "Trajectory goal canceled.",
                )

            now = time.monotonic()
            elapsed = min(max(0.0, now - start_time), final_time)
            point = self._sample_trajectory_point(joint_names, points, initial_state, elapsed)
            command = self._build_joint_state_command(joint_names, point, self._copy_latest_state_map())
            self.command_publisher.publish(command)
            actual_point = self._extract_actual_point(joint_names)
            self._publish_feedback(goal_handle, joint_names, point, actual_point, elapsed)

            if elapsed >= final_time:
                return None

            next_publish_time += publish_period
            time.sleep(max(0.0, next_publish_time - time.monotonic()))

    def _sample_trajectory_point(
        self,
        joint_names: List[str],
        points: List[JointTrajectoryPoint],
        initial_state: Dict[str, float],
        elapsed: float,
    ) -> JointTrajectoryPoint:
        result = JointTrajectoryPoint()
        first_time = self._duration_to_sec(points[0].time_from_start)
        if elapsed <= first_time:
            start_positions = [initial_state.get(name, 0.0) for name in joint_names]
            end_positions = list(points[0].positions)
            alpha = 1.0 if first_time <= 0.0 else elapsed / first_time
            result.positions = self._interpolate_positions(start_positions, end_positions, alpha)
            result.velocities = list(points[0].velocities)
            result.time_from_start = self._sec_to_duration(elapsed)
            return result

        for index in range(1, len(points)):
            prev_point = points[index - 1]
            next_point = points[index]
            prev_time = self._duration_to_sec(prev_point.time_from_start)
            next_time = self._duration_to_sec(next_point.time_from_start)
            if elapsed <= next_time:
                span = next_time - prev_time
                alpha = 1.0 if span <= 0.0 else (elapsed - prev_time) / span
                result.positions = self._interpolate_positions(
                    list(prev_point.positions),
                    list(next_point.positions),
                    alpha,
                )
                result.velocities = list(next_point.velocities)
                result.time_from_start = self._sec_to_duration(elapsed)
                return result

        result.positions = list(points[-1].positions)
        result.velocities = list(points[-1].velocities)
        result.time_from_start = self._sec_to_duration(elapsed)
        return result

    @staticmethod
    def _interpolate_positions(
        start_positions: List[float],
        end_positions: List[float],
        alpha: float,
    ) -> List[float]:
        alpha = max(0.0, min(1.0, alpha))
        count = min(len(start_positions), len(end_positions))
        return [
            start_positions[index] + (end_positions[index] - start_positions[index]) * alpha
            for index in range(count)
        ]

    def _wait_for_joint_state(self, timeout_sec: float) -> Optional[JointState]:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            with self._state_lock:
                if self._latest_joint_state is not None:
                    return self._latest_joint_state
            time.sleep(0.02)
        return None

    def _copy_latest_state_map(self) -> Optional[Dict[str, float]]:
        with self._state_lock:
            if self._latest_joint_state is None:
                return None
            return self._joint_state_to_map(self._latest_joint_state)

    @staticmethod
    def _joint_state_to_map(message: JointState) -> Dict[str, float]:
        state_map = {
            name: message.position[index]
            for index, name in enumerate(message.name)
            if index < len(message.position)
        }
        if "joint7" not in state_map and "gripper" in state_map:
            state_map["joint7"] = state_map["gripper"]
        return state_map

    def _build_joint_state_command(
        self,
        joint_names: List[str],
        point: JointTrajectoryPoint,
        state_map: Optional[Dict[str, float]],
    ) -> JointState:
        command = JointState()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = "piper_single"
        if state_map is None:
            with self._command_lock:
                state_map = dict(self._last_command_state or {})

        arm_joint_names = [f"joint{index}" for index in range(1, 7)]
        gripper_joint_names = ["joint7"]
        requested_arm_joints = [name for name in joint_names if name in arm_joint_names]
        requested_gripper_joints = [name for name in joint_names if name in gripper_joint_names]
        if requested_arm_joints and not requested_gripper_joints:
            command.name = arm_joint_names
        elif requested_gripper_joints and not requested_arm_joints:
            command.name = gripper_joint_names
        else:
            command.name = requested_arm_joints + requested_gripper_joints

        positions = [state_map.get(name, 0.0) for name in command.name]
        for index, name in enumerate(joint_names):
            if index < len(point.positions) and name in command.name:
                positions[command.name.index(name)] = point.positions[index]

        command.position = positions
        velocity_value = 50.0
        if point.velocities:
            arm_velocities = [
                abs(point.velocities[index])
                for index, name in enumerate(joint_names)
                if name in arm_joint_names
                and index < len(point.velocities)
                and not math.isnan(point.velocities[index])
            ]
            if arm_velocities:
                velocity_value = max(50.0, min(100.0, max(arm_velocities) * 120.0))
        command.velocity = [
            velocity_value if name in arm_joint_names else 0.0
            for name in command.name
        ]

        gripper_effort = 1.0
        if "joint7" in joint_names:
            gripper_index = joint_names.index("joint7")
            if point.effort and gripper_index < len(point.effort):
                if not math.isnan(point.effort[gripper_index]):
                    gripper_effort = max(0.5, min(3.0, abs(point.effort[gripper_index])))
        command.effort = [
            gripper_effort if name == "joint7" else 0.0
            for name in command.name
        ]

        with self._command_lock:
            self._last_command_state = {
                name: command.position[index]
                for index, name in enumerate(command.name)
                if index < len(command.position)
            }
        return command

    def _extract_actual_point(self, joint_names: List[str]) -> Optional[JointTrajectoryPoint]:
        state_map = self._copy_latest_state_map()
        if state_map is None:
            return None

        point = JointTrajectoryPoint()
        point.positions = [state_map.get(name, 0.0) for name in joint_names]
        return point

    @staticmethod
    def _is_gripper_only_goal(joint_names: List[str]) -> bool:
        return bool(joint_names) and all(name == "joint7" for name in joint_names)

    def _goal_reached(
        self,
        joint_names: List[str],
        desired: JointTrajectoryPoint,
        actual: JointTrajectoryPoint,
    ) -> bool:
        if len(actual.positions) < len(desired.positions):
            return False
        for index, (desired_position, actual_position) in enumerate(zip(desired.positions, actual.positions)):
            tolerance = self.position_tolerance
            if index < len(joint_names) and joint_names[index] == "joint7":
                tolerance = self.gripper_position_tolerance
            if abs(desired_position - actual_position) > tolerance:
                return False
        return True

    @staticmethod
    def _format_goal_timeout_error(
        label: str,
        joint_names: List[str],
        desired: JointTrajectoryPoint,
        actual: Optional[JointTrajectoryPoint],
    ) -> str:
        message = f"Timed out waiting for {label} to reach the commanded goal."
        if actual is None or len(actual.positions) < len(desired.positions):
            return message

        joint_errors = []
        for index, (desired_position, actual_position) in enumerate(
            zip(desired.positions, actual.positions)
        ):
            joint_name = joint_names[index] if index < len(joint_names) else f"joint[{index}]"
            joint_errors.append(
                f"{joint_name} desired={desired_position:.4f} "
                f"actual={actual_position:.4f} error={desired_position - actual_position:.4f}"
            )

        if not joint_errors:
            return message
        return message + " " + "; ".join(joint_errors)

    def _publish_feedback(
        self,
        goal_handle: ServerGoalHandle,
        joint_names: List[str],
        desired: JointTrajectoryPoint,
        actual: Optional[JointTrajectoryPoint],
        point_time_sec: float,
    ) -> None:
        feedback = FollowJointTrajectory.Feedback()
        feedback.header.stamp = self.get_clock().now().to_msg()
        feedback.joint_names = joint_names
        feedback.desired = desired
        feedback.actual = actual if actual is not None else JointTrajectoryPoint()
        feedback.error = JointTrajectoryPoint()
        feedback.error.time_from_start = self._sec_to_duration(point_time_sec)

        if actual is not None and actual.positions:
            feedback.error.positions = [
                desired_position - actual_position
                for desired_position, actual_position in zip(desired.positions, actual.positions)
            ]
        goal_handle.publish_feedback(feedback)

    def _abort_result(
        self,
        goal_handle: ServerGoalHandle,
        error_code: int,
        error_string: str,
    ) -> FollowJointTrajectory.Result:
        self.get_logger().error("Trajectory execution failed: %s" % error_string)
        goal_handle.abort()
        return self._result(error_code, error_string)

    @staticmethod
    def _result(error_code: int, error_string: str) -> FollowJointTrajectory.Result:
        result = FollowJointTrajectory.Result()
        result.error_code = error_code
        result.error_string = error_string
        return result

    @staticmethod
    def _duration_to_sec(duration: Duration) -> float:
        return float(duration.sec) + float(duration.nanosec) * 1e-9

    @staticmethod
    def _sec_to_duration(seconds: float) -> Duration:
        duration = Duration()
        duration.sec = int(seconds)
        duration.nanosec = int((seconds - duration.sec) * 1e9)
        return duration

    @staticmethod
    def _sec_to_duration(value: float) -> Duration:
        duration = Duration()
        duration.sec = int(value)
        duration.nanosec = int((value - duration.sec) * 1e9)
        return duration


def main(args=None) -> None:
    rclpy.init(args=args)
    node = JointTrajectoryBridge()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
