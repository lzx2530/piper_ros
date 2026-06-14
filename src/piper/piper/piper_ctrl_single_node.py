#!/usr/bin/env python3
# -*-coding:utf8-*-
# This file controls a single robotic arm node and handles the movement of the robotic arm with a gripper.
import rclpy
from rclpy.node import Node
from rclpy.exceptions import ROSInterruptException
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
import time
import threading
import argparse
import math
import copy
from piper_sdk import *
from piper_sdk import C_PiperInterface_V2
from piper_msgs.msg import PiperStatusMsg, PosCmd
from piper_msgs.srv import Enable
from geometry_msgs.msg import Pose, PoseStamped
from scipy.spatial.transform import Rotation as R  # For Euler angle to quaternion conversion
from numpy import clip
from builtin_interfaces.msg import Time

class PiperRosNode(Node):
    """ROS2 node for the robotic arm"""

    def __init__(self) -> None:
        super().__init__('piper_ctrl_single_node')
        # ROS parameters
        self.declare_parameter('can_port', 'can0')
        self.declare_parameter('auto_enable', False)
        self.declare_parameter('gripper_exist', True)
        self.declare_parameter('gripper_val_mutiple', 1)
        self.declare_parameter('invert_gripper_command', False)
        self.declare_parameter('invert_gripper_feedback', False)
        self.declare_parameter('start_sdk_gripper_limit', False)
        self.declare_parameter('sdk_gripper_limit_min_m', 0.0)
        self.declare_parameter('sdk_gripper_limit_max_m', 0.07)
        self.declare_parameter('gripper_total_width_limit_m', 0.07)
        self.declare_parameter('command_resend_interval_sec', 0.05)
        self.declare_parameter('unchanged_joint_pair_refresh_sec', 0.50)
        self.declare_parameter('replay_latest_command', False)
        self.declare_parameter('gripper_command_min_interval_sec', 0.20)
        self.declare_parameter('gripper_command_deadband', 500)
        self.declare_parameter('prepare_can_control_on_enable', True)
        self.declare_parameter('enable_timeout_sec', 8.0)
        self.declare_parameter('auto_enable_timeout_sec', 20.0)
        self.declare_parameter('auto_enable_feedback_wait_sec', 1.5)
        self.declare_parameter('auto_enable_retry_interval_sec', 1.0)
        self.declare_parameter('auto_enable_reconnect_interval_sec', 6.0)
        self.declare_parameter('startup_piper_init', False)
        self.declare_parameter('piper_init_after_enable', True)
        self.declare_parameter('can_loss_grace_sec', 0.75)
        self.declare_parameter('can_loss_log_period_sec', 0.25)
        self.declare_parameter('send_zero_pose_after_exit_teach', False)
        self.declare_parameter('zero_pose_speed', 30)
        self.declare_parameter('zero_pose_repeat', 5)
        self.declare_parameter('zero_pose_command_interval_sec', 0.05)

        self.can_port = self.get_parameter('can_port').get_parameter_value().string_value
        self.auto_enable = self.get_parameter('auto_enable').get_parameter_value().bool_value
        self.gripper_exist = self.get_parameter('gripper_exist').get_parameter_value().bool_value
        self.gripper_val_mutiple = self.get_parameter('gripper_val_mutiple').get_parameter_value().integer_value
        self.gripper_val_mutiple = max(0, min(self.gripper_val_mutiple, 10))
        self.invert_gripper_command = self.get_parameter(
            'invert_gripper_command'
        ).get_parameter_value().bool_value
        self.invert_gripper_feedback = self.get_parameter(
            'invert_gripper_feedback'
        ).get_parameter_value().bool_value
        self.start_sdk_gripper_limit = self.get_parameter(
            'start_sdk_gripper_limit'
        ).get_parameter_value().bool_value
        self.sdk_gripper_limit_min_m = self.get_parameter(
            'sdk_gripper_limit_min_m'
        ).get_parameter_value().double_value
        self.sdk_gripper_limit_max_m = self.get_parameter(
            'sdk_gripper_limit_max_m'
        ).get_parameter_value().double_value
        self.gripper_total_width_limit_m = self.get_parameter(
            'gripper_total_width_limit_m'
        ).get_parameter_value().double_value
        self.command_resend_interval_sec = self.get_parameter(
            'command_resend_interval_sec'
        ).get_parameter_value().double_value
        self.unchanged_joint_pair_refresh_sec = self.get_parameter(
            'unchanged_joint_pair_refresh_sec'
        ).get_parameter_value().double_value
        self.replay_latest_command = self.get_parameter(
            'replay_latest_command'
        ).get_parameter_value().bool_value
        self.gripper_command_min_interval_sec = self.get_parameter(
            'gripper_command_min_interval_sec'
        ).get_parameter_value().double_value
        self.gripper_command_deadband = self.get_parameter(
            'gripper_command_deadband'
        ).get_parameter_value().integer_value
        self.prepare_can_control_on_enable = self.get_parameter(
            'prepare_can_control_on_enable'
        ).get_parameter_value().bool_value
        self.enable_timeout_sec = self.get_parameter(
            'enable_timeout_sec'
        ).get_parameter_value().double_value
        self.auto_enable_timeout_sec = max(
            5.0,
            self.get_parameter('auto_enable_timeout_sec').get_parameter_value().double_value,
        )
        self.auto_enable_feedback_wait_sec = max(
            0.2,
            self.get_parameter('auto_enable_feedback_wait_sec').get_parameter_value().double_value,
        )
        self.auto_enable_retry_interval_sec = max(
            0.1,
            self.get_parameter('auto_enable_retry_interval_sec').get_parameter_value().double_value,
        )
        self.auto_enable_reconnect_interval_sec = max(
            1.0,
            self.get_parameter('auto_enable_reconnect_interval_sec').get_parameter_value().double_value,
        )
        self.startup_piper_init = self.get_parameter(
            'startup_piper_init'
        ).get_parameter_value().bool_value
        self.piper_init_after_enable = self.get_parameter(
            'piper_init_after_enable'
        ).get_parameter_value().bool_value
        self.can_loss_grace_sec = max(
            0.0,
            self.get_parameter('can_loss_grace_sec').get_parameter_value().double_value,
        )
        self.can_loss_log_period_sec = max(
            0.05,
            self.get_parameter('can_loss_log_period_sec').get_parameter_value().double_value,
        )
        self.send_zero_pose_after_exit_teach = self.get_parameter(
            'send_zero_pose_after_exit_teach'
        ).get_parameter_value().bool_value
        self.zero_pose_speed = self.get_parameter(
            'zero_pose_speed'
        ).get_parameter_value().integer_value
        self.zero_pose_repeat = self.get_parameter(
            'zero_pose_repeat'
        ).get_parameter_value().integer_value
        self.zero_pose_command_interval_sec = self.get_parameter(
            'zero_pose_command_interval_sec'
        ).get_parameter_value().double_value

        self.get_logger().info(f"can_port is {self.can_port}")
        self.get_logger().info(f"auto_enable is {self.auto_enable}")
        self.get_logger().info(f"gripper_exist is {self.gripper_exist}")
        self.get_logger().info(f"gripper_val_mutiple is {self.gripper_val_mutiple}")
        self.get_logger().info(f"start_sdk_gripper_limit is {self.start_sdk_gripper_limit}")
        self.get_logger().info(
            "sdk_gripper_limit_range_m is [%.4f, %.4f]"
            % (self.sdk_gripper_limit_min_m, self.sdk_gripper_limit_max_m)
        )
        self.get_logger().info(
            "gripper_total_width_limit_m is %.4f"
            % self.gripper_total_width_limit_m
        )
        # Publishers
        self.joint_pub = self.create_publisher(JointState, 'joint_states_single', 1)
        self.joint_feedback_pub = self.create_publisher(JointState, 'joint_states_feedback', 1)
        self.joint_ctrl_pub = self.create_publisher(JointState, 'joint_ctrl', 1)
        self.arm_status_pub = self.create_publisher(PiperStatusMsg, 'arm_status', 1)
        self.end_pose_pub = self.create_publisher(Pose, 'end_pose', 1)
        self.end_pose_stamped_pub = self.create_publisher(PoseStamped, 'end_pose_stamped', 1)
        # Service
        self.motor_srv = self.create_service(Enable, 'enable_srv', self.handle_enable_service)
        # Joint
        self.joint_states = JointState()
        self.joint_states.name = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'joint7', 'joint8']
        self.joint_states.position = [0.0] * 8
        self.joint_states.velocity = [0.0] * 8
        self.joint_states.effort = [0.0] * 8

        self.joint_states_feedback = JointState()
        self.joint_states_feedback.name = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'joint7', 'joint8']
        self.joint_states_feedback.position = [0.0] * 8
        self.joint_states_feedback.velocity = [0.0] * 8
        self.joint_states_feedback.effort = [0.0] * 8
        # Joint ctrl
        self.joint_ctrl = JointState()
        self.joint_ctrl.name = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'joint7', 'joint8']
        self.joint_ctrl.position = [0.0] * 8
        self.joint_ctrl.velocity = [0.0] * 8
        self.joint_ctrl.effort = [0.0] * 8
        # Enable flag
        self.__enable_flag = False
        self._shutdown_requested = False
        self._command_lock = threading.Lock()
        self._latest_joint_command = None
        self._last_arm_command = None
        self._last_gripper_command = None
        self._last_joint_pair_commands = [None, None, None]
        self._last_joint_pair_send_times = [0.0, 0.0, 0.0]
        self._last_arm_send_time = 0.0
        self._last_gripper_send_time = 0.0
        self._last_arm_command_log_time = 0.0
        self._command_resend_interval_sec = max(0.02, self.command_resend_interval_sec)
        self._can_control_prepared = False
        self._last_can_mode_send_time = 0.0
        self._can_mode_keepalive_sec = 0.25
        self._last_can_mode_warn_time = 0.0
        self._pending_zero_pose_after_exit_teach = False
        self._last_arm_prepare_time = 0.0
        self._last_arm_prepare_log_time = 0.0
        self._last_gripper_prepare_time = 0.0
        self._last_gripper_prepare_log_time = 0.0
        self._can_loss_first_seen_time = None
        self._last_can_loss_warn_time = 0.0
        self._last_auto_enable_attempt_time = 0.0
        self._last_auto_enable_reconnect_time = 0.0
        self._last_auto_enable_wait_log_time = 0.0
        self._piper_init_completed = False
        # Create piper class and open CAN interface
        self._sanitize_gripper_limit_parameters()
        self.piper = C_PiperInterface_V2(
            can_name=self.can_port,
            start_sdk_gripper_limit=self.start_sdk_gripper_limit,
        )
        self.piper.ConnectPort(piper_init=self.startup_piper_init)
        self._piper_init_completed = self.startup_piper_init
        if self.start_sdk_gripper_limit:
            self.piper.SetSDKGripperRangeParam(
                self.sdk_gripper_limit_min_m,
                self.sdk_gripper_limit_max_m,
            )

        # Start subscription thread
        self.create_subscription(PosCmd, 'pos_cmd', self.pos_callback, 1)
        self.create_subscription(JointState, 'joint_ctrl_single', self.joint_callback, 1)
        self.create_subscription(Bool, 'enable_flag', self.enable_callback, 1)

        self.publisher_thread = threading.Thread(target=self.publish_thread, daemon=True)
        self.publisher_thread.start()

    def GetEnableFlag(self):
        return self.__enable_flag

    def _send_can_movej(self, speed: int, repeat: int = 1) -> None:
        speed = max(1, min(int(speed), 100))
        repeat = max(1, repeat)
        for index in range(repeat):
            self.piper.MotionCtrl_2(0x01, 0x01, speed, 0x00)
            if index + 1 < repeat:
                time.sleep(0.02)

    def _exit_teach_mode_if_needed(self, timeout_sec: float = 0.5) -> bool:
        """Request exit from teach mode and wait until the arm leaves it."""
        status = self.piper.GetArmStatus().arm_status
        if status.ctrl_mode != 0x02 and status.teach_status == 0:
            return True

        self.get_logger().warn("Arm is in teach mode; sending exit-teach command")
        self.piper.MotionCtrl_1(0x02, 0x00, 0x02)
        deadline = time.monotonic() + max(0.1, timeout_sec)
        while time.monotonic() < deadline:
            status = self.piper.GetArmStatus().arm_status
            if status.ctrl_mode != 0x02 and status.teach_status == 0:
                return True
            time.sleep(0.02)
        return False

    def _prepare_can_joint_control(self, speed: int = 30) -> None:
        """Select CAN MOVEJ mode without clearing trajectories during normal operation."""
        if not self.prepare_can_control_on_enable:
            return
        speed = max(1, min(int(speed), 100))
        self._send_can_movej(speed, repeat=3)
        time.sleep(0.01)
        status = self.piper.GetArmStatus().arm_status
        was_teach_mode = status.ctrl_mode == 0x02 or status.teach_status != 0
        exited_teach_mode = False
        if was_teach_mode:
            exited_teach_mode = self._exit_teach_mode_if_needed(timeout_sec=0.5)
            if exited_teach_mode:
                self._send_can_movej(speed, repeat=3)
                time.sleep(0.02)

        can_mode_ready = False
        for _ in range(10):
            status = self.piper.GetArmStatus().arm_status
            if status.ctrl_mode == 0x01:
                can_mode_ready = True
                break
            self._send_can_movej(speed, repeat=1)
            time.sleep(0.02)

        if not can_mode_ready:
            now = time.monotonic()
            if (now - self._last_can_mode_warn_time) > 2.0:
                self.get_logger().warn(
                    f"CAN MOVEJ requested but ctrl_mode is still {status.ctrl_mode}; keeping CAN MOVEJ alive"
                )
                self._last_can_mode_warn_time = now
        self._can_control_prepared = can_mode_ready
        if can_mode_ready and exited_teach_mode and self.send_zero_pose_after_exit_teach:
            self._pending_zero_pose_after_exit_teach = True
        self._last_can_mode_send_time = time.monotonic()

    def _ensure_can_joint_control(self, speed: int = 30) -> None:
        now = time.monotonic()
        if not self._can_control_prepared or (now - self._last_can_mode_send_time) > self._can_mode_keepalive_sec:
            self._prepare_can_joint_control(speed)
        self._send_zero_pose_if_requested(speed)

    def _send_zero_pose_if_requested(self, fallback_speed: int = 30) -> None:
        if not self.send_zero_pose_after_exit_teach:
            return
        if not self._pending_zero_pose_after_exit_teach:
            return
        if not self._can_control_prepared or not self.GetEnableFlag():
            return

        zero_pose_speed = self.zero_pose_speed if self.zero_pose_speed > 0 else fallback_speed
        zero_pose_speed = max(1, min(int(zero_pose_speed), 100))
        repeat = max(1, int(self.zero_pose_repeat))
        interval_sec = max(0.02, float(self.zero_pose_command_interval_sec))

        self.get_logger().info(
            "Teach mode exited; sending zero pose to realign the eye-in-hand camera"
        )
        self._send_can_movej(zero_pose_speed, repeat=2)
        time.sleep(0.02)
        for _ in range(repeat):
            self.piper.JointCtrl(0, 0, 0, 0, 0, 0)
            time.sleep(interval_sec)

        with self._command_lock:
            self._last_arm_command = (0, 0, 0, 0, 0, 0, zero_pose_speed)
            self._last_arm_send_time = time.monotonic()

        self._pending_zero_pose_after_exit_teach = False

    def _arm_status_summary(self) -> str:
        status = self.piper.GetArmStatus().arm_status
        enable_list = self.piper.GetArmEnableStatus()
        enabled = all(enable_list) if enable_list else False
        return (
            "enabled=%s ctrl_mode=%s teach_status=%s motion_status=%s err_code=%s"
            % (
                enabled,
                status.ctrl_mode,
                status.teach_status,
                status.motion_status,
                status.err_code,
            )
        )

    def _latest_feedback_age_sec(self) -> float:
        latest_stamp = max(
            getattr(self.piper.GetArmStatus(), "time_stamp", 0.0),
            getattr(self.piper.GetArmJointMsgs(), "time_stamp", 0.0),
            getattr(self.piper.GetArmLowSpdInfoMsgs(), "time_stamp", 0.0),
            getattr(self.piper.GetArmHighSpdInfoMsgs(), "time_stamp", 0.0),
        )
        if latest_stamp <= 0.0:
            return float("inf")
        return max(0.0, time.time() - latest_stamp)

    def _has_recent_arm_feedback(self, max_age_sec: float = None) -> bool:
        age_limit = self.auto_enable_feedback_wait_sec if max_age_sec is None else max_age_sec
        return self._latest_feedback_age_sec() <= max(0.0, age_limit)

    def _sanitize_gripper_limit_parameters(self) -> None:
        self.sdk_gripper_limit_min_m = max(0.0, float(self.sdk_gripper_limit_min_m))
        self.sdk_gripper_limit_max_m = max(
            self.sdk_gripper_limit_min_m,
            min(float(self.sdk_gripper_limit_max_m), 0.07),
        )
        self.gripper_total_width_limit_m = max(
            self.sdk_gripper_limit_min_m,
            min(float(self.gripper_total_width_limit_m), self.sdk_gripper_limit_max_m),
        )

    def _can_bus_status_summary(self) -> str:
        try:
            can_bus = self.piper.GetCanBus()
            bus = getattr(can_bus, "bus", None)
            python_can_state = getattr(bus, "state", None)
            return (
                "channel=%s sdk_status=%s python_can_state=%s"
                % (
                    getattr(can_bus, "channel_name", self.can_port),
                    can_bus.is_can_bus_ok(),
                    python_can_state,
                )
            )
        except Exception as exc:
            return "unavailable: %s" % exc

    def _arm_driver_ready(self) -> bool:
        enable_list = self.piper.GetArmEnableStatus()
        if not enable_list or not all(enable_list):
            return False
        status = self.piper.GetArmStatus().arm_status
        return status.ctrl_mode == 0x01 and status.teach_status == 0

    def _connect_or_reconnect_piper(self, force_can_init: bool) -> bool:
        try:
            self.piper.DisconnectPort()
        except Exception:
            pass
        time.sleep(0.2)
        try:
            self.piper.ConnectPort(can_init=force_can_init, piper_init=self.startup_piper_init)
            self._piper_init_completed = self.startup_piper_init
            self.__enable_flag = False
            self._can_control_prepared = False
            self._pending_zero_pose_after_exit_teach = False
            self._can_loss_first_seen_time = None
            self._last_can_loss_warn_time = 0.0
            return True
        except Exception as exc:
            self.get_logger().error(f"Failed to reconnect Piper CAN interface: {exc}")
            return False

    def _attempt_feedback_wake(self, speed: int = 30) -> None:
        speed = max(1, min(int(speed), 100))
        try:
            self.piper.EnableArm(7)
            time.sleep(0.05)
            self.piper.MotionCtrl_2(0x01, 0x01, speed, 0x00)
        except Exception as exc:
            self.get_logger().warn(f"Wake-up ping before first feedback raised: {exc}")

    def _maybe_finish_piper_init(self) -> None:
        if self._piper_init_completed or not self.piper_init_after_enable or not self.GetEnableFlag():
            return
        try:
            self.piper.PiperInit()
            self._piper_init_completed = True
            self.get_logger().info("Deferred PiperInit finished after arm enable")
        except Exception as exc:
            self.get_logger().warn(f"Deferred PiperInit raised: {exc}")

    def _prepare_arm_control(self, speed: int = 30, force_reset: bool = False) -> bool:
        now = time.monotonic()
        if not force_reset and self._arm_driver_ready():
            self.__enable_flag = True
            return True
        if not force_reset and (now - self._last_arm_prepare_time) < 0.5:
            return self._arm_driver_ready()

        if force_reset or (now - self._last_arm_prepare_log_time) > 1.0:
            self.get_logger().warn(
                "Preparing arm driver for control: %s" % self._arm_status_summary()
            )
            self._last_arm_prepare_log_time = now

        ready = self._enable_arm_for_control(timeout_sec=0.6)
        if not ready:
            self.piper.EnableArm(7)
            time.sleep(0.05)
            self._prepare_can_joint_control(speed)
            ready = self._arm_driver_ready()
            self.__enable_flag = ready

        self._last_arm_prepare_time = time.monotonic()
        self.get_logger().info(
            "Arm driver prepare sequence finished; status now: %s" % self._arm_status_summary()
        )
        return ready

    def _gripper_status_summary(self) -> str:
        status = self.piper.GetArmGripperMsgs().gripper_state.foc_status
        return (
            "enabled=%s homed=%s sensor_fault=%s driver_error=%s overcurrent=%s overtemp=%s"
            % (
                status.driver_enable_status,
                status.homing_status,
                status.sensor_status,
                status.driver_error_status,
                status.driver_overcurrent,
                status.driver_overheating,
            )
        )

    def _gripper_driver_ready(self) -> bool:
        if not self.gripper_exist:
            return False
        status = self.piper.GetArmGripperMsgs().gripper_state.foc_status
        return (
            status.driver_enable_status
            and not status.sensor_status
            and not status.driver_error_status
            and not status.driver_overcurrent
            and not status.driver_overheating
        )

    def _gripper_driver_faulted(self) -> bool:
        status = self.piper.GetArmGripperMsgs().gripper_state.foc_status
        return (
            status.sensor_status
            or status.driver_error_status
            or status.driver_overcurrent
            or status.driver_overheating
        )

    def _prepare_gripper_control(
        self,
        force_reset: bool = False,
        effective_width_raw: int = None,
        effort: int = 1000,
    ) -> bool:
        if not self.gripper_exist:
            return False

        now = time.monotonic()
        if not force_reset and self._gripper_driver_ready():
            return True
        if not force_reset and (now - self._last_gripper_prepare_time) < 0.5:
            return self._gripper_driver_ready()

        if force_reset or (now - self._last_gripper_prepare_log_time) > 1.0:
            self.get_logger().warn(
                "Preparing gripper driver for control: %s" % self._gripper_status_summary()
            )
            self._last_gripper_prepare_log_time = now

        prepare_width = (
            self._current_gripper_width_command()
            if effective_width_raw is None
            else int(clip(effective_width_raw, 0, self._gripper_total_width_limit_raw()))
        )
        prepare_effort = int(clip(effort, 500, 3000))

        status = self.piper.GetArmGripperMsgs().gripper_state.foc_status
        if force_reset or self._gripper_driver_faulted() or not status.driver_enable_status:
            self.piper.GripperCtrl(prepare_width, prepare_effort, 0x02, 0)
            time.sleep(0.08)
        self.piper.GripperCtrl(prepare_width, prepare_effort, 0x01, 0)
        time.sleep(0.12)

        self._last_gripper_prepare_time = time.monotonic()
        ready = False
        for _ in range(5):
            ready = self._gripper_driver_ready()
            if ready:
                break
            time.sleep(0.06)
        self.get_logger().info(
            "Gripper driver prepare sequence sent effective=%d effort=%d ready=%s; status now: %s"
            % (prepare_width, prepare_effort, ready, self._gripper_status_summary())
        )
        return ready

    def _enable_arm_for_control(self, timeout_sec: float = None) -> bool:
        timeout = self.enable_timeout_sec if timeout_sec is None else timeout_sec
        deadline = time.monotonic() + max(0.5, timeout)
        self._exit_teach_mode_if_needed(timeout_sec=min(0.5, timeout))
        while time.monotonic() < deadline:
            enable_list = self.piper.GetArmEnableStatus()
            arm_enabled = bool(enable_list) and all(enable_list)
            if not arm_enabled:
                self.piper.EnableArm(7)
                time.sleep(0.05)
                continue

            self.__enable_flag = True
            self._prepare_can_joint_control()
            if self._arm_driver_ready():
                self._prepare_gripper_control(force_reset=True)
                self._send_zero_pose_if_requested()
                return True
            time.sleep(0.05)
        enable_list = self.piper.GetArmEnableStatus()
        self.__enable_flag = all(enable_list)
        if self.__enable_flag:
            self._prepare_can_joint_control()
            self._prepare_gripper_control(force_reset=True)
            self._send_zero_pose_if_requested()
        return self.__enable_flag

    def request_shutdown(self, reason: str = ""):
        if self._shutdown_requested:
            return
        self._shutdown_requested = True
        if reason:
            self.get_logger().error(reason)
            self.get_logger().error(
                "CAN diagnostic before shutdown: %s" % self._can_bus_status_summary()
            )
            self.get_logger().error(
                "Arm diagnostic before shutdown: %s" % self._arm_status_summary()
            )
            if self.gripper_exist:
                self.get_logger().error(
                    "Gripper diagnostic before shutdown: %s" % self._gripper_status_summary()
                )
        try:
            self.piper.DisconnectPort()
        except Exception:
            pass
        try:
            rclpy.try_shutdown()
        except Exception:
            pass

    def publish_thread(self):
        """Publish messages from the robotic arm
        """
        rate = self.create_rate(200)  # 200 Hz
        enable_flag = False
        enable_deadline = time.monotonic() + self.auto_enable_timeout_sec
        while rclpy.ok():
            if self.auto_enable and not enable_flag:
                now = time.monotonic()
                if not self._has_recent_arm_feedback():
                    if (now - self._last_auto_enable_wait_log_time) > 1.0:
                        feedback_age = self._latest_feedback_age_sec()
                        if math.isfinite(feedback_age):
                            self.get_logger().warn(
                                f"Waiting for fresh Piper feedback before auto-enable; latest sample age={feedback_age:.3f}s"
                            )
                        else:
                            self.get_logger().warn(
                                "Waiting for first Piper feedback before auto-enable"
                            )
                        self._last_auto_enable_wait_log_time = now
                    if (now - self._last_auto_enable_attempt_time) >= self.auto_enable_retry_interval_sec:
                        self.get_logger().warn(
                            "No fresh Piper feedback yet; sending wake-up enable ping"
                        )
                        self._attempt_feedback_wake()
                        self._last_auto_enable_attempt_time = time.monotonic()
                    if now >= enable_deadline:
                        if (now - self._last_auto_enable_reconnect_time) >= self.auto_enable_reconnect_interval_sec:
                            self.get_logger().warn(
                                "Auto-enable timed out while waiting for feedback; reconnecting Piper CAN interface"
                            )
                            if self._connect_or_reconnect_piper(force_can_init=True):
                                self._last_auto_enable_reconnect_time = time.monotonic()
                            enable_deadline = time.monotonic() + self.auto_enable_timeout_sec
                    try:
                        rate.sleep()
                    except ROSInterruptException:
                        break
                    continue

                if (now - self._last_auto_enable_attempt_time) >= self.auto_enable_retry_interval_sec:
                    self.get_logger().info("--------------------")
                    enable_list = self.piper.GetArmEnableStatus()
                    enable_flag = bool(enable_list) and all(enable_list)
                    self.get_logger().info(f"Enable status:{enable_flag}")
                    if not enable_flag:
                        enable_flag = self._enable_arm_for_control(timeout_sec=min(0.5, self.enable_timeout_sec))
                        if not enable_flag and now >= enable_deadline:
                            if (now - self._last_auto_enable_reconnect_time) >= self.auto_enable_reconnect_interval_sec:
                                self.get_logger().warn(
                                    "Automatic enable timed out; reconnecting Piper CAN interface and retrying"
                                )
                                if self._connect_or_reconnect_piper(force_can_init=True):
                                    self._last_auto_enable_reconnect_time = time.monotonic()
                                enable_deadline = time.monotonic() + self.auto_enable_timeout_sec
                    if enable_flag:
                        self.__enable_flag = True
                        self._prepare_can_joint_control()
                        if self.gripper_exist:
                            self._prepare_gripper_control(force_reset=True)
                        self._maybe_finish_piper_init()
                        enable_deadline = time.monotonic() + self.auto_enable_timeout_sec
                    self.get_logger().info("--------------------")
                    self._last_auto_enable_attempt_time = time.monotonic()

            try:
                piper_ok = self.piper.isOk()
            except Exception as exc:
                piper_ok = False
                now = time.monotonic()
                if (now - self._last_can_loss_warn_time) > self.can_loss_log_period_sec:
                    self.get_logger().warn(f"{self.can_port} health check raised: {exc}")
                    self._last_can_loss_warn_time = now

            if piper_ok:
                if self._can_loss_first_seen_time is not None:
                    recovered_after = time.monotonic() - self._can_loss_first_seen_time
                    self.get_logger().info(
                        f"{self.can_port} recovered after {recovered_after:.3f}s transient loss"
                    )
                    self._can_loss_first_seen_time = None
                if self.GetEnableFlag():
                    self._ensure_can_joint_control()
                    self._maybe_finish_piper_init()
                if self.replay_latest_command:
                    self._replay_latest_joint_command()
                self.PublishArmState()
                self.PublishArmJointAndGripper()
                self.PublishArmCtrlAndGripper()
                self.PublishArmEndPose()
            else:
                now = time.monotonic()
                if self._can_loss_first_seen_time is None:
                    self._can_loss_first_seen_time = now
                    self._last_can_loss_warn_time = now
                    self.get_logger().warn(
                        f"{self.can_port} health check failed; waiting up to "
                        f"{self.can_loss_grace_sec:.2f}s before shutdown"
                    )
                elif (now - self._can_loss_first_seen_time) >= self.can_loss_grace_sec:
                    self.request_shutdown(
                        f"{self.can_port} is loss for "
                        f"{now - self._can_loss_first_seen_time:.3f}s"
                    )
                    break
                elif (now - self._last_can_loss_warn_time) > self.can_loss_log_period_sec:
                    self.get_logger().warn(
                        f"{self.can_port} still unhealthy for "
                        f"{now - self._can_loss_first_seen_time:.3f}s"
                    )
                    self._last_can_loss_warn_time = now

            try:
                rate.sleep()
            except ROSInterruptException:
                break

    def PublishArmState(self):
        arm_status = PiperStatusMsg()
        arm_status.ctrl_mode = self.piper.GetArmStatus().arm_status.ctrl_mode
        arm_status.arm_status = self.piper.GetArmStatus().arm_status.arm_status
        arm_status.mode_feedback = self.piper.GetArmStatus().arm_status.mode_feed
        arm_status.teach_status = self.piper.GetArmStatus().arm_status.teach_status
        arm_status.motion_status = self.piper.GetArmStatus().arm_status.motion_status
        arm_status.trajectory_num = self.piper.GetArmStatus().arm_status.trajectory_num
        arm_status.err_code = self.piper.GetArmStatus().arm_status.err_code
        arm_status.joint_1_angle_limit = self.piper.GetArmStatus().arm_status.err_status.joint_1_angle_limit
        arm_status.joint_2_angle_limit = self.piper.GetArmStatus().arm_status.err_status.joint_2_angle_limit
        arm_status.joint_3_angle_limit = self.piper.GetArmStatus().arm_status.err_status.joint_3_angle_limit
        arm_status.joint_4_angle_limit = self.piper.GetArmStatus().arm_status.err_status.joint_4_angle_limit
        arm_status.joint_5_angle_limit = self.piper.GetArmStatus().arm_status.err_status.joint_5_angle_limit
        arm_status.joint_6_angle_limit = self.piper.GetArmStatus().arm_status.err_status.joint_6_angle_limit
        arm_status.communication_status_joint_1 = self.piper.GetArmStatus().arm_status.err_status.communication_status_joint_1
        arm_status.communication_status_joint_2 = self.piper.GetArmStatus().arm_status.err_status.communication_status_joint_2
        arm_status.communication_status_joint_3 = self.piper.GetArmStatus().arm_status.err_status.communication_status_joint_3
        arm_status.communication_status_joint_4 = self.piper.GetArmStatus().arm_status.err_status.communication_status_joint_4
        arm_status.communication_status_joint_5 = self.piper.GetArmStatus().arm_status.err_status.communication_status_joint_5
        arm_status.communication_status_joint_6 = self.piper.GetArmStatus().arm_status.err_status.communication_status_joint_6
        self.arm_status_pub.publish(arm_status)

    def float_to_ros_time(self, t: float) -> Time:
        ros_time = Time()
        ros_time.sec = int(t)
        ros_time.nanosec = int((t - ros_time.sec) * 1e9)
        return ros_time

    def _gripper_total_width_limit_m(self) -> float:
        # Piper gripper hardware reports the total jaw opening width.
        return self.gripper_total_width_limit_m

    def _gripper_total_width_limit_raw(self) -> int:
        return int(round(self._gripper_total_width_limit_m() * 1000 * 1000))

    def _current_gripper_width_command(self) -> int:
        raw_width = self.piper.GetArmGripperMsgs().gripper_state.grippers_angle
        return int(clip(
            abs(raw_width),
            0,
            self._gripper_total_width_limit_raw(),
        ))

    def _raw_gripper_width_to_joint_travel(self, raw_gripper_angle: float) -> float:
        raw_total_width = clip(
            abs(raw_gripper_angle) / 1000000,
            0.0,
            self._gripper_total_width_limit_m(),
        )
        if self.invert_gripper_feedback:
            raw_total_width = self._gripper_total_width_limit_m() - raw_total_width
        gripper_scale = self.gripper_val_mutiple if self.gripper_val_mutiple > 0 else 1
        return min(0.04, raw_total_width / gripper_scale)

    def _effective_gripper_width_command(self, commanded_total_width_raw: int) -> int:
        effective_width_raw = int(clip(
            commanded_total_width_raw,
            0,
            self._gripper_total_width_limit_raw(),
        ))
        if self.invert_gripper_command:
            effective_width_raw = self._gripper_total_width_limit_raw() - effective_width_raw
        return effective_width_raw

    def _joint_command_to_gripper_width(self, joint_data) -> int:
        single_finger_opening = 0.0
        joint_positions = {
            name: joint_data.position[idx]
            for idx, name in enumerate(joint_data.name)
            if idx < len(joint_data.position)
        }

        if 'joint7' in joint_positions:
            joint7_position = joint_positions['joint7']
            if joint7_position < 0.0:
                single_finger_opening = max(single_finger_opening, -joint7_position)
            else:
                # Preserve compatibility with older positive-open command sources.
                single_finger_opening = max(single_finger_opening, joint7_position)

        if 'joint8' in joint_positions:
            single_finger_opening = max(single_finger_opening, max(0.0, joint_positions['joint8']))

        total_width = clip(
            single_finger_opening * (self.gripper_val_mutiple if self.gripper_val_mutiple > 0 else 1),
            0.0,
            self._gripper_total_width_limit_m(),
        )
        return int(round(total_width * 1000 * 1000))

    def PublishArmJointAndGripper(self):
        # Assign timestamp
        # self.joint_states.header.stamp = self.get_clock().now().to_msg()
        self.joint_states.header.stamp = self.get_clock().now().to_msg()
        # Here, you can set the joint positions to any value you want
        # The raw data obtained is in degrees multiplied by 1000. To convert to radians, divide by 1000, multiply by π/180, and limit to 5 decimal places
        joint_0: float = (self.piper.GetArmJointMsgs().joint_state.joint_1 / 1000) * 0.017444
        joint_1: float = (self.piper.GetArmJointMsgs().joint_state.joint_2 / 1000) * 0.017444
        joint_2: float = (self.piper.GetArmJointMsgs().joint_state.joint_3 / 1000) * 0.017444
        joint_3: float = (self.piper.GetArmJointMsgs().joint_state.joint_4 / 1000) * 0.017444
        joint_4: float = (self.piper.GetArmJointMsgs().joint_state.joint_5 / 1000) * 0.017444
        joint_5: float = (self.piper.GetArmJointMsgs().joint_state.joint_6 / 1000) * 0.017444
        # MoveIt models joint7 as the left finger slide: open is negative, close is zero.
        # On reversed gripper hardware, both the outgoing command and the reported width
        # need to be mirrored so ROS feedback matches the real jaw state.
        joint_6: float = self._raw_gripper_width_to_joint_travel(
            self.piper.GetArmGripperMsgs().gripper_state.grippers_angle
        )
        vel_0: float = self.piper.GetArmHighSpdInfoMsgs().motor_1.motor_speed / 1000
        vel_1: float = self.piper.GetArmHighSpdInfoMsgs().motor_2.motor_speed / 1000
        vel_2: float = self.piper.GetArmHighSpdInfoMsgs().motor_3.motor_speed / 1000
        vel_3: float = self.piper.GetArmHighSpdInfoMsgs().motor_4.motor_speed / 1000
        vel_4: float = self.piper.GetArmHighSpdInfoMsgs().motor_5.motor_speed / 1000
        vel_5: float = self.piper.GetArmHighSpdInfoMsgs().motor_6.motor_speed / 1000
        effort_0:float = self.piper.GetArmHighSpdInfoMsgs().motor_1.effort/1000
        effort_1:float = self.piper.GetArmHighSpdInfoMsgs().motor_2.effort/1000
        effort_2:float = self.piper.GetArmHighSpdInfoMsgs().motor_3.effort/1000
        effort_3:float = self.piper.GetArmHighSpdInfoMsgs().motor_4.effort/1000
        effort_4:float = self.piper.GetArmHighSpdInfoMsgs().motor_5.effort/1000
        effort_5:float = self.piper.GetArmHighSpdInfoMsgs().motor_6.effort/1000
        effort_6:float = self.piper.GetArmGripperMsgs().gripper_state.grippers_effort/1000
        joint_7 = -joint_6
        joint_8 = joint_6
        self.joint_states.position = [joint_0, joint_1, joint_2, joint_3, joint_4, joint_5, joint_7, joint_8]
        self.joint_states.velocity = [vel_0, vel_1, vel_2, vel_3, vel_4, vel_5, 0.0, 0.0]
        self.joint_states.effort = [effort_0, effort_1, effort_2, effort_3, effort_4, effort_5, effort_6, -effort_6]

        self.joint_states_feedback.position = [joint_0, joint_1, joint_2, joint_3, joint_4, joint_5, joint_7, joint_8]
        self.joint_states_feedback.velocity = [vel_0, vel_1, vel_2, vel_3, vel_4, vel_5, 0.0, 0.0]
        self.joint_states_feedback.effort = [effort_0, effort_1, effort_2, effort_3, effort_4, effort_5, effort_6, -effort_6]
        self.joint_states_feedback.header.stamp = self.joint_states.header.stamp
        # Keep joint-state publication alive even when a sample looks suspicious.
        # Dropping /joint_states entirely breaks robot_state_publisher and the full TF
        # chain, which in turn makes MoveIt and eye-in-hand perception unusable.
        if any(abs(pos) > 3.5 for pos in self.joint_states_feedback.position):
            self.get_logger().warn(
                "Joint state abnormal: value exceeds ±3.5 rad; publishing anyway for TF continuity"
            )
        self.joint_feedback_pub.publish(self.joint_states_feedback)
        self.joint_pub.publish(self.joint_states)

    def PublishArmCtrlAndGripper(self):
        # self.joint_ctrl.header.stamp = self.get_clock().now().to_msg()
        self.joint_ctrl.header.stamp = self.get_clock().now().to_msg()
        joint_0: float = (self.piper.GetArmJointCtrl().joint_ctrl.joint_1/1000) * 0.017444
        joint_1: float = (self.piper.GetArmJointCtrl().joint_ctrl.joint_2/1000) * 0.017444
        joint_2: float = (self.piper.GetArmJointCtrl().joint_ctrl.joint_3/1000) * 0.017444
        joint_3: float = (self.piper.GetArmJointCtrl().joint_ctrl.joint_4/1000) * 0.017444
        joint_4: float = (self.piper.GetArmJointCtrl().joint_ctrl.joint_5/1000) * 0.017444
        joint_5: float = (self.piper.GetArmJointCtrl().joint_ctrl.joint_6/1000) * 0.017444
        joint_6: float = self._raw_gripper_width_to_joint_travel(
            self.piper.GetArmGripperCtrl().gripper_ctrl.grippers_angle
        )
        self.joint_ctrl.position = [joint_0, joint_1, joint_2, joint_3, joint_4, joint_5, -joint_6, joint_6]
        if any(abs(pos) > 3.5 for pos in self.joint_ctrl.position):
            self.get_logger().warn(
                "Joint control state abnormal: value exceeds ±3.5 rad; publishing anyway for diagnostics"
            )
        self.joint_ctrl_pub.publish(self.joint_ctrl)
    
    def PublishArmEndPose(self):
        new_time = self.piper.GetArmEndPoseMsgs().time_stamp
        # End effector pose
        endpos = Pose()
        endpos.position.x = self.piper.GetArmEndPoseMsgs().end_pose.X_axis / 1000000
        endpos.position.y = self.piper.GetArmEndPoseMsgs().end_pose.Y_axis / 1000000
        endpos.position.z = self.piper.GetArmEndPoseMsgs().end_pose.Z_axis / 1000000
        roll = self.piper.GetArmEndPoseMsgs().end_pose.RX_axis / 1000
        pitch = self.piper.GetArmEndPoseMsgs().end_pose.RY_axis / 1000
        yaw = self.piper.GetArmEndPoseMsgs().end_pose.RZ_axis / 1000
        roll = math.radians(roll)
        pitch = math.radians(pitch)
        yaw = math.radians(yaw)
        quaternion = R.from_euler('xyz', [roll, pitch, yaw]).as_quat()
        endpos.orientation.x = quaternion[0]
        endpos.orientation.y = quaternion[1]
        endpos.orientation.z = quaternion[2]
        endpos.orientation.w = quaternion[3]
        self.end_pose_pub.publish(endpos)
        #  时间戳的endpose
        end_pos_stamp = PoseStamped()
        end_pos_stamp.pose = endpos
        end_pos_stamp.header.stamp = self.float_to_ros_time(new_time)
        # end_pos_stamp.header.stamp = self.get_clock().now().to_msg()
        self.end_pose_stamped_pub.publish(end_pos_stamp)

    def pos_callback(self, pos_data):
        """Callback function for subscribing to the end effector pose

        Args:
            pos_data (): The position data
        """
        factor = 180 / 3.1415926
        self.get_logger().info(f"Received PosCmd:")
        self.get_logger().info(f"x: {pos_data.x}")
        self.get_logger().info(f"y: {pos_data.y}")
        self.get_logger().info(f"z: {pos_data.z}")
        self.get_logger().info(f"roll: {pos_data.roll}")
        self.get_logger().info(f"pitch: {pos_data.pitch}")
        self.get_logger().info(f"yaw: {pos_data.yaw}")
        self.get_logger().info(f"gripper: {pos_data.gripper}")
        self.get_logger().info(f"mode1: {pos_data.mode1}")
        self.get_logger().info(f"mode2: {pos_data.mode2}")
        x = round(pos_data.x*1000) * 1000
        y = round(pos_data.y*1000) * 1000
        z = round(pos_data.z*1000) * 1000
        rx = round(pos_data.roll*1000*factor)
        ry = round(pos_data.pitch*1000*factor)
        rz = round(pos_data.yaw*1000*factor)
        if(self.GetEnableFlag()):
            self.piper.MotionCtrl_2(0x01, 0x00, 50)
            self.piper.EndPoseCtrl(x, y, z, rx, ry, rz)
            gripper = self._effective_gripper_width_command(
                round(clip(pos_data.gripper, 0.0, self._gripper_total_width_limit_m()) * 1000 * 1000)
            )
            if self.gripper_exist:
                if not self._prepare_gripper_control(effective_width_raw=gripper, effort=1000):
                    self.get_logger().warn(
                        "Skipping PosCmd gripper command because driver is not ready: %s"
                        % self._gripper_status_summary()
                    )
                    return
                self.piper.GripperCtrl(abs(gripper), 1000, 0x01, 0)

    def _build_joint_command(self, joint_data):
        factor = 57324.840764  # 1000*180/3.14

        joint_positions = {}
        arm_joint_names = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6')
        joint_6 = 0
        arm_joints_present = set()
        gripper_valid = False

        for idx, joint_name in enumerate(joint_data.name):
            if idx >= len(joint_data.position):
                continue
            joint_positions[joint_name] = round(joint_data.position[idx] * factor)
            if joint_name in arm_joint_names:
                arm_joints_present.add(joint_name)
            if joint_name == 'joint7':
                gripper_valid = True

        if 'joint7' in joint_data.name:
            gripper_index = joint_data.name.index('joint7')
        elif len(joint_data.position) >= 7:
            gripper_index = 6
            gripper_valid = True
        else:
            gripper_index = None

        if gripper_index is not None and gripper_index < len(joint_data.position):
            joint_6 = self._joint_command_to_gripper_width(joint_data)

        vel_all = 100
        if joint_data.velocity:
            arm_velocities = [
                abs(joint_data.velocity[idx])
                for idx, joint_name in enumerate(joint_data.name)
                if joint_name in arm_joint_names
                and idx < len(joint_data.velocity)
                and not math.isnan(joint_data.velocity[idx])
            ]
            if arm_velocities and any(v > 0 for v in arm_velocities):
                vel_all = clip(round(max(arm_velocities)), 1, 100)

        gripper_effort = 1000
        if self.gripper_exist and gripper_index is not None and gripper_index < len(joint_data.effort):
            candidate_effort = clip(joint_data.effort[gripper_index], 0.5, 3)
            if not math.isnan(candidate_effort):
                gripper_effort = round(candidate_effort * 1000)

        return {
            'joint_positions': joint_positions,
            'vel_all': vel_all,
            'gripper': int(joint_6),
            'gripper_effort': gripper_effort,
            'arm_valid': all(name in arm_joints_present for name in arm_joint_names),
            'gripper_valid': gripper_valid,
        }

    def _apply_joint_command(self, command):
        now = time.monotonic()
        with self._command_lock:
            last_arm_command = copy.deepcopy(self._last_arm_command)
            last_gripper_command = copy.deepcopy(self._last_gripper_command)
            last_arm_send_time = self._last_arm_send_time
            last_gripper_send_time = self._last_gripper_send_time

        arm_command = (
            command['joint_positions'].get('joint1', 0),
            command['joint_positions'].get('joint2', 0),
            command['joint_positions'].get('joint3', 0),
            command['joint_positions'].get('joint4', 0),
            command['joint_positions'].get('joint5', 0),
            command['joint_positions'].get('joint6', 0),
            command['vel_all'],
        )
        gripper_command = (
            command['gripper'],
            command['gripper_effort'],
        )
        effective_gripper_command = (
            self._effective_gripper_width_command(command['gripper']),
            command['gripper_effort'],
        )

        should_send_arm = (
            command['arm_valid']
            and (
                last_arm_command is None
                or (now - last_arm_send_time) >= self._command_resend_interval_sec
            )
        )
        gripper_changed = (
            last_gripper_command is None
            or abs(effective_gripper_command[0] - last_gripper_command[0]) >= self.gripper_command_deadband
            or effective_gripper_command[1] != last_gripper_command[1]
        )
        should_send_gripper = (
            self.gripper_exist
            and command['gripper_valid']
            and gripper_changed
            and (now - last_gripper_send_time) >= self.gripper_command_min_interval_sec
        )

        if not should_send_arm and not should_send_gripper:
            return

        if should_send_arm:
            self._prepare_arm_control(command['vel_all'])
            self._ensure_can_joint_control(command['vel_all'])
            self._send_joint_control_frames(arm_command, now)
            if (now - self._last_arm_command_log_time) >= 1.0:
                self.get_logger().info(
                    "Sent arm JointCtrl vel=%s joints=%s" %
                    (command['vel_all'], arm_command[:6])
                )
                self._last_arm_command_log_time = now

        if should_send_gripper:
            gripper_ready = self._prepare_gripper_control(
                effective_width_raw=int(effective_gripper_command[0]),
                effort=int(effective_gripper_command[1]),
            )
            if not gripper_ready:
                self.get_logger().warn(
                    "Skipping gripper command raw=%d effective=%d because driver is not ready: %s"
                    % (
                        int(command['gripper']),
                        int(effective_gripper_command[0]),
                        self._gripper_status_summary(),
                    )
                )
                should_send_gripper = False
            else:
                self.piper.GripperCtrl(
                    int(effective_gripper_command[0]),
                    effective_gripper_command[1],
                    0x01,
                    0,
                )
                self.get_logger().info(
                    "Sent gripper command raw=%d effective=%d effort=%d invert_command=%s invert_feedback=%s"
                    % (
                        int(command['gripper']),
                        int(effective_gripper_command[0]),
                        int(effective_gripper_command[1]),
                        self.invert_gripper_command,
                        self.invert_gripper_feedback,
                    )
                )

        with self._command_lock:
            if should_send_arm:
                self._last_arm_command = arm_command
                self._last_arm_send_time = now
            if should_send_gripper:
                self._last_gripper_command = effective_gripper_command
                self._last_gripper_send_time = now

        if (
            command['gripper'] >= self._gripper_total_width_limit_raw()
            and self.gripper_exist
            and should_send_gripper
        ):
            self.get_logger().debug(
                "Clamped gripper command to %d" % self._gripper_total_width_limit_raw()
            )

    def _send_joint_control_frames(self, arm_command, now: float):
        joint_pairs = (
            (arm_command[0], arm_command[1]),
            (arm_command[2], arm_command[3]),
            (arm_command[4], arm_command[5]),
        )
        refresh_sec = max(0.05, float(self.unchanged_joint_pair_refresh_sec))
        private_senders = (
            getattr(self.piper, "_C_PiperInterface_V2__JointCtrl_12", None),
            getattr(self.piper, "_C_PiperInterface_V2__JointCtrl_34", None),
            getattr(self.piper, "_C_PiperInterface_V2__JointCtrl_56", None),
        )

        if any(sender is None for sender in private_senders):
            self.piper.JointCtrl(*arm_command[:6])
            return

        sent_any = False
        for index, pair in enumerate(joint_pairs):
            pair_changed = pair != self._last_joint_pair_commands[index]
            refresh_due = (now - self._last_joint_pair_send_times[index]) >= refresh_sec
            if pair_changed or refresh_due:
                private_senders[index](*pair)
                self._last_joint_pair_commands[index] = pair
                self._last_joint_pair_send_times[index] = now
                sent_any = True
                time.sleep(0.001)

        if not sent_any:
            private_senders[0](*joint_pairs[0])
            self._last_joint_pair_commands[0] = joint_pairs[0]
            self._last_joint_pair_send_times[0] = now

    def _replay_latest_joint_command(self):
        if not self.GetEnableFlag():
            return

        with self._command_lock:
            if self._latest_joint_command is None:
                return
            command = copy.deepcopy(self._latest_joint_command)

        self._apply_joint_command(command)

    def joint_callback(self, joint_data):
        """Callback function for joint angles

        Args:
            joint_data (): The joint data
        """
        command = self._build_joint_command(joint_data)
        with self._command_lock:
            self._latest_joint_command = command

        if self.GetEnableFlag():
            self._apply_joint_command(command)


    def enable_callback(self, enable_flag: Bool):
        """Callback function for enabling the robotic arm

        Args:
            enable_flag (): Boolean flag
        """
        self.get_logger().info(f"Received enable flag:")
        self.get_logger().info(f"enable_flag: {enable_flag.data}")
        if enable_flag.data:
            self.__enable_flag = self._enable_arm_for_control()
            if self.gripper_exist:
                self._prepare_gripper_control(force_reset=True)
        else:
            self.__enable_flag = False
            self._can_control_prepared = False
            self.piper.DisableArm(7)
            if self.gripper_exist:
                self.piper.GripperCtrl(self._current_gripper_width_command(), 1000, 0x02, 0)

    def handle_enable_service(self, req, resp):
        """Handle enable service for the robotic arm"""
        self.get_logger().info(f"Received request: {req.enable_request}")
        enable_flag = False
        loop_flag = False
        # Set timeout duration (seconds)
        timeout = 5
        # Record the time before entering the loop
        start_time = time.time()
        while not loop_flag:
            elapsed_time = time.time() - start_time
            self.get_logger().info(f"--------------------")
            enable_list = []
            enable_list.append(self.piper.GetArmLowSpdInfoMsgs().motor_1.foc_status.driver_enable_status)
            enable_list.append(self.piper.GetArmLowSpdInfoMsgs().motor_2.foc_status.driver_enable_status)
            enable_list.append(self.piper.GetArmLowSpdInfoMsgs().motor_3.foc_status.driver_enable_status)
            enable_list.append(self.piper.GetArmLowSpdInfoMsgs().motor_4.foc_status.driver_enable_status)
            enable_list.append(self.piper.GetArmLowSpdInfoMsgs().motor_5.foc_status.driver_enable_status)
            enable_list.append(self.piper.GetArmLowSpdInfoMsgs().motor_6.foc_status.driver_enable_status)

            if req.enable_request:
                enable_flag = all(enable_list)
                if not enable_flag:
                    enable_flag = self._enable_arm_for_control(timeout_sec=0.2)
                else:
                    self._prepare_can_joint_control()
                if self.gripper_exist:
                    self._prepare_gripper_control(force_reset=not enable_flag)
            else:
                enable_flag = any(enable_list)
                self._can_control_prepared = False
                self.piper.DisableArm(7)
                if self.gripper_exist:
                    self.piper.GripperCtrl(self._current_gripper_width_command(), 1000, 0x02, 0)

            self.get_logger().info(f"Enable status: {enable_flag}")
            self.__enable_flag = enable_flag
            self.get_logger().info(f"--------------------")

            if enable_flag == req.enable_request:
                loop_flag = True
                enable_flag = True
            else:
                loop_flag = False
                enable_flag = False

            # Check if timeout duration has been exceeded
            if elapsed_time > timeout:
                self.get_logger().info(f"Timeout...")
                enable_flag = False
                loop_flag = True
                break

            time.sleep(0.5)

        resp.enable_response = enable_flag
        self.get_logger().info(f"Returning response: {resp.enable_response}")
        return resp


def main(args=None):
    rclpy.init(args=args)
    piper_single_node = PiperRosNode()
    try:
        rclpy.spin(piper_single_node)
    except KeyboardInterrupt:
        pass
    finally:
        piper_single_node.destroy_node()
        try:
            rclpy.try_shutdown()
        except Exception:
            pass
