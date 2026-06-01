from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import os

os.environ["RCUTILS_COLORIZED_OUTPUT"] = "1"   # 强制彩色日志

def generate_launch_description():
    log_level_arg = DeclareLaunchArgument(
        'log_level',
        default_value='info',
        description='Logging level (debug, info, warn, error, fatal).'
    )
    respawn_arg = DeclareLaunchArgument(
        'respawn',
        default_value='true',
        description='Automatically restart the Piper node if it exits unexpectedly.'
    )
    respawn_delay_arg = DeclareLaunchArgument(
        'respawn_delay',
        default_value='2.0',
        description='Delay in seconds before respawning the Piper node.'
    )
    # Declare the launch arguments
    can_port_arg = DeclareLaunchArgument(
        'can_port',
        default_value='can0',
        description='CAN port to be used by the Piper node.'
    )
    auto_enable_arg = DeclareLaunchArgument(
        'auto_enable',
        default_value='false',
        description='Automatically enable the Piper node.'
    )

    rviz_ctrl_flag_arg = DeclareLaunchArgument(
        'rviz_ctrl_flag',
        default_value='false',
        description='Start rviz flag.'
    )

    gripper_exist_arg = DeclareLaunchArgument(
        'gripper_exist',
        default_value='true',
        description='gripper'
    )

    gripper_val_mutiple_arg = DeclareLaunchArgument(
        'gripper_val_mutiple',
        default_value='2',
        description='gripper'
    )

    invert_gripper_command_arg = DeclareLaunchArgument(
        'invert_gripper_command',
        default_value='false',
        description='Invert gripper open/close direction for reversed hardware mounting.'
    )
    invert_gripper_feedback_arg = DeclareLaunchArgument(
        'invert_gripper_feedback',
        default_value='false',
        description='Invert gripper feedback decoding when the reported stroke direction is reversed.'
    )
    start_sdk_gripper_limit_arg = DeclareLaunchArgument(
        'start_sdk_gripper_limit',
        default_value='false',
        description='Enable Piper SDK gripper software range limiting.'
    )
    sdk_gripper_limit_min_m_arg = DeclareLaunchArgument(
        'sdk_gripper_limit_min_m',
        default_value='0.0',
        description='Minimum total gripper opening width in meters for SDK software limiting.'
    )
    sdk_gripper_limit_max_m_arg = DeclareLaunchArgument(
        'sdk_gripper_limit_max_m',
        default_value='0.07',
        description='Maximum total gripper opening width in meters for SDK software limiting.'
    )
    gripper_total_width_limit_m_arg = DeclareLaunchArgument(
        'gripper_total_width_limit_m',
        default_value='0.07',
        description='Local driver clamp for total gripper opening width in meters.'
    )
    send_zero_pose_after_exit_teach_arg = DeclareLaunchArgument(
        'send_zero_pose_after_exit_teach',
        default_value='false',
        description='After exiting teach mode, send one zero pose to realign the arm-mounted camera.'
    )
    can_loss_grace_sec_arg = DeclareLaunchArgument(
        'can_loss_grace_sec',
        default_value='0.75',
        description='Seconds of failed Piper CAN health checks tolerated before shutting down.'
    )

    command_topic_arg = DeclareLaunchArgument(
        'command_topic',
        default_value='/joint_command',
        description='JointState command topic consumed by the Piper hardware node.'
    )

    # Define the node
    piper_node = Node(
        package='piper',
        executable='piper_single_ctrl',
        name='piper_ctrl_single_node',
        output='screen',
        respawn=LaunchConfiguration('respawn'),
        # launch_ros evaluates respawn_delay numerically inside ExecuteLocal, so a
        # LaunchConfiguration substitution raises a TypeError when the node exits.
        respawn_delay=2.0,
        ros_arguments=['--log-level', LaunchConfiguration('log_level')],
        parameters=[{
            'can_port': LaunchConfiguration('can_port'),
            'auto_enable': LaunchConfiguration('auto_enable'),
            'gripper_val_mutiple': LaunchConfiguration('gripper_val_mutiple'),
            'gripper_exist': LaunchConfiguration('gripper_exist'),
            'invert_gripper_command': LaunchConfiguration('invert_gripper_command'),
            'invert_gripper_feedback': LaunchConfiguration('invert_gripper_feedback'),
            'start_sdk_gripper_limit': LaunchConfiguration('start_sdk_gripper_limit'),
            'sdk_gripper_limit_min_m': LaunchConfiguration('sdk_gripper_limit_min_m'),
            'sdk_gripper_limit_max_m': LaunchConfiguration('sdk_gripper_limit_max_m'),
            'gripper_total_width_limit_m': LaunchConfiguration('gripper_total_width_limit_m'),
            'send_zero_pose_after_exit_teach': LaunchConfiguration('send_zero_pose_after_exit_teach'),
            'can_loss_grace_sec': LaunchConfiguration('can_loss_grace_sec'),
        }],
        remappings=[
            ('joint_ctrl_single', LaunchConfiguration('command_topic')),
            ('joint_states_single', '/joint_states'),
            ('joint_states_feedback', '/joint_states_feedback'),
        ]
    )

    # Return the LaunchDescription
    return LaunchDescription([
        log_level_arg,
        respawn_arg,
        respawn_delay_arg,
        can_port_arg,
        auto_enable_arg,
        gripper_exist_arg,
        gripper_val_mutiple_arg,
        invert_gripper_command_arg,
        invert_gripper_feedback_arg,
        start_sdk_gripper_limit_arg,
        sdk_gripper_limit_min_m_arg,
        sdk_gripper_limit_max_m_arg,
        gripper_total_width_limit_m_arg,
        send_zero_pose_after_exit_teach_arg,
        can_loss_grace_sec_arg,
        command_topic_arg,
        piper_node
    ])
