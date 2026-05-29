from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_rsp_launch


def generate_launch_description():
    link_prefix = LaunchConfiguration("link_prefix")
    moveit_config = (
        MoveItConfigsBuilder("piper", package_name="piper_with_gripper_moveit")
        .robot_description(file_path="config/piper.urdf.xacro", mappings={"prefix": link_prefix})
        .robot_description_semantic(file_path="config/piper.srdf", mappings={"prefix": link_prefix})
        .to_moveit_configs()
    )
    launch_description = LaunchDescription([DeclareLaunchArgument("link_prefix", default_value="")])
    for entity in generate_rsp_launch(moveit_config).entities:
        launch_description.add_entity(entity)
    return launch_description
