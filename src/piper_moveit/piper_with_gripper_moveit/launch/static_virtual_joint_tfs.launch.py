from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument


def generate_launch_description():
    # Piper is modeled as a fixed-base arm in this MoveIt package and does not
    # declare an SRDF virtual_joint, so there are no extra virtual TFs to publish.
    return LaunchDescription([DeclareLaunchArgument("link_prefix", default_value="")])
