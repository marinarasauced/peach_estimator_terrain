
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def _node(context: LaunchContext) -> list:
    """
    Resolve the config file path and construct the peach_estimators_terrain node action.
    """
    config = LaunchConfiguration("config").perform(context=context)
    if not os.path.isabs(config):
        config = os.path.join(get_package_share_directory("peach_estimators_terrain"), "config", f"{config}.yaml")
    namespace = LaunchConfiguration("namespace").perform(context=context).strip("/")
    return [
        Node(
            package="peach_estimators_terrain",
            executable="terrain",
            name="peach_estimators_terrain",
            namespace=namespace,
            output="screen",
            parameters=[config],
        ),
    ]


def generate_launch_description():
    """
    Return the launch description for the terrain estimator node.
    """
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                name="config",
                default_value="unitree_go2",
                description="config name or parameter file path",
            ),
            DeclareLaunchArgument(
                name="namespace",
                default_value="",
                description="optional ROS 2 namespace for the terrain estimator node",
            ),
            DeclareLaunchArgument(
                name="use_sim_time",
                default_value="false",
                description="use /clock time in the estimator (set true with newtonian, whose message stamps are in /clock time)",
            ),
            SetParameter(
                name="use_sim_time",
                value=LaunchConfiguration("use_sim_time"),
            ),
            OpaqueFunction(
                function=_node
            ),
        ]
    )
