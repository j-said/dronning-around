"""Maze world, iris with 2D LiDAR, SITL, slam_toolbox, RViz."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

COURSEWORK = Path(__file__).resolve().parents[1]
VARIANT = COURSEWORK / "config" / "variant_21.yaml"
SLAM_PARAMETERS = COURSEWORK / "config" / "slam_toolbox.yaml"
RVIZ_CONFIG = COURSEWORK / "rviz" / "course.rviz"


def include(
    package: str,
    launch_file: str,
    arguments: dict[str, str],
    condition: IfCondition | None = None,
) -> IncludeLaunchDescription:
    path = Path(get_package_share_directory(package), "launch", launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)),
        launch_arguments=arguments.items(),
        condition=condition,
    )


def generate_launch_description() -> LaunchDescription:
    variant = yaml.safe_load(VARIANT.read_text())
    world_name = variant["world"]
    start_x, start_y = variant["start"]
    world = Path(
        get_package_share_directory("ardupilot_gz_gazebo"),
        "worlds",
        f"{world_name}.sdf",
    )
    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")

    gz_server = include(
        "ros_gz_sim", "gz_sim.launch.py", {"gz_args": f"-v4 -s -r {world}"}
    )
    gz_gui = include(
        "ros_gz_sim", "gz_sim.launch.py", {"gz_args": "-v4 -g"}, IfCondition(gui)
    )

    robot = include(
        "ardupilot_gz_bringup",
        "robots/iris_lidar.launch.py",
        {
            "world_name": world_name,
            "lidar_dim": "2",
            "x": str(start_x),
            "y": str(start_y),
        },
    )

    slam = include(
        "slam_toolbox",
        "online_async_launch.py",
        {"slam_params_file": str(SLAM_PARAMETERS), "use_sim_time": "true"},
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", str(RVIZ_CONFIG)],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(rviz),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gui", default_value="true", description="Gazebo GUI"
            ),
            DeclareLaunchArgument("rviz", default_value="true", description="RViz"),
            gz_server,
            gz_gui,
            robot,
            slam,
            rviz_node,
        ]
    )
