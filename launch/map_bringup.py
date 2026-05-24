from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    map_yaml = "/home/yangxuan/ros_map_test/maps/arena.yaml"

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[{
            "yaml_filename": map_yaml,
            "topic_name": "map",
            "frame_id": "map",
        }],
    )

    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_map",
        output="screen",
        parameters=[{
            "autostart": True,
            "node_names": ["map_server"],
            "bond_timeout": 4.0,
        }],
    )

    return LaunchDescription([
        map_server,
        lifecycle_manager,
    ])
    
