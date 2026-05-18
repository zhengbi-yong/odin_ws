from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    node = Node(
        package="jie_octomap",
        executable="cloud_to_octomap_node",
        name="cloud_to_octomap",
        output="screen",
        parameters=[{
            "cloud_topic": "/odin1/cloud_slam",
            "resolution": 0.05,
            "max_range": 10.0,
            "frame_id": "odom",
            "octomap_topic": "/octomap",
        }]
    )
    return LaunchDescription([node])
