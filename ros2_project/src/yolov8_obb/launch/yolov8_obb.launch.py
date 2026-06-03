from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    return LaunchDescription([
        Node(
            package='yolov8_obb',
            executable='yolov8_obb_publisher.py',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
        Node(
            package='yolov8_obb',
            executable='detection_to_3d.py',
            output='screen',
            parameters=[
                {'use_sim_time': True},
                {'table_height': 1.05},
            ],
        ),
    ])
