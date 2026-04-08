from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    
    # 1. The Visual Cortex (OpenCV)
    target_detector = Node(
        package='agv_perception',
        executable='target_detector',
        output='screen'
    )

    # 2. The Autopilot Commander
    target_pursuit = Node(
        package='agv_perception',
        executable='target_pursuit',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    return LaunchDescription([
        target_detector,
        target_pursuit
    ])
