from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 1. DEBUGGING PARAMETERS
    parameters=[{
        'frame_id':'base_footprint',
        'subscribe_depth': True,
        'subscribe_odom': True,
        'use_sim_time': True,
        # DEBUG FLAG: This forces RTAB-Map to wait if RGB and Depth timestamps don't perfectly match (crucial for simulation latency)
        'approx_sync': True, 
        'wait_for_transform': 0.2,
        # CRITICAL UPGRADE: This tells RTAB-Map to mathematically project the 3D depth points down to the floor to create a 2D map for the Nav2 Stack later
        'Grid/FromDepth': 'true', 
    }]

    # 2. TOPIC REMAPPING (Wiring the robot's eyes to the algorithm's brain)
    remappings=[
        ('rgb/image', '/rgbd_camera/image'),
        ('rgb/camera_info', '/rgbd_camera/camera_info'),
        ('depth/image', '/rgbd_camera/depth_image'),
        ('odom', '/odometry/filtered'), # Feeding it the EKF cleaned data, not raw wheels!
    ]

    return LaunchDescription([
        Node(
            package='rtabmap_slam', executable='rtabmap', output='screen',
            parameters=parameters,
            remappings=remappings,
            # DEBUG FLAG: '-d' deletes the old database on startup so you always start with a clean slate
            arguments=['-d'] 
        )
    ])
