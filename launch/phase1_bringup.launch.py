import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_dir = get_package_share_directory('agv_perception')
    world_file = os.path.join(pkg_dir, 'worlds', 'sar_maze.sdf')
    ekf_config = os.path.join(pkg_dir, 'config', 'ekf.yaml')

    # 1. Gazebo
    gazebo = ExecuteProcess(
        cmd=['ign', 'gazebo', '-r', world_file],
        additional_env={'QT_QPA_PLATFORM': 'xcb'},
        output='screen'
    )

    # 2. The Mega-Bridge (Explicit Sim Time)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'use_sim_time': True}],
        arguments=[
            '/rgbd_camera/image@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/rgbd_camera/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/rgbd_camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
            '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            '/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU'
        ],
        output='screen'
    )

    # 3. Spatial Mapper (Explicit Sim Time)
    laser = Node(
        package='depthimage_to_laserscan',
        executable='depthimage_to_laserscan_node',
        parameters=[{'use_sim_time': True}],
        remappings=[
            ('depth', '/rgbd_camera/depth_image'),
            ('depth_camera_info', '/rgbd_camera/camera_info'),
            ('scan', '/scan')
        ],
        output='screen'
    )

    # 4. TF Skeleton Bones (Explicit Sim Time)
    tf_camera = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        parameters=[{'use_sim_time': True}],
        arguments=['--x', '0.2', '--y', '0', '--z', '0.1', '--roll', '0', '--pitch', '0', '--yaw', '0', '--frame-id', 'base_footprint', '--child-frame-id', 'camera_depth_frame']
    )
    
    tf_imu = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        parameters=[{'use_sim_time': True}],
        arguments=['--x', '0', '--y', '0', '--z', '0.1', '--roll', '0', '--pitch', '0', '--yaw', '0', '--frame-id', 'base_footprint', '--child-frame-id', 'agv_robot/chassis/imu_sensor']
    )

    # 5. EKF Sensor Fusion (THE CRITICAL FIX: Forcing Sim Time past the YAML file)
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        parameters=[ekf_config, {'use_sim_time': True}],
        output='screen'
    )

    return LaunchDescription([
        gazebo,
        bridge,
        laser,
        tf_camera,
        tf_imu,
        ekf
    ])
