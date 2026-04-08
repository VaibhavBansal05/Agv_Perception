import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable
from launch_ros.actions import Node, SetParameter
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_dir = get_package_share_directory('agv_perception')
    nav2_dir = get_package_share_directory('nav2_bringup')
    slam_dir = get_package_share_directory('slam_toolbox')

    world_file = os.path.join(pkg_dir, 'worlds', 'sar_maze.sdf')
    nav2_params = os.path.join(pkg_dir, 'config', 'nav2_params.yaml')

    sim_time = SetParameter(name='use_sim_time', value=True)
    dds_config = SetEnvironmentVariable('CYCLONEDDS_URI', 'file:///home/vaibhav/cyclonedds.xml')

    gazebo = ExecuteProcess(cmd=['ign', 'gazebo', '-r', world_file], additional_env={'QT_QPA_PLATFORM': 'xcb'}, output='screen')

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'use_sim_time': True}],
        arguments=[
                   '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
                   '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
                   '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
                   '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                   '/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
                   '/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V'], output='screen')

    tf_lidar = Node(package='tf2_ros', executable='static_transform_publisher',
        parameters=[{'use_sim_time': True}],
        arguments=['--x', '0.1', '--y', '0', '--z', '0.15', '--roll', '0', '--pitch', '0', '--yaw', '0', '--frame-id', 'base_footprint', '--child-frame-id', 'agv_robot/chassis/lidar_sensor'])

    tf_imu = Node(package='tf2_ros', executable='static_transform_publisher',
        parameters=[{'use_sim_time': True}],
        arguments=['--x', '0', '--y', '0', '--z', '0.1', '--roll', '0', '--pitch', '0', '--yaw', '0', '--frame-id', 'base_footprint', '--child-frame-id', 'agv_robot/chassis/imu_sensor'])

    slam_params = os.path.join(slam_dir, 'config', 'mapper_params_online_async.yaml')
    slam = Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox', output='screen',
        parameters=[slam_params, {
            'use_sim_time': True, 
            'base_frame': 'base_footprint', 
            'odom_frame': 'odom', 
            'map_frame': 'map', 
            'scan_topic': '/scan', 
            'transform_timeout': 1.0
        }])

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_dir, 'launch', 'navigation_launch.py')),
        launch_arguments={'use_sim_time': 'true', 'params_file': nav2_params}.items())

    rviz = Node(package='rviz2', executable='rviz2', output='screen')

    return LaunchDescription([dds_config, sim_time, gazebo, bridge, tf_lidar, tf_imu, slam, navigation, rviz])
