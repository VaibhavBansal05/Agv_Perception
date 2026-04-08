import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch_ros.actions import Node, SetParameter
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_dir = get_package_share_directory('agv_perception')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    slam_toolbox_dir = get_package_share_directory('slam_toolbox')

    # 1. Force CycloneDDS limits
    dds_config = SetEnvironmentVariable('CYCLONEDDS_URI', 'file:///home/vaibhav/cyclonedds.xml')

    # 2. FORCE GLOBAL SIMULATION TIME
    sim_time_param = SetParameter(name='use_sim_time', value=True)

    # 3. Live SLAM Toolbox (Direct Node to guarantee parameter injection)
    slam_params_file = os.path.join(slam_toolbox_dir, 'config', 'mapper_params_online_async.yaml')
    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            slam_params_file,
            {
                'use_sim_time': True,
                'base_frame': 'base_footprint',
                'odom_frame': 'odom',
                'map_frame': 'map',
                'scan_topic': '/scan',
                'transform_timeout': 0.5 # Gives Gazebo's bridge time to catch up
            }
        ]
    )

    # 4. Nav2 Navigation Stack
    nav2_params = os.path.join(pkg_dir, 'config', 'nav2_params.yaml')
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'params_file': nav2_params
        }.items()
    )

    # 5. Mission Control (RViz)
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen'
    )

    return LaunchDescription([
        dds_config,
        sim_time_param,
        slam,
        navigation,
        rviz
    ])
