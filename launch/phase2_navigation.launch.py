import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_dir = get_package_share_directory('agv_perception')
    
    # 1. Force the CycloneDDS limit so Nav2 doesn't crash
    dds_config = SetEnvironmentVariable(
        'CYCLONEDDS_URI', 
        'file:///home/vaibhav/cyclonedds.xml'
    )

    # 2. Launch the Nav2 Stack
    nav2_launch_file = os.path.join(pkg_dir, 'launch', 'nav2_launch.py')
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch_file)
    )

    # 3. Launch Mission Control (RViz)
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    return LaunchDescription([
        dds_config,
        nav2,
        rviz
    ])
