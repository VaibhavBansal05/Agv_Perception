import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'agv_perception'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        
        # --- THE THREE FOLDERS ROS 2 NEEDS TO COPY ---
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml'))),
        (os.path.join('share', package_name, 'maps'), glob(os.path.join('maps', '*'))),
        (os.path.join('share', package_name, 'worlds'), glob(os.path.join('worlds', '*.sdf'))),
        # ---------------------------------------------
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='vaibhav',
    maintainer_email='vaibhavkrishnabansal@gmail.com',
    description='AIRL Perception System',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'yolo_node = agv_perception.yolo_node:main',
            'fusion_node = agv_perception.fusion_node:main',
            'control_node = agv_perception.control_node:main',
            'mover = agv_perception.mover_node:main',
            'target_detector = agv_perception.target_detector:main',
            'target_pursuit = agv_perception.target_pursuit:main',
        ],
    },
)
