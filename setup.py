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
            'fusion_node = agv_perception.fusion_node:main'
        ],
    },
)
