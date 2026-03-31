# Autonomous AGV 3D Perception Stack 

[![ROS 2](https://img.shields.io/badge/ROS_2-Humble-blue.svg)](https://docs.ros.org/en/humble/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Ignition_Fortress-orange.svg)](https://gazebosim.org/home)
[![YOLOv8](https://img.shields.io/badge/YOLO-v8n-yellow.svg)](https://github.com/ultralytics/ultralytics)

## Overview
This repository contains a real-time 3D perception and sensor fusion pipeline developed for autonomous ground vehicles (AGVs). It bridges Gazebo Ignition simulations with ROS 2, utilizing an RGB-D camera feed to perform real-time object detection via YOLOv8 and projecting those 2D pixel coordinates into 3D real-world space using the Pinhole Camera Model.

*Developed as a portfolio project for the Computer Vision Internship at AIRL, IISc Bangalore.*

## System Architecture
1. **Simulation Environment:** Custom Gazebo Ignition world featuring an active RGB-D sensor.
2. **2D Perception Node (`yolo_node.py`):** Subscribes to `/rgbd_camera/image`, runs YOLOv8 inference via OpenCV bridge, and publishes annotated frames.
3. **Sensor Fusion Node (`fusion_node.py`):** Synchronizes YOLO bounding box centroids $(u, v)$ with the active infrared `/rgbd_camera/depth_image`. Applies camera intrinsic math to calculate exact target distance and lateral offset $(X, Y, Z)$ relative to the robot's optical frame.

## Core Dependencies
* Ubuntu 22.04 LTS
* ROS 2 Humble
* Gazebo Ignition (Fortress)
* `ros-humble-ros-gz` (Ignition Bridge)
* Python 3.10, PyTorch, Ultralytics YOLOv8, OpenCV, `cv_bridge` (NumPy < 2.0)

## Execution
```bash
# 1. Launch the Simulation Environment
ign gazebo src/agv_perception/worlds/rgbd_camera.sdf

# 2. Start the ROS-Ignition Bridge
ros2 run ros_gz_bridge parameter_bridge /rgbd_camera/image@sensor_msgs/msg/Image[ignition.msgs.Image /rgbd_camera/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image /rgbd_camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo

# 3. Launch the Perception Stack
ros2 run agv_perception yolo_node
ros2 run agv_perception fusion_node
