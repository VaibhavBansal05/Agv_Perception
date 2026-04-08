# Autonomous Mobile Robot (AMR) Exploration Pipeline

## Overview

This project implements a complete autonomous exploration and mapping stack for a differential-drive Autonomous Guided Vehicle (AGV) using ROS 2 Humble and Gazebo. The robot is capable of spawning in an unknown, complex labyrinth, mapping the environment in real-time using SLAM, and autonomously navigating toward unexplored frontiers until the entire area is fully mapped — without any human intervention.

**Full Autonomous Run (7.5 Minutes)**
> 📹 *[Insert your 7.5-minute final run video or a sped-up GIF here]*

---

## Tech Stack

| Layer | Tool |
|---|---|
| **Framework** | ROS 2 (Humble) |
| **Simulation** | Gazebo (Ignition) |
| **Mapping** | SLAM Toolbox (Online Asynchronous) |
| **Navigation** | Nav2 (DWB Local Planner, Behavior Trees) |
| **Exploration** | `explore_lite` (Frontier-Based) |
| **Languages** | Python, C++, XML/SDF |

---

## Development Phases & Architecture

### Phase 1: Kinematics and Environment Design

> 📹 *[https://youtu.be/j6G66rIvci8]*

The project began with constructing a custom 10×10 meter "Snake Labyrinth" in Gazebo (`sar_maze.sdf`) to test complex pathfinding. The AGV was engineered with a custom URDF/SDF utilizing the `DiffDrive` plugin.

**Challenge:** Early iterations produced a severely fractured, sharded map on every turn. The root cause was a mathematical desynchronization between the physics engine and odometry: the `DiffDrive` plugin had `<wheel_separation>` set to `0.4 m`, while the actual chassis joints (`left_wheel_joint`, `right_wheel_joint`) were placed at `Y = ±0.18 m` — a true wheelbase of `0.36 m`. When the robot physically turned 90°, the odometry math calculated only ~80° of rotation. SLAM Toolbox, trusting the bad odometry, stamped every laser scan at the wrong angle, shattering the occupancy grid.

**Solution:** Surgically corrected `sar_maze.sdf` to `<wheel_separation>0.36</wheel_separation>`. Map shearing resolved immediately.

---

### Phase 2: Sensor Configuration & SLAM

> 📹 *[https://youtu.be/SPcYPO6hLzk]*

The perception stack relies on a 360-degree LiDAR (`gpu_lidar`) and an IMU.

**Challenge — RGB-D Architecture (Abandoned):** The initial perception stack used an RGB-D camera piped through `depthimage_to_laserscan`. Two compounding flaws made this unworkable:

1. **The Blind Turn:** The camera had only a 60° FOV. Mid-turn, it faced a featureless wall, lost all geographic anchors, and fell back entirely on wheel odometry — which was corrupted by Gazebo floor slip.
2. **The 1-Pixel Beam:** The conversion node extracted a single horizontal row of pixels. Any fractional chassis pitch caused the beam to shoot into the floor or above the walls, blinding SLAM entirely.

Attempted mitigations (widening to 120° FOV, `scan_height: 20` to average 20 pixel rows) reduced but could not eliminate the failures. The deeper issue was hardware: a single laptop CPU cannot concurrently run 3D physics, process 30 Hz depth-camera point clouds, execute matrix-heavy SLAM, and run Nav2. The control loop collapsed from 20 Hz to **1.3 Hz**, causing all sensor timestamps to arrive stale and triggering `TF_OLD_DATA` rejections across the board.

A further complication: the `ros2 daemon` survived `Ctrl+C` kills in RAM, replaying 1,500-second-old TF data into fresh SLAM sessions on every relaunch.

**Solution — Sensor Pivot & Nuclear Reset:**
- Executed a full environment wipe: `pkill -9 -f ros2`, `ros2 daemon stop`, deleted `build/` and `install/` directories
- Replaced the RGB-D camera with a **360° `gpu_lidar`** (8.0 m range, `Z = 0.3 m` mount height to clear internal walls)
- This bypassed the `depthimage_to_laserscan` compute node entirely, restoring a stable **20 Hz** control loop

**Challenge — The "Locked Room" (Environment Redesign):** After the LiDAR swap, `explore_lite` immediately printed `All frontiers traversed` without the robot moving. The 10 m LiDAR range exceeded the 8×8 m U-shaped maze; the robot mapped the entire enclosure on frame 1, leaving zero unknown pixels for the frontier algorithm to target.

**Solution:** Redesigned `sar_maze.sdf` into a **"Blind Snake Labyrinth"** — solid, sight-blocking internal walls force the robot to physically drive through a zigzag corridor sequence to reveal each new section, creating a continuous stream of frontiers throughout the run.

---

### Phase 3: Nav2 Pathfinding & Costmap Tuning

The navigation stack uses Nav2 with a DWB Local Planner.

**Challenge — Costmap Overlap:** The default `inflation_radius` of `0.55 m` in both `local_costmap` and `global_costmap` caused invisible safety bubbles from opposing walls and clutter pillars to overlap completely in the labyrinth's narrow corridors. Nav2's global planner evaluated every available pixel as "lethal" and aborted rather than attempt a route it calculated as impossible.

**Challenge — TF Tree Conflict:** An earlier attempt to fix wheel-slip by injecting a Ground Truth `OdometryPublisher` plugin caused a separate issue: both the `OdometryPublisher` and the existing `DiffDrive` plugin published to the `base_footprint → odom` transform simultaneously. The robot mathematically teleported between two coordinates ~50 times per second, producing duplicate overlapping maps in RViz and continuous `TF_OLD_DATA` warnings. Fix: removed the Ground Truth plugin, restoring single-source odometry to `DiffDrive`.

**Solution (Costmap):** Tuned `nav2_params.yaml`:
- Shrank `robot_radius` to its exact physical limits (`0.15 m`)
- Dropped `inflation_radius` to `0.15 m` with `cost_scaling_factor: 1.0` in both costmaps
- Throttled `max_vel_theta` to `0.15 rad/s` to ensure adequate CPU time for sensor processing during blind corners

---

### Phase 4: Frontier-Based Autonomous Exploration

> 📹 *[https://youtu.be/SPcYPO6hLzk]*

The final layer introduces fully autonomous decision-making using `explore_lite`. The algorithm continuously evaluates the SLAM map to identify **frontiers** — boundaries between known free space and unknown space — and commands Nav2 to navigate toward them.

**Key Configuration:**
- `progress_timeout` → `60.0 s` — allows the Nav2 planner sufficient time to calculate complex routes through the zigzag labyrinth
- `potential_scale` → `3.0` — heavily weights unexplored regions for more aggressive area clearance

---

## Installation & Usage

### Prerequisites

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Ignition

### 1. Build the Workspace

```bash
mkdir -p ~/perception_ws/src
cd ~/perception_ws/src
# Clone repository here
cd ~/perception_ws
colcon build --symlink-install
source install/setup.bash
```

### 2. Launch the Simulation

Launches the physics engine, robot state publishers, SLAM Toolbox, and Nav2 servers:

```bash
ros2 launch agv_perception master_exploration.launch.py
```

### 3. Execute Autonomous Exploration

In a new terminal, initiate the frontier exploration node:

```bash
source ~/perception_ws/install/setup.bash
ros2 run explore_lite explore --ros-args \
  -p use_sim_time:=true \
  -p robot_base_frame:=base_footprint \
  -r costmap:=map \
  -p visualize:=true \
  -p progress_timeout:=60.0 \
  -p potential_scale:=3.0
```

---

## Repository Structure

```
perception_ws/
├── src/
│   └── agv_perception/
│       ├── launch/
│       │   └── master_exploration.launch.py
│       ├── config/
│       │   └── nav2_params.yaml
│       ├── worlds/
│       │   └── sar_maze.sdf
│       └── urdf/
│           └── agv.urdf.xacro
```

