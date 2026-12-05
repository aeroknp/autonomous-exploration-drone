# Autonomous Exploration Drone

**ROS 2 and PX4-based autonomous UAV for indoor exploration and corridor navigation.**

> **Project Context**
>
> This repository contains the autonomous exploration module developed as part of the wider **NIDAR project**. Other NIDAR modules are maintained separately and are not included, integrated, or used by this repository. This repository focuses exclusively on indoor autonomous exploration and navigation.

## Overview

The project focuses on developing an autonomous UAV capable of exploring unknown indoor environments, with particular emphasis on corridor navigation and obstacle-aware movement.

Indoor environments present unique navigation challenges, including narrow passages, obstacles, constrained manoeuvring spaces, and limited or unavailable GPS signals. The system addresses these challenges through onboard depth sensing, 3D occupancy mapping, frontier-based exploration, information-gain-based viewpoint selection, and collision-aware path planning.

Built using **ROS 2 and PX4**, the system is organised into three primary software modules:

- **Mapping and Exploration:** Constructs a 3D representation of the environment and identifies unexplored regions.
- **Path Planning:** Generates navigable paths while accounting for obstacles and clearance constraints.
- **Mission Control:** Coordinates exploration behaviour and communicates with the PX4 flight controller.

The objective is to enable autonomous exploration of unfamiliar indoor spaces without requiring a predefined map of the environment.

## System Architecture

```text
              Depth Camera
                   |
                   v
             Point Cloud
                   |
                   v
          +----------------+
          |   Mapper Node  |
          +----------------+
                   |
          +--------+---------+
          |                  |
          v                  v
     3D Occupancy       Frontier Detection
        Mapping               |
                              v
                     Viewpoint Generation
                              |
                              v
                     Information Gain
                              |
                              v
                     Optimal Viewpoints
                              |
                              v
                    +------------------+
                    | Path Planner Node|
                    +------------------+
                              |
                              v
                       Planned Path
                              |
                              v
                  +---------------------+
                  | Mission Controller |
                  +---------------------+
                              |
                              v
                       PX4 Autopilot
                              |
                              v
                         UAV Motion
                              |
                              v
                       Vehicle Odometry
```

## Core Modules

### 1. 3D Mapping and Exploration — Mapper Node

The mapper processes depth-camera point clouds and vehicle odometry to incrementally construct a 3D occupancy representation of the indoor environment using **OctoMap**.

Implemented capabilities:

- Point cloud processing and coordinate-frame transformations.
- Incremental 3D occupancy map construction.
- Frontier detection to identify boundaries between explored and unexplored regions.
- Frontier clustering to organise exploration targets.
- Candidate viewpoint generation around frontier regions.
- Information-gain-based viewpoint evaluation.
- Selection and publication of optimal exploration viewpoints.

### 2. Corridor Navigation and Path Planning — Path Planner Node

The path planner generates collision-aware paths between the UAV's current position and selected exploration viewpoints.

Particular attention is given to indoor navigation constraints, where the UAV must maintain sufficient clearance from walls, obstacles, and other occupied regions while navigating through confined spaces such as corridors.

Implemented capabilities:

- A* based path planning.
- Obstacle and clearance checking using the occupancy map.
- Safe corridor generation.
- Path smoothing and densification.
- Monitoring existing paths for newly detected obstacles.

### 3. Autonomous Mission Control — Mission Controller Node

The mission controller coordinates the exploration process and interfaces with the PX4 flight controller through ROS 2 topics.

Implemented capabilities:

- Autonomous takeoff and initial stabilisation.
- Hover stabilisation.
- Exploration viewpoint selection and execution.
- Path-following control.
- Recovery behaviour through rotational scanning.
- PX4 Offboard control interface.
- Mission-state management.

## Software Stack

| Component | Technology |
|---|---|
| Operating System | Ubuntu 24.04 |
| Middleware | ROS 2 Jazzy |
| Flight Controller | PX4 |
| Programming Language | C++ |
| 3D Occupancy Mapping | OctoMap |
| Path Planning | A* |
| Simulation | Gazebo |
| Ground Control Station | QGroundControl |
| Build System | CMake / colcon |

## Repository Structure

```text
autonomous-exploration-drone/
└── src/
    └── exploration/
        ├── include/
        │   └── exploration/
        │       ├── astar.hpp
        │       ├── clearance.hpp
        │       ├── constants.hpp
        │       ├── frontier.hpp
        │       ├── frontier_clustering.hpp
        │       ├── frontier_detector.hpp
        │       ├── information_gain.hpp
        │       ├── map_manager.hpp
        │       ├── path_smoother.hpp
        │       ├── safe_corridor.hpp
        │       └── viewpoint_generation.hpp
        ├── src/
        │   ├── mapper_node.cpp
        │   ├── path_planner_node.cpp
        │   ├── mission_controller_node.cpp
        │   └── ...
        ├── rviz/
        │   └── nidar.rviz
        ├── CMakeLists.txt
        └── package.xml
```

*Local simulation startup scripts and launch configurations are intentionally excluded from version control.*

## Installation and Build

### Prerequisites

- Ubuntu 24.04
- ROS 2 Jazzy
- PX4 Autopilot
- `px4_msgs`
- Gazebo and ROS-Gazebo integration packages
- OctoMap and its ROS integration packages
- OpenMP-enabled C++ compiler
- QGroundControl

### Build Instructions

Clone the repository:

```bash
git clone <repository-url>
cd autonomous-exploration-drone
```

Source ROS 2:

```bash
source /opt/ros/jazzy/setup.bash
```

Install package dependencies:

```bash
rosdep install --from-paths src --ignore-src -r -y
```

Build the workspace:

```bash
colcon build --packages-select exploration
```

Source the workspace:

```bash
source install/setup.bash
```

## Simulation and Execution

The autonomous exploration system is designed to operate in indoor environments using PX4 Software-in-the-Loop (SITL), Gazebo, and ROS 2.

### 1. Launching the Simulation Environment

Start the PX4 SITL simulation with the desired indoor Gazebo world and the configured UAV model.

The UAV should be spawned at the appropriate initial position and orientation within the environment.

Wait for Gazebo and PX4 SITL to initialise completely before proceeding.

### 2. Establishing PX4–ROS 2 Communication

Start the Micro XRCE-DDS Agent to establish communication between PX4 and ROS 2:

```bash
MicroXRCEAgent udp4 -p 8888
```

Launch QGroundControl to monitor the simulated vehicle and its flight-controller status.

### 3. Starting the ROS-Gazebo Bridge

Establish the required communication between Gazebo and ROS 2 using the parameter bridge.

The bridge should provide:

- Simulation clock (`/clock`).
- Depth-camera point cloud (`/depth_camera/points`).
- Camera image data.

### 4. Launching RViz2

Start RViz2 using the exploration package's RViz configuration.

RViz2 provides visualisation of the 3D occupancy map and exploration-related data published by the ROS 2 nodes.

### 5. Starting the Exploration Nodes

Build the workspace and source the required ROS 2 and PX4 message workspaces. Start the three nodes in separate terminals:

**Mapper Node**

```bash
ros2 run exploration mapper_node --ros-args -p use_sim_time:=true
```

**Path Planner Node**

```bash
ros2 run exploration path_planner_node --ros-args -p use_sim_time:=true
```

**Mission Controller Node**

```bash
ros2 run exploration mission_controller_node --ros-args -p use_sim_time:=true
```

Ensure that the nodes are running and that the required sensor, odometry, mapping, planning, and PX4 communication topics are available.

### 6. Running Autonomous Exploration

Once the simulation environment, communication bridge, visualisation, and exploration nodes are initialised, the system is ready for autonomous exploration.

The mission controller coordinates the exploration process using viewpoints generated by the mapper and paths computed by the path planner.

The UAV uses the resulting navigation commands to explore the indoor environment while accounting for obstacles and available clearance.

## Development Status

The repository contains the core software modules for indoor autonomous exploration, including 3D mapping, frontier-based exploration, viewpoint selection, path planning, and PX4-based mission control.

Development and integration of additional mission behaviours are ongoing. Not all mission states and behaviours are currently implemented.

## Project Scope

This repository focuses on **autonomous indoor exploration and corridor navigation**.

It covers the exploration, mapping integration, navigation, and vehicle-control software developed within this scope. Other independently developed NIDAR modules are outside the scope of this repository.
