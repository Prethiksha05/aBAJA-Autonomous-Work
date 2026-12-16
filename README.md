# 🚙 aBAJA Autonomous Systems – 2026

### Autonomous Vehicle Development | ROS 2 | Sensor Integration | Perception | Vehicle Control

An autonomous vehicle development project focused on building and integrating intelligent autonomous driving capabilities for the **SAEINDIA aBAJA 2026** competition.

This repository contains the autonomous systems development work, including sensor integration, environmental perception, obstacle detection, autonomous decision-making, vehicle control interfaces, and ROS 2-based communication.

---

## 📌 Project Overview

The aBAJA Autonomous Systems project focuses on converting an electric BAJA vehicle into an autonomous vehicle capable of sensing its surroundings, identifying obstacles, making driving decisions, and executing vehicle control commands.

The system is developed using a modular architecture where different autonomous subsystems communicate through ROS 2.

The major objectives include:

- Real-time environmental perception.
- Object and road-sign detection.
- LiDAR-based path planning.
- Radar-based static obstacle detection.
- Autonomous Emergency Braking (AEB).
- Lane Keeping Assistance (LKA).
- Adaptive Cruise Control (ACC).
- Drive-by-Wire (DBW) integration.
- Steering-by-Wire (SBW) and Throttle-by-Wire (TBW) interfaces.

## 🎯 Key Autonomous Features

### 1. Environmental Perception

The perception system processes information from vehicle sensors to understand the surrounding environment.

- Camera-based environmental monitoring.
- Object detection using YOLO-based deep learning.
- Road-sign recognition.
- Real-time detection and classification.
- Bounding-box-based object visualization.

### 2. LiDAR-Based Path Planning

LiDAR is used to understand the surrounding environment and support autonomous path planning.

**Sensor:** RPLIDAR A2 / RPLIDAR V2

Key functions:
- Laser scan acquisition.
- Obstacle distance measurement.
- Environmental scanning.
- ROS 2 LaserScan data processing.
- Path planning based on LiDAR information.

The LiDAR scan data is published through the ROS 2 `/scan` topic.

### 3. Radar-Based Obstacle Detection

Radar integration supports static obstacle detection.

Key functions:
- Radar data acquisition.
- Static obstacle identification.
- Obstacle information processing.
- Providing obstacle information to the autonomous system.

### 4. Autonomous Emergency Braking (AEB)

AEB is designed to detect potential collision situations and initiate braking when required.

Key functions:
- Obstacle distance monitoring.
- Relative motion and collision-risk evaluation.
- Time-to-Collision (TTC) estimation.
- Braking decision generation.
- Communication with vehicle control interfaces.

### 5. Lane Keeping Assistance (LKA)

LKA supports maintaining the vehicle within the detected driving lane.

Key functions:
- Lane information processing.
- Lane-position monitoring.
- Lane deviation assessment.
- Steering assistance.

### 6. Adaptive Cruise Control (ACC)

ACC supports maintaining a safe following distance from a vehicle or obstacle ahead.

Key functions:
- Distance monitoring.
- Relative-speed evaluation.
- Following-distance management.
- Speed-control decision generation.

### 7. Drive-by-Wire Integration

The vehicle control architecture provides communication interfaces between autonomous decision-making modules and vehicle control systems.

Major interfaces:

- Drive-by-Wire (DBW)
- Steering-by-Wire (SBW)
- Throttle-by-Wire (TBW)
- Control command communication
- Vehicle status monitoring

---

## 🏗️ System Architecture

The autonomous vehicle system follows a modular architecture consisting of sensor acquisition, perception, decision-making, planning, and vehicle control.

```mermaid
flowchart TD
    A[Sensor Layer] --> B[ROS 2 Communication]

    A --> A1[Camera]
    A --> A2[LiDAR]
    A --> A3[Radar]

    B --> C[Perception Layer]

    C --> C1[Object Detection]
    C --> C2[Road Sign Detection]
    C --> C3[Obstacle Detection]

    C --> D[Autonomous Decision Layer]

    D --> D1[AEB]
    D --> D2[LKA]
    D --> D3[ACC]

    D --> E[Planning and Control]

    E --> E1[LiDAR-Based Path Planning]
    E --> E2[Control Command Generation]

    E --> F[Vehicle Control Interfaces]

    F --> F1[DBW]
    F --> F2[SBW]
    F --> F3[TBW]
```

### How the System Works

**Step 1 – Sensor Data Acquisition**

Camera, LiDAR, and radar sensors collect information from the vehicle's surroundings.

**Step 2 – ROS 2 Communication**

Sensor information is transmitted between autonomous modules using ROS 2 topics and custom message interfaces.

**Step 3 – Perception Processing**

The perception system processes sensor information to identify objects, road signs, and obstacles.

**Step 4 – Autonomous Decision-Making**

The autonomous modules evaluate the surrounding environment and generate decisions for braking, steering assistance, and speed control.

**Step 5 – Path Planning**

LiDAR-based environmental information supports autonomous path planning.

**Step 6 – Vehicle Control**

The generated control commands are communicated through the vehicle's DBW, SBW, and TBW interfaces.

---

## 🔄 ROS 2 Communication Architecture

ROS 2 acts as the communication framework connecting the different autonomous subsystems.

The workspace includes custom message interfaces for vehicle commands, vehicle status, and detected-object information.

Examples of custom interfaces:

| Interface | Purpose |
|---|---|
| `ControlCmd` | Vehicle control commands |
| `DbwCmd` | Drive-by-wire commands |
| `DbwStatus` | Vehicle status information |
| `DetectedObject` | Detected-object information |
| `DetectedObjectArray` | Multiple detected objects |

**Important ROS 2 topic:**

- `/scan` – LiDAR laser scan data.

The custom interfaces help maintain structured communication between perception, decision-making, and vehicle-control modules.

---

## 🛠️ Technology Stack

| Category | Technologies |
|---|---|
| Programming | Python, C++ |
| Robotics Framework | ROS 2 |
| Computer Vision | OpenCV |
| Deep Learning | YOLO |
| Object Detection | YOLOv11 |
| Sensors | Camera, LiDAR, Radar |
| LiDAR | RPLIDAR |
| Simulation | IPG CarMaker |
| Visualization | RViz2 |
| Build System | Colcon, CMake |
| Operating System | Ubuntu / Linux |

---

## 📁 Repository Structure

```text
aBAJA-Autonomous-Work/
│
├── ros2_ws/
│   │
│   ├── src/
│   │   ├── abaja_interfaces/
│   │   │   └── msg/
│   │   │       ├── ControlCmd.msg
│   │   │       ├── DbwCmd.msg
│   │   │       ├── DbwStatus.msg
│   │   │       ├── DetectedObject.msg
│   │   │       └── DetectedObjectArray.msg
│   │   │
│   │   └── [Autonomous ROS 2 Packages]
│   │
│   ├── build/       # Generated build files
│   ├── install/     # Generated installation files
│   └── log/         # Build logs
│
├── README.md
└── .gitignore
```

*The build, install, and log directories are generated by the ROS 2 build process and should not normally be committed to GitHub.*

---

## ⚙️ Installation and Setup

### Prerequisites

- Ubuntu Linux
- ROS 2 installed and configured
- Python 3
- C++ compiler
- Colcon build tools
- CMake
- Required ROS 2 package dependencies

### 1. Clone the Repository

```bash
git clone https://github.com/Prethiksha05/aBAJA-Autonomous-Work.git
```

### 2. Navigate to the ROS 2 Workspace

```bash
cd aBAJA-Autonomous-Work/ros2_ws
```

### 3. Source ROS 2

Replace `<ros_distro>` with your installed ROS 2 distribution.

```bash
source /opt/ros/<ros_distro>/setup.bash
```

### 4. Install Dependencies

```bash
rosdep install --from-paths src --ignore-src -r -y
```

### 5. Build the Workspace

```bash
colcon build
```

### 6. Source the Workspace

```bash
source install/setup.bash
```

### 7. Verify ROS 2 Packages

```bash
ros2 pkg list
```

*Note: Individual autonomous modules may require additional hardware configuration, launch files, and dependencies. Refer to the respective package instructions.*

---

## 🧪 Development and Testing

The autonomous system development involves:

- ROS 2 topic communication testing.
- Sensor data acquisition and validation.
- LiDAR scan visualization.
- Object detection testing.
- Obstacle detection validation.
- Vehicle control interface testing.
- Simulation-based verification using IPG CarMaker.

---

## 🚀 Project Highlights

- Developed autonomous vehicle subsystems for SAEINDIA aBAJA 2026.
- Worked on ROS 2-based autonomous system integration.
- Integrated camera, LiDAR, and radar-based sensing approaches.
- Worked on LiDAR-based path planning.
- Developed perception and object-detection capabilities.
- Worked on AEB, LKA, and ACC functionalities.
- Worked with DBW, SBW, and TBW vehicle-control interfaces.
- Explored autonomous vehicle simulation and testing workflows.

---

## 🔮 Future Enhancements

- Improved multi-sensor fusion.
- Enhanced real-time obstacle detection.
- Improved autonomous path planning.
- Advanced vehicle decision-making algorithms.
- Improved sensor synchronization.
- Comprehensive hardware-in-the-loop testing.
- Enhanced autonomous vehicle safety validation.

---

## 👩‍💻 Author

**Prethiksha J.**

Autonomous Systems Development  
SAEINDIA aBAJA 2026

GitHub: [@Prethiksha05](https://github.com/Prethiksha05)

---

## 🏁 Project

**aBAJA Autonomous Systems – 2026**

Building intelligent autonomous vehicle capabilities through robotics, perception, sensor integration, and vehicle control.

