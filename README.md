# RRL-2025 - Robotics Research Laboratory

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
[![Python](https://img.shields.io/badge/Python-3.8+-blue.svg)](https://www.python.org/)
[![ROS](https://img.shields.io/badge/ROS-Noetic-green.svg)](http://wiki.ros.org/noetic)
[![ROS2](https://img.shields.io/badge/ROS2-Humble-blue.svg)](https://docs.ros.org/en/humble/)

This repository contains the complete robotics system developed by the Robotics Research Laboratory (RRL) for 2025, including computer vision systems, robot control, autonomous navigation, and robotics competitions.

## 🎯 Overview

The RRL-2025 project is a comprehensive platform that combines:

- **Robot Control System**: Advanced VESC motor control with robotic arms
- **Computer Vision**: YOLO object detection and real-time video processing
- **Autonomous Navigation**: SLAM system for mapping and localization
- **Camera System**: Multi-camera viewer with ultra-low latency
- **RoboCup Competitions**: Specific implementations for robotics competitions

## 📁 Project Structure

```
RRL-2025/
├── 📹 camaras/              # Multi-camera system with ultra-low latency
├── 🏆 robocup/              # Systems for RoboCup competitions
├── 🤖 robocup_ws/           # ROS workspace for robot control
├── 🗺️ ros2_ws/              # ROS2 workspace for navigation and SLAM
└── 📄 README.md             # This file
```

## 🎯 Main Components

### 📹 Camera System (`camaras/`)

**Robust multi-camera viewer with ultra-low latency**

- ✨ **Optimized RTSP streaming** with FFmpeg pipeline
- 🔄 **Persistent camera rotation** (0°, 90°, 180°, 270°)
- ⚡ **Minimal latency** (32KB probe, 0.1s analysis)
- 🖥️ **Automatic scalability** for any number of cameras
- 🎛️ **Keyboard control** and real-time configuration

**Key features:**
- Optimized pipeline with `tcp://` and minimal buffering
- Hardware acceleration when available
- Automatic anti-flickering
- Dynamic stream quality switching

### 🏆 RoboCup System (`robocup/`)

**Implementations for robotics competitions**

- 🧠 **Object detection** with YOLO v8 and OAK-D camera
- 📱 **QR code reading** with URL resolution
- 🎯 **Motion tracking** and color detection
- 🌐 **Client-server system** for video transmission
- ⚡ **Real-time processing** with optimized threading

**Included systems:**
- `cam_oak.py`: Main system with OAK-D camera
- `server.py`: Video server with multiple cameras
- `detecciones.py`: Client for detection reception
- `motion.py`: Color-based object tracking
- `hazmat.py`: Hazardous materials detection

### 🤖 Robot Control (`robocup_ws/`)

**Complete ROS system for robot control with VESC motors**

- 🕹️ **Joystick control** with multiple operation modes
- ⚙️ **10 VESC motors** individually configurable
- 🦾 **Robotic arm** with 6 degrees of freedom
- 📊 **Real-time telemetry** with GUI
- 🔄 **Complete simulation mode** without hardware
- 💾 **Persistent configuration** in JSON

**System features:**
- Track control with motor inversion
- Front and rear flippers
- Articulated arm (Hip, Shoulder, Elbow, Roll, Pitch, Grip)
- Individual RPM limits per motor
- Connection status monitoring
- Fault detection and automatic recovery

### 🗺️ SLAM Navigation (`ros2_ws/`)

**Autonomous navigation system with ROS2**

- 🗺️ **SLAM Toolbox** for mapping and localization
- 📡 **LIDAR integration** with automatic transforms
- 👀 **RViz visualization** with optimized configuration
- ⚡ **Automatic configuration scripts**
- 🔧 **Diagnostic and optimization tools**

**Included components:**
- Automatic SLAM configuration
- Speed optimization scripts
- 3D visualization tools
- Complete transform system

## 🚀 Installation and Setup

### Prerequisites

```bash
# Compatible operating systems
Ubuntu 20.04 LTS (ROS Noetic) / Ubuntu 22.04 LTS (ROS2 Humble)

# Main dependencies
sudo apt update
sudo apt install python3-pip git cmake build-essential
```

### ROS/ROS2 Installation

```bash
# For ROS Noetic (Ubuntu 20.04)
sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list'
curl -s https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
sudo apt update
sudo apt install ros-noetic-desktop-full

# For ROS2 Humble (Ubuntu 22.04)
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl gnupg lsb-release
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install ros-humble-desktop
```

### Workspace Setup

```bash
# Clone the repository
git clone https://github.com/UPRobotics/RRL-2025.git
cd RRL-2025

# Setup ROS workspace (robocup_ws)
cd robocup_ws
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash

# Setup ROS2 workspace (ros2_ws)
cd ../ros2_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

### Python Dependencies Installation

```bash
# Camera system
cd camaras
pip install -r requirements.txt

# RoboCup system
cd ../robocup
pip install -r requirements.txt
```

## 🎮 Usage

### Camera System

```bash
cd camaras

# Configure cameras in config.ini
# Run robust viewer
python3 main_robust.py

# Keyboard controls:
# R: Rotate selected camera
# F: Fullscreen
# G: Toggle grid
# Q: Exit
```

### Robot Control

```bash
cd robocup_ws
source devel/setup.bash

# Hardware mode (with physical robot)
roslaunch robot robot.launch

# Simulation mode (no hardware required)
roslaunch telemetry_display simulation_mode.launch

# Joystick controls:
# Left stick: Track movement
# Right stick: Flipper control
# Buttons: Switch between flippers
```

### SLAM System

```bash
cd ros2_ws
source install/setup.bash

# Complete automatic configuration
./lsc_slam_complete.sh

# Visualization
rviz2 -d src/testing/rviz/slam_config.rviz

# Optimization scripts
./optimize_slam_speed.sh
```

### RoboCup System

```bash
cd robocup

# OAK-D camera server (on robot)
python3 cam_oak.py

# Detection client (on base station)
python3 detecciones.py

# Motion tracking
python3 motion.py
```

## 🔧 Configuration

### Camera Configuration (`camaras/config.ini`)

```ini
[cameras]
camera_1_url = rtsp://192.168.1.100:554/stream
camera_1_name = Main Camera
camera_2_url = rtsp://192.168.1.101:554/stream
camera_2_name = Secondary Camera

[display]
fullscreen = false
grid_enabled = true
```

### Robot Configuration (`robocup_ws/src/robot/config.json`)

```json
{
  "motor_inversions": [false, false, false, false, false, false, false, false, false, false],
  "rpm_limits": {
    "mobility_max_rpm": 5000.0,
    "flipper_max_rpm": 5000.0,
    "cadera_max_rpm": 3000.0,
    "hombro_max_rpm": 3000.0,
    "codo_max_rpm": 3000.0,
    "roll_max_rpm": 2000.0,
    "pitch_max_rpm": 1000.0,
    "grip_max_rpm": 1000.0
  }
}
```

## 📊 Monitoring and Diagnostics

### Robot Telemetry

```bash
# View status of all motors
rostopic echo /vesc_data

# Monitor motor targets
rostopic echo /motor_targets

# Connection status
rostopic echo /motor_connection_status
```

### SLAM Diagnostics

```bash
# Verify SLAM topics
ros2 topic list | grep -E "(map|scan|tf)"

# SLAM Toolbox status
ros2 service call /slam_toolbox/get_state lifecycle_msgs/srv/GetState

# Data frequency
ros2 topic hz /scan
ros2 topic hz /map
```

## 🤝 Contributing

1. Fork the repository
2. Create your feature branch (`git checkout -b feature/AmazingFeature`)
3. Commit your changes (`git commit -m 'Add some AmazingFeature'`)
4. Push to the branch (`git push origin feature/AmazingFeature`)
5. Open a Pull Request

## 📝 Additional Documentation

### Detailed Documentation by Component

- **Cameras**: [`camaras/docs/`](camaras/docs/) - Detailed technical guides
- **SLAM**: [`ros2_ws/README_SLAM_Scripts.md`](ros2_ws/README_SLAM_Scripts.md) - SLAM configuration
- **Simulation**: [`robocup_ws/SIMULATION_README.md`](robocup_ws/SIMULATION_README.md) - Simulation system
- **Dependencies**: [`robocup_ws/DEPENDENCIES_SUMMARY.md`](robocup_ws/DEPENDENCIES_SUMMARY.md) - Package summary

### Configuration Files

- [`camaras/config.ini`](camaras/config.ini) - Camera configuration
- [`camaras/camera_rotations.json`](camaras/camera_rotations.json) - Persistent rotations
- [`robocup_ws/src/robot/config.json`](robocup_ws/src/robot/config.json) - Robot configuration

## ⚠️ Troubleshooting

### Common Issues

**RTSP camera connection error:**
```bash
# Check connectivity
ping [CAMERA_IP]
# Test stream manually
ffplay rtsp://[CAMERA_IP]:554/stream
```

**VESC motors not responding:**
```bash
# Check serial ports
ls /dev/ttyACM*
# Restart motors
rostopic pub /restart_motors std_msgs/String "data: 'restart'"
```

**SLAM not initializing:**
```bash
# Use configuration script
./configure_slam_simple.sh
# Check transforms
ros2 run tf2_tools view_frames
```

## 📄 License

This project is licensed under the MIT License - see the [LICENSE](LICENSE) file for details.

## 🏢 Organization

**University of Puerto Rico - Robotics Research Laboratory**

- **Repository**: [UPRobotics/RRL-2025](https://github.com/UPRobotics/RRL-2025)
- **Main branch**: `AddingThings`
- **Year**: 2025

## 🙏 Acknowledgments

- Robotics Research Laboratory development team
- ROS/ROS2 community
- OpenCV and YOLO project contributors
- SLAM Toolbox developers

---

*Developed with ❤️ by the UPRobotics team*
