# ROS2 Workspace - Source Code

Source code of ROS2 packages for SLAM, navigation and vision.

## ROS2 Package Structure

This folder contains ROS2 packages organized by functionality:

```
src/
├── slam_package/              # SLAM and mapping
├── navigation_package/        # Autonomous navigation  
├── vision_package/           # Vision processing
├── localization_package/     # Localization and odometry
└── interfaces_package/       # Custom messages and interfaces
```

## ROS2 Features

### 🎯 **SLAM (Simultaneous Localization and Mapping)**
- Real-time environment mapping
- Simultaneous robot localization
- Support for multiple algorithms (gmapping, cartographer, slam_toolbox)
- Speed-optimized configuration

### 🧭 **Navigation**
- Navigation2 stack
- Dynamic path planning
- Obstacle avoidance
- Goal-based navigation

### 👁️ **Vision**
- Depth image processing
- Obstacle detection
- Stereo vision
- OAK camera integration

### 📍 **Localization**
- Sensor fusion
- Visual odometry
- IMU integration
- GPS/RTK support

## SLAM Configuration Scripts

Scripts in the parent directory configure different SLAM modes:

### Complete Setup
```bash
./setup_slam_complete.sh      # Complete setup with all features
./lsc_slam_complete.sh        # Complete LSC SLAM
```

### Simple Setup
```bash
./configure_slam_simple.sh    # Quick basic configuration
```

### Optimization
```bash
./optimize_slam_speed.sh      # Speed optimizations
```

## Development

### Create a new ROS2 package
```bash
cd ros2_ws/src
ros2 pkg create --build-type ament_python my_package
# or for C++
ros2 pkg create --build-type ament_cmake my_package
```

### Build
```bash
cd ros2_ws
colcon build
source install/setup.bash
```

### Run nodes
```bash
# Run a specific node
ros2 run my_package my_node

# Use launch files
ros2 launch my_package my_launch.py
```

## SLAM Configuration

### Main parameters
- **Frequency**: Map update frequency
- **Resolution**: Grid map resolution
- **Range**: Maximum sensor range
- **Updates**: Particle update frequency

### Configuration files
```
config/
├── slam_params.yaml      # SLAM parameters
├── nav_params.yaml       # Navigation parameters
└── sensor_params.yaml    # Sensor configuration
```

## Testing

### Automated tests
```bash
# Run all tests
colcon test

# Test specific package
colcon test --packages-select my_package
```

### Testing launch files
```bash
# SLAM test
ros2 launch slam_package test_slam.launch.py

# Navigation test
ros2 launch navigation_package test_nav.launch.py
```

## Monitoring

### Debugging tools
```bash
# View active nodes
ros2 node list

# View topics
ros2 topic list

# Transform monitor
ros2 run tf2_tools view_frames

# RViz for visualization
rviz2
```

### Performance
```bash
# CPU/memory monitor per node
ros2 run rqt_top rqt_top

# Latency analysis
ros2 topic hz /scan
ros2 topic bw /scan
```

## Integration

### With main scripts
- `depth.py` - Depth data processing  
- `stereo-view.py` - Stereo camera visualization
- Automatic configuration scripts

### With AI models
- `modelo.blob` - Compiled model for OAK cameras
- Object detection integration
- Complete vision pipeline
