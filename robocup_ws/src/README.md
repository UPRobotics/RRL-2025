# RoboCup Workspace - Source Code

Source code of ROS packages for the RoboCup robot.

## ROS Package Structure

This folder contains ROS packages organized according to standard conventions:

```
src/
├── robot/                    # Main robot package
├── controller/              # Motor and actuator control
├── magnetometer/            # Magnetic sensor
├── thermal_camera/          # Thermal camera
├── telemetry_display/       # Telemetry visualization
└── robotica_msgs/          # Custom messages
```

## Main Packages

### 🤖 **robot**
- Main robot node
- Subsystem coordination
- Navigation logic

### 🎮 **controller**
- Motor control
- VESC interface
- Actuator management

### 🧭 **magnetometer**
- Magnetic sensor reading
- Compass calibration
- Orientation data

### 🌡️ **thermal_camera**
- Thermal image processing
- Temperature detection
- Heat analysis

### 📊 **telemetry_display**
- Data visualization
- Robot dashboard
- Real-time monitoring

### 📨 **robotica_msgs**
- Custom ROS message definitions
- Project-specific services
- Actions for complex behaviors

## Development

### Create a new package
```bash
cd robocup_ws/src
catkin_create_pkg my_package rospy std_msgs
```

### Compile changes
```bash
cd robocup_ws
catkin_make
source devel/setup.bash
```

### Run nodes
```bash
# After building and configuring environment
rosrun my_package my_node.py
```

## Code Standards

- **Python**: Follow PEP 8
- **C++**: Follow Google C++ Style Guide
- **ROS**: Follow standard ROS conventions
- **Documentation**: Each package should have its own README

## Testing

Each package should include:
- Unit tests in `test/`
- Launch files for testing in `launch/`
- Test configurations in `config/`
