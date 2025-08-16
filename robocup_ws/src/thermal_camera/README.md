# Thermal Camera Package

This ROS package provides functionality for interfacing with a thermal camera sensor for RoboCup robotics applications.

## Package Structure

```
thermal_camera/
├── CMakeLists.txt          # Build configuration
├── package.xml             # Package metadata and dependencies
├── README.md              # This file
├── launch/                # Launch files
│   └── thermal_camera.launch
└── scripts/               # Python scripts
    ├── thermal_camera.py  # Main thermal camera node
    └── thermal_display.py # Thermal data display node
```

## Dependencies

- ROS Noetic
- Python 3
- PySerial
- NumPy
- SciPy
- PyQt5
- Matplotlib

## Usage

### Launch the thermal camera node:
```bash
roslaunch thermal_camera thermal_camera.launch
```

### Run individual nodes:
```bash
# Start the thermal camera node
rosrun thermal_camera thermal_camera.py

# Start the thermal display node
rosrun thermal_camera thermal_display.py
```

## Configuration

The thermal camera node accepts the following parameters:
- `serial_port`: Serial port for thermal camera (default: /dev/ttyUSB0)
- `baud_rate`: Baud rate for serial communication (default: 115200)
- `publish_rate`: Rate for publishing thermal data (default: 30.0 Hz)

## Topics

- `/thermal_data`: Publishes thermal sensor data as Float32MultiArray

## Hardware Setup

Connect your thermal camera to the specified serial port (default: /dev/ttyUSB0) and ensure proper permissions for serial access.
