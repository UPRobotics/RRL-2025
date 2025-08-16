# Robot Simulation System

This system provides full simulation of the VESC-based robot, allowing complete operation with just a joystick/controller without needing any physical hardware.

## Features

- **Simulated VESC Controllers**: Realistic motor simulation with RPM acceleration, current draw, temperature changes, and voltage response
- **Joystick Control**: Full joystick support for driving and flipper control
- **RPM Limits**: GUI-based RPM limit configuration
- **Real-time Telemetry**: Simulated sensor data that responds to commands
- **Seamless Mode Switching**: Same codebase works for both real hardware and simulation

## Quick Start

### Simulation Mode (No Hardware Required)

1. **Source the workspace**:
   ```bash
   cd /home/robotica/robocup_ws
   source devel/setup.bash
   ```

2. **Test the simulation**:
   ```bash
   python3 src/robot/scripts/test_simulation.py
   ```

3. **Launch full simulation system**:
   ```bash
   roslaunch telemetry_display simulation_mode.launch
   ```

### Hardware Mode (With Real VESCs)

1. **Connect VESCs to USB ports**: `/dev/ttyACM0`, `/dev/ttyACM1`, `/dev/ttyACM2`, `/dev/ttyACM3`

2. **Launch hardware system**:
   ```bash
   roslaunch telemetry_display telemetry_control.launch
   ```

## System Architecture

### Simulation Components

- **`simulated_vesc.py`**: Simulated VESC controllers with realistic physics
- **`mainRobot.py`**: Main robot controller (supports both modes)
- **`telemetry_gui.py`**: RPM limit control GUI
- **`controller.py`**: Joystick to ROS message converter

### Key Features of Simulation

1. **Realistic Motor Behavior**:
   - RPM acceleration/deceleration curves
   - Current draw based on load
   - Temperature simulation with load-based heating
   - Voltage sag under load

2. **Full Telemetry**:
   - Motor RPM
   - Current draw (motor and input)
   - FET and motor temperatures
   - Input voltage
   - Duty cycle
   - Fault codes

3. **Seamless Integration**:
   - Same interface as real hardware
   - Automatic mode detection
   - No code changes needed

## Usage

### Joystick Controls

- **Left Stick**: Tank drive (forward/backward/turn)
- **Right Stick (vertical)**: Flipper control
- **Button 0**: Switch between front and rear flipper

### RPM Limits

Use the GUI to set maximum RPM for different subsystems:
- **Mobility**: Track motors
- **Flipper**: Flipper motors
- **Lower Arm**: (Future expansion)
- **Upper Arm**: (Future expansion)

### Monitoring

The system publishes real-time data:
- Motor RPM
- Current consumption
- Temperature
- Voltage
- Fault status

## Files

### Scripts
- `src/robot/scripts/mainRobot.py`: Main robot controller
- `src/robot/scripts/simulated_vesc.py`: VESC simulation
- `src/robot/scripts/test_simulation.py`: Simulation test
- `src/telemetry_display/scripts/telemetry_gui.py`: GUI control

### Launch Files
- `src/telemetry_display/launch/simulation_mode.launch`: Simulation mode
- `src/telemetry_display/launch/telemetry_control.launch`: Hardware mode

### Messages
- `src/robotica_msgs/msg/RPMLimits.msg`: RPM limit configuration
- `src/robotica_msgs/msg/ControlState.msg`: Joystick input
- `src/robotica_msgs/msg/Data.msg`: Telemetry data

## Troubleshooting

### Common Issues

1. **"No module named 'simulated_vesc'"**:
   - Ensure `simulated_vesc.py` is in the same directory as `mainRobot.py`
   - Check file permissions (`chmod +x`)

2. **Joystick not detected**:
   - Check `/dev/input/js0` exists
   - Install joy package: `sudo apt-get install ros-melodic-joy`

3. **GUI not showing**:
   - Ensure tkinter is installed: `sudo apt-get install python3-tk`
   - Check DISPLAY variable if using SSH

### Testing

Run individual components:

```bash
# Test simulation only
python3 src/robot/scripts/test_simulation.py

# Test main robot in simulation mode
rosrun robot mainRobot.py _simulation_mode:=true

# Test GUI
rosrun telemetry_display telemetry_gui.py
```

## Development

### Adding New Features

1. **New Motor Types**: Add to `SimulatedVESC` class
2. **New Sensors**: Extend telemetry data structure
3. **New Controls**: Modify joystick mapping in `controller.py`

### Debugging

Set debug logging:
```bash
export ROSCONSOLE_CONFIG_FILE=/path/to/debug.conf
```

The simulation provides detailed logging of all operations.
