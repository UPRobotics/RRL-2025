# Robot Telemetry & Control System

This ROS package provides a graphical interface for monitoring robot telemetry and controlling motor targets based on joystick input.

## Overview

The telemetry display package subscribes to the `sensor_data` topic published by the main robot and displays motor information including:

- **Motor Status**: Connected/Disconnected
- **Voltage**: Input voltage (V)
- **Current**: Motor current (A)
- **FET Temperature**: Power electronics temperature (°C)
- **RPM**: Motor speed
- **Duty Cycle**: Motor duty cycle (%)
- **Fault Code**: Error status
- **Power**: Calculated power consumption (W)

Additionally, the system now provides **motor control functionality**:
- **Controller Input**: Joystick/gamepad integration
- **RPM Target Control**: User-configurable maximum RPM values
- **Real-time RPM Calculation**: Dynamic RPM targets based on controller input
- **Multi-axis Control**: Separate controls for mobility, flipper, and arm motors

## Components

### 1. Telemetry GUI (`telemetry_gui.py`)
- Displays motor telemetry data
- **NEW**: Control interface for setting maximum RPM targets
- **NEW**: Real-time controller input display
- **NEW**: RPM calculation and publishing
- Auto-detects number of motors from first data message

### 2. Controller Integration
- Subscribes to controller input from joystick/gamepad
- Publishes calculated RPM targets for different motor groups
- Configurable maximum RPM values through GUI

### 3. RPM Target System
- **Mobility Target RPM**: For drive motors (default: 15000)
- **Flipper Target RPM**: For flipper mechanism (default: 10000)  
- **Lower Arm Target RPM**: For lower arm motors (default: 8000)
- **Upper Arm Target RPM**: For upper arm motors (default: 8000)

## Message Types

### ControlState (from controller)
- `float32[] axes` - Joystick axes values (-1.0 to 1.0)
- `int32[] buttons` - Button states
- `int32[] hat` - D-pad values

### RPMTarget (published by GUI)
- `float32 mobility_target_rpm` - Target RPM for mobility motors
- `float32 flipper_target_rpm` - Target RPM for flipper motors  
- `float32 lower_arm_target_rpm` - Target RPM for lower arm motors
- `float32 upper_arm_target_rpm` - Target RPM for upper arm motors
- Includes axis values for reference

## Features

### 🎯 One-Time Motor Detection (Improved!)
- ✅ **Fixed startup detection**: Motor count determined once from first data message  
- ✅ **Eliminates race conditions**: No more dynamic motor count switching
- ✅ **Stable operation**: GUI frames created once and persist throughout operation
- ✅ **Fast initialization**: Quick startup with immediate motor system configuration
- ✅ **Robust design**: Perfect for production robot systems with fixed motor counts

### Console Interface (`telemetry_display.py`)
- ✅ Real-time terminal display with colors and emojis
- ✅ Scales automatically to any number of motors (tested with 4, 6, 10+ motors)
- ✅ Individual motor status (Connected/Disconnected)
- ✅ Motor data: Voltage, Current, FET Temperature, RPM, Duty Cycle, Fault Code
- ✅ Calculated power consumption
- ✅ System summary with aggregated statistics
- ✅ Clear screen updates at 2 Hz
- ✅ **Stable performance**: No GUI rebuilding or detection loops

### GUI Interface (`telemetry_gui.py`)
- ✅ Modern tkinter-based graphical interface
- ✅ **One-time dynamic layout**: Motor grid created once at startup
- ✅ **Configurable motors per row** for optimal display
- ✅ Individual panels for each motor
- ✅ Color-coded status indicators (Connected/Disconnected)
- ✅ Real-time data updates
- ✅ System summary panel
- ✅ Thread-safe ROS integration
- ✅ **Auto-resizing window** based on motor count
- ✅ **Production ready**: Stable frame management without rebuilding
- ✅ **NEW**: Motor control interface with RPM target inputs
- ✅ **NEW**: Real-time controller input display
- ✅ **NEW**: RPM calculation and publishing

### Test Publisher (`test_publisher.py`)
- ✅ **Configurable motor count** for testing different setups
- ✅ **Adjustable connection ratio** to simulate realistic scenarios
- ✅ Generates realistic sample motor data
- ✅ Random variations and occasional faults
- ✅ **Consistent data length**: Ensures proper motor detection during testing

### 🔧 **Fixed Motor Detection System**
- **Problem**: Previous version had race conditions with dynamic motor detection causing GUI instability
- **Solution**: Implemented **one-time initialization** that detects motor count from first data message
- **Result**: Stable, production-ready system with no more GUI rebuilding or detection loops

### 🚀 **Performance Improvements**
- **Faster startup**: Motor system configured immediately on first data reception
- **Stable GUI**: No more Tkinter frame destruction/recreation during operation  
- **Cleaner logging**: Clear initialization sequence without repeated detection messages
- **Better UX**: Consistent behavior regardless of data source variations

### 💪 **Production Readiness**
- Perfect for robot systems where motor count is fixed at deployment
- Robust error handling for invalid data lengths
- Thread-safe operation for both console and GUI interfaces
- Tested with 4, 6, and 10+ motor configurations
- ✅ Perfect for testing without real hardware

## Data Format

The package expects data from the `sensor_data` topic with the following format:
- Each motor has 6 consecutive values in the sensors array:
  1. Input voltage (V)
  2. Motor current (A)
  3. FET temperature (°C)
  4. RPM
  5. Duty cycle (0-1)
  6. Fault code (integer)

For 4 motors, the total array contains 24 values.

## Usage

### Building the Package

```bash
cd /home/robotica/robocup_ws
catkin_make
source devel/setup.bash
```

### Testing with Sample Data

Before connecting to the actual robot, you can test the telemetry display with simulated data:

```bash
# Test with 4 motors (default)
roslaunch telemetry_display test_4motors.launch

# Test with 10 motors
roslaunch telemetry_display test_10motors.launch

# Test GUI with custom motor names
roslaunch telemetry_display test_custom_names.launch

# Test console interface with sample data
roslaunch telemetry_display test_console.launch

# Test GUI interface with sample data  
roslaunch telemetry_display test_gui.launch

# Or run components separately:
# Terminal 1: Start sample data publisher with specific motor count
rosrun telemetry_display test_publisher.py _motor_count:=6 _connected_ratio:=0.8

# Terminal 2: Start telemetry display
rosrun telemetry_display telemetry_display.py _motor_name_prefix:="Drive Motor"
# OR
rosrun telemetry_display telemetry_gui.py _motors_per_row:=3
```

### Running with Real Robot Data

```bash
# Option 1: Direct execution
rosrun telemetry_display telemetry_display.py

# Option 2: Using launch file
roslaunch telemetry_display telemetry_console.launch
```

### Running the GUI Interface

```bash
# Option 1: Direct execution
rosrun telemetry_display telemetry_gui.py

# Option 2: Using launch file
roslaunch telemetry_display telemetry_gui.launch
```

## Motor Configuration

The package **automatically detects** the number of motors based on incoming data:
- **4 motors**: Standard robot configuration  
- **6 motors**: Robot with additional actuators
- **8 motors**: Advanced robot with more drive systems
- **10+ motors**: Complex robots with many actuators

Motor names are generated automatically or can be customized:
- **Auto-generated**: "Motor 1", "Motor 2", etc. (configurable prefix)
- **Custom names**: Provided via ROS parameters for specific motor identification

## Dependencies

- `rospy`
- `robotica_msgs`
- `std_msgs`
- `tkinter` (for GUI interface)

## Topics

### Subscribed Topics
- `/sensor_data` (`robotica_msgs/Data`): Motor telemetry data

## Connection Status

Motors are considered:
- **CONNECTED**: When voltage, current, or temperature values are non-zero
- **DISCONNECTED**: When all primary values are zero (indicating no data or motor offline)

## System Summary

Both interfaces provide system-wide statistics:
- Number of connected motors
- Average voltage across connected motors
- Total current consumption
- Total power consumption

## Troubleshooting

### No Data Received
1. Ensure the main robot node is running and publishing to `sensor_data`
2. Check that the topic name matches: `rostopic list | grep sensor_data`
3. Verify data is being published: `rostopic echo /sensor_data`

### GUI Not Displaying
1. Ensure X11 forwarding is enabled if running over SSH
2. Check if tkinter is installed: `python3 -c "import tkinter"`
3. Try the console interface first to verify data reception

### Permission Issues
```bash
chmod +x /home/robotica/robocup_ws/src/telemetry_display/scripts/*.py
```

## Configuration Parameters

### Console Interface Parameters
- `~max_motors` (int, default: 10): Maximum number of motors to display
- `~motor_name_prefix` (string, default: "Motor"): Prefix for auto-generated motor names
- `~motor_names` (string list): Custom motor names (overrides prefix if provided)

### GUI Interface Parameters  
- `~max_motors` (int, default: 10): Maximum number of motors to display
- `~motor_name_prefix` (string, default: "Motor"): Prefix for auto-generated motor names
- `~motor_names` (string list): Custom motor names (overrides prefix if provided)
- `~motors_per_row` (int, default: 4): Number of motor panels per row in GUI

### Test Publisher Parameters
- `~motor_count` (int, default: 4): Number of motors to simulate
- `~connected_ratio` (float, default: 0.75): Ratio of motors that appear connected (0.0-1.0)

### Example Configuration
```bash
# Launch with custom configuration
rosrun telemetry_display telemetry_gui.py \
  _max_motors:=12 \
  _motors_per_row:=3 \
  _motor_name_prefix:="Drive Motor"

# Launch with custom motor names
roslaunch telemetry_display telemetry_gui.launch \
  motor_names:="['Front Left', 'Front Right', 'Rear Left', 'Rear Right']"
```

## New RPM Limits Control System

The system now implements a clean separation between joystick control and RPM limits:

### Architecture

1. **Controller** (`controller/control.py`) - Unchanged
   - Reads joystick input
   - Publishes raw controller values to `/control_state`

2. **Main Robot** (`robot/mainRobot.py`) - Enhanced
   - Publishes default RPM limits (5000 for all motors) to `/rpm_limits` (latched topic)
   - Subscribes to `/set_rpm_limits` to receive limit updates from GUI
   - Uses RPM limits to scale joystick input for motor control
   - Joystick control logic unchanged, just scaled by limits

3. **Telemetry GUI** (`telemetry_display/telemetry_gui.py`) - Redesigned
   - Subscribes to `/rpm_limits` to display current limits
   - Provides input boxes for setting new limits
   - "Update RPM Limits" button publishes to `/set_rpm_limits`
   - No real-time controller processing in GUI

### Topics

- `/control_state` (ControlState) - Raw joystick data
- `/rpm_limits` (RPMLimits) - Current RPM limits (latched)
- `/set_rpm_limits` (RPMLimits) - Commands to update limits
- `/sensor_data` (Data) - Motor telemetry (unchanged)

### RPMLimits Message

```
float32 mobility_max_rpm
float32 flipper_max_rpm  
float32 lower_arm_max_rpm
float32 upper_arm_max_rpm
```

### Usage

1. **Start the system:**
   ```bash
   roslaunch telemetry_display telemetry_control.launch
   ```

2. **Test without real hardware:**
   ```bash
   roslaunch telemetry_display test_telemetry_control.launch
   ```

3. **Monitor RPM limits:**
   ```bash
   rosrun telemetry_display rpm_limits_monitor.py
   ```

### GUI Operation

1. The GUI displays current RPM limits received from the robot
2. User can modify values in the input boxes
3. Click "Update RPM Limits" to send new limits to the robot
4. Robot immediately applies new limits to joystick scaling
5. Status shows if update was successful

### Benefits

- **Clean separation**: Joystick handling stays in mainRobot
- **Real-time updates**: Limits applied immediately when published
- **Persistent settings**: Latched topic preserves limits for new nodes
- **Simple GUI**: No complex controller integration in GUI
- **Robust**: Each component has a single responsibility

## License

MIT License
