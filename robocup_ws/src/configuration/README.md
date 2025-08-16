# Robot Configuration Package

This package provides a remote configuration interface for the robot motor settings. It allows operators to modify motor configurations from a separate computer and send updates to the robot.

## Overview

The configuration package consists of:

1. **Configuration GUI** (`configuration_gui.py`) - A graphical interface for editing robot settings
2. **Configuration Client** (`configuration_client.py`) - A command-line tool for testing communication
3. **Launch files** - For easy startup of the configuration tools

## Features

### Configuration GUI
- **Real-time connection status** - Shows connection to robot
- **Global settings configuration**:
  - Mobility max RPM
  - Flipper max RPM  
  - Control mode (RPM/Duty Cycle)
  - Selected flipper
- **Motor configuration table** with columns:
  - Motor number
  - Motor name
  - Serial port
  - Inversion setting
  - Control mode
  - RPM limit
  - Duty cycle limit
- **Motor management**:
  - Add new motors
  - Edit existing motors (double-click or Edit button)
  - Delete motors
- **Configuration management**:
  - Load current config from robot
  - Save and send config to robot
  - Optional motor restart after config update

### Configuration Client
- Command-line interface for testing
- Send test configurations
- Trigger motor restarts
- Monitor received robot data

## Usage

### Starting the Configuration GUI

On the operator computer:

```bash
# Make sure ROS is configured to connect to robot
export ROS_MASTER_URI=http://ROBOT_IP:11311
export ROS_IP=OPERATOR_IP

# Launch the configuration GUI
roslaunch configuration configuration_gui.launch
```

### Starting the Configuration Client (for testing)

```bash
# Launch the interactive client
roslaunch configuration configuration_client.launch

# Or run directly
rosrun configuration configuration_client.py --interactive
```

## Communication Protocol

### Published Topics (from configuration package to robot)

- `/config_update` (std_msgs/String) - JSON configuration data
- `/restart_motors` (std_msgs/String) - Motor restart command

### Subscribed Topics (from robot to configuration package)

- `/motor_names` (robotica_msgs/MotorNames) - Current motor names
- `/motor_inversion` (robotica_msgs/MotorInversion) - Current inversion settings
- `/motor_control_modes` (robotica_msgs/MotorControlModes) - Current control modes
- `/individual_motor_limits` (robotica_msgs/IndividualMotorLimits) - Current motor limits
- `/robot_status` (robotica_msgs/RobotStatus) - Current robot status and global settings

## Robot Integration

The robot's `mainRobotWithArm.py` must be updated to handle configuration updates:

### Required Subscribers (to be added to robot)

```python
# Add these subscribers to mainRobotWithArm.py
rospy.Subscriber('config_update', String, self.config_update_callback)
rospy.Subscriber('restart_motors', String, self.restart_motors_callback)
```

### Required Callbacks (to be added to robot)

```python
def config_update_callback(self, msg):
    """Handle configuration update from remote GUI"""
    try:
        new_config = json.loads(msg.data)
        # Update config.json file
        with open(self.config_path, 'w') as f:
            json.dump(new_config, f, indent=2)
        rospy.loginfo("Configuration updated from remote GUI")
        # Reload configuration
        self.load_config()
    except Exception as e:
        rospy.logerr(f"Failed to update configuration: {e}")

def restart_motors_callback(self, msg):
    """Handle motor restart request from remote GUI"""
    if msg.data == "restart":
        rospy.loginfo("Restarting motors due to configuration change...")
        # Disconnect and reconnect all motors
        self.disconnect_all_motors()
        rospy.sleep(2.0)  # Wait for clean disconnect
        self.initialize_hardware()
        rospy.loginfo("Motors restarted with new configuration")
```

## Configuration File Format

The configuration is stored as JSON with the following structure:

```json
{
  "global_settings": {
    "mobility_max_rpm": 5000.0,
    "flipper_max_rpm": 5000.0,
    "control_mode": 0,
    "selected_flipper": 0
  },
  "motors": [
    {
      "name": "Motor Name",
      "serial_port": "/dev/ttyACM0",
      "inverted": false,
      "control_mode": 0,
      "rpm_limit": 5000.0,
      "duty_cycle_limit": 0.8
    }
  ]
}
```

## Network Setup

For remote operation, ensure:

1. Robot and operator computers are on the same network
2. ROS_MASTER_URI points to the robot
3. ROS_IP is set on both computers
4. Firewall allows ROS communication (ports 11311, etc.)

## Troubleshooting

### Connection Issues
- Check ROS_MASTER_URI and ROS_IP settings
- Verify network connectivity: `ping ROBOT_IP`
- Check if robot is publishing topics: `rostopic list`

### GUI Issues
- Ensure all required Python packages are installed
- Check ROS node status: `rosnode list`

### Configuration Not Applying
- Verify robot received the config_update message
- Check robot logs for configuration errors
- Ensure config.json file permissions allow writing

## Dependencies

- ROS Noetic
- Python 3
- tkinter (usually included with Python)
- robotica_msgs package
- std_msgs package
