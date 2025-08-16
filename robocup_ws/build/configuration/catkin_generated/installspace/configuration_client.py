#!/usr/bin/env python3

import rospy
import json
from std_msgs.msg import String
from robotica_msgs.msg import MotorNames, MotorInversion, MotorControlModes, IndividualMotorLimits, RobotStatus

class ConfigurationClient:
    """
    Simple client to communicate with the robot for configuration purposes.
    This can be used to test communication without the full GUI.
    """
    
    def __init__(self):
        rospy.init_node('configuration_client', anonymous=True)
        
        # Publishers for sending configuration updates
        self.config_update_publisher = rospy.Publisher('config_update', String, queue_size=1)
        self.restart_motors_publisher = rospy.Publisher('restart_motors', String, queue_size=1)
        
        # Subscribers for receiving robot data
        rospy.Subscriber('motor_names', MotorNames, self.motor_names_callback)
        rospy.Subscriber('motor_inversion', MotorInversion, self.motor_inversion_callback)
        rospy.Subscriber('motor_control_modes', MotorControlModes, self.motor_control_modes_callback)
        rospy.Subscriber('individual_motor_limits', IndividualMotorLimits, self.motor_limits_callback)
        rospy.Subscriber('robot_status', RobotStatus, self.robot_status_callback)
        
        # Data storage
        self.motor_data = {}
        
    def motor_names_callback(self, msg):
        """Handle motor names message"""
        rospy.loginfo(f"Received motor names: {msg.names}")
        self.motor_data['names'] = msg.names
        
    def motor_inversion_callback(self, msg):
        """Handle motor inversion message"""
        rospy.loginfo(f"Received motor inversions: {msg.inverted}")
        self.motor_data['inversions'] = msg.inverted
        
    def motor_control_modes_callback(self, msg):
        """Handle motor control modes message"""
        rospy.loginfo(f"Received motor control modes: {msg.modes}")
        self.motor_data['control_modes'] = msg.modes
        
    def motor_limits_callback(self, msg):
        """Handle motor limits message"""
        rospy.loginfo(f"Received motor limits - RPM: {msg.rpm_limits}, Duty: {msg.duty_cycle_limits}")
        self.motor_data['rpm_limits'] = msg.rpm_limits
        self.motor_data['duty_limits'] = msg.duty_cycle_limits
        
    def robot_status_callback(self, msg):
        """Handle robot status message"""
        rospy.loginfo(f"Received robot status - Mode: {msg.control_mode}, Flipper: {msg.selected_flipper}")
        self.motor_data['status'] = {
            'mobility_max_rpm': msg.mobility_max_rpm,
            'flipper_max_rpm': msg.flipper_max_rpm,
            'control_mode': msg.control_mode,
            'selected_flipper': msg.selected_flipper
        }
        
    def send_test_configuration(self):
        """Send a test configuration to the robot"""
        test_config = {
            "global_settings": {
                "mobility_max_rpm": 4500.0,
                "flipper_max_rpm": 4500.0,
                "control_mode": 0,
                "selected_flipper": 0
            },
            "motors": [
                {
                    "name": "Test Motor 1",
                    "serial_port": "/dev/ttyACM0",
                    "inverted": False,
                    "control_mode": 0,
                    "rpm_limit": 4000.0,
                    "duty_cycle_limit": 0.7
                }
            ]
        }
        
        config_json = json.dumps(test_config, indent=2)
        rospy.loginfo("Sending test configuration...")
        self.config_update_publisher.publish(String(data=config_json))
        
    def restart_motors(self):
        """Send motor restart command"""
        rospy.loginfo("Sending motor restart command...")
        self.restart_motors_publisher.publish(String(data="restart"))
        
    def print_received_data(self):
        """Print all received data"""
        rospy.loginfo("=== Current Robot Data ===")
        for key, value in self.motor_data.items():
            rospy.loginfo(f"{key}: {value}")
        rospy.loginfo("=========================")
        
    def run_interactive(self):
        """Run interactive mode for testing"""
        rospy.loginfo("Configuration Client started. Available commands:")
        rospy.loginfo("  1 - Send test configuration")
        rospy.loginfo("  2 - Restart motors")
        rospy.loginfo("  3 - Print received data")
        rospy.loginfo("  q - Quit")
        
        while not rospy.is_shutdown():
            try:
                cmd = input("\nEnter command: ").strip().lower()
                
                if cmd == '1':
                    self.send_test_configuration()
                elif cmd == '2':
                    self.restart_motors()
                elif cmd == '3':
                    self.print_received_data()
                elif cmd == 'q':
                    break
                else:
                    print("Invalid command. Try again.")
                    
            except KeyboardInterrupt:
                break
            except EOFError:
                break
                
        rospy.loginfo("Configuration client shutting down...")

def main():
    try:
        client = ConfigurationClient()
        
        # Check if running in interactive mode
        import sys
        if len(sys.argv) > 1 and sys.argv[1] == '--interactive':
            client.run_interactive()
        else:
            # Just listen for messages
            rospy.loginfo("Configuration client listening for robot data...")
            rospy.spin()
            
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logerr(f"Error in configuration client: {e}")

if __name__ == "__main__":
    main()
