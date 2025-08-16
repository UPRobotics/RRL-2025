#!/usr/bin/env python3
"""
Telemetry Display Node - Console Interface
Subscribes to sensor_data topic and displays motor telemetry in an easy-to-read format.
"""

import rospy
import os
import sys
from robotica_msgs.msg import Data
from datetime import datetime


class TelemetryDisplay:
    def __init__(self):
        # Initialize ROS node
        rospy.init_node('telemetry_display', anonymous=True)
        
        # Motor configuration - will be auto-detected from first data message
        self.values_per_motor = 6  # voltage, current, temp_fet, rpm, duty_cycle, fault_code
        self.num_motors = 0  # Will be auto-detected once at startup
        self.motor_names = []  # Will be generated once at startup
        self.motors_initialized = False  # Flag to ensure one-time initialization
        
        # Configuration parameters (can be set via ROS params)
        self.max_motors = rospy.get_param('~max_motors', 10)  # Maximum expected motors
        self.motor_name_prefix = rospy.get_param('~motor_name_prefix', 'Motor')
        self.custom_motor_names = rospy.get_param('~motor_names', [])  # Custom names if provided
        
        # Data storage
        self.latest_data = None
        self.data_received = False
        
        # Subscribe to sensor data
        self.subscriber = rospy.Subscriber('sensor_data', Data, self.sensor_callback)
        
        rospy.loginfo("Telemetry Display initialized - waiting for first data to detect motor count")
        rospy.loginfo(f"Configuration: max_motors={self.max_motors}, motor_prefix='{self.motor_name_prefix}'")
        if self.custom_motor_names:
            rospy.loginfo(f"Custom motor names: {self.custom_motor_names}")
    
    
    def initialize_motors_once(self, data_length):
        """One-time motor initialization based on first data message"""
        if self.motors_initialized:
            return False
            
        if data_length % self.values_per_motor != 0:
            rospy.logwarn(f"Data length {data_length} is not divisible by {self.values_per_motor}. "
                         f"Expected format: {self.values_per_motor} values per motor.")
            return False
        
        detected_motors = data_length // self.values_per_motor
        
        if detected_motors > self.max_motors:
            rospy.logwarn(f"Detected {detected_motors} motors, but max_motors is set to {self.max_motors}")
            detected_motors = self.max_motors
        
        self.num_motors = detected_motors
        self.generate_motor_names()
        self.motors_initialized = True
        
        rospy.loginfo(f"Motor system initialized: {self.num_motors} motors detected")
        rospy.loginfo(f"Motor names: {self.motor_names}")
        
        return True
    
    def generate_motor_names(self):
        """Generate motor names based on configuration"""
        self.motor_names = []
        
        if self.custom_motor_names and len(self.custom_motor_names) >= self.num_motors:
            # Use custom names if provided
            self.motor_names = self.custom_motor_names[:self.num_motors]
        else:
            # Generate default names
            for i in range(self.num_motors):
                self.motor_names.append(f"{self.motor_name_prefix} {i+1}")
    
    def sensor_callback(self, msg):
        """Callback function for sensor data"""
        # Initialize motors once on first data reception
        if not self.motors_initialized:
            if self.initialize_motors_once(len(msg.sensors)):
                rospy.loginfo("Motor system initialization complete")
            else:
                rospy.logwarn("Failed to initialize motor system - waiting for valid data")
                return
        
        # Validate data length matches expected motor count
        expected_length = self.num_motors * self.values_per_motor
        if len(msg.sensors) != expected_length:
            rospy.logwarn(f"Received data length {len(msg.sensors)} doesn't match expected {expected_length} for {self.num_motors} motors")
            return
        
        self.latest_data = msg.sensors
        self.data_received = True
    
    def parse_motor_data(self, motor_index):
        """Parse sensor data for a specific motor"""
        if not self.latest_data or len(self.latest_data) < (motor_index + 1) * self.values_per_motor:
            return None
        
        start_idx = motor_index * self.values_per_motor
        motor_data = self.latest_data[start_idx:start_idx + self.values_per_motor]
        
        return {
            'voltage': motor_data[0],
            'current': motor_data[1],
            'temp_fet': motor_data[2],
            'rpm': motor_data[3],
            'duty_cycle': motor_data[4],
            'fault_code': int(motor_data[5])
            #this is a random comment i am adding to test the code
        }
    
    def get_connection_status(self, motor_data):
        """Determine if motor is connected based on data"""
        if motor_data is None:
            return "DISCONNECTED"
        
        # If all values are zero except fault code, motor might be disconnected
        if (motor_data['voltage'] == 0.0 and 
            motor_data['current'] == 0.0 and 
            motor_data['temp_fet'] == 0.0):
            return "DISCONNECTED"
        else:
            return "CONNECTED"
    
    def get_fault_description(self, fault_code):
        """Get human-readable fault description"""
        fault_codes = {
            0: "No fault",
            1: "Over voltage",
            2: "Under voltage",
            3: "DRV",
            4: "Abs over current",
            5: "Over temp FET",
            6: "Over temp motor"
        }
        return fault_codes.get(fault_code, f"Unknown fault ({fault_code})")
    
    def display_console(self):
        """Display telemetry data in console format"""
        if not self.data_received:
            print("⏳ Waiting for sensor data...")
            return
        
        # Clear screen (works on most terminals)
        os.system('clear' if os.name == 'posix' else 'cls')
        
        # Header
        print("=" * 80)
        print("🤖 ROBOT TELEMETRY DISPLAY")
        print(f"📅 {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
        print(f"🔧 Motors: {self.num_motors} detected")
        print("=" * 80)
        print()
        
        # Display data for each motor
        for i in range(self.num_motors):
            motor_data = self.parse_motor_data(i)
            status = self.get_connection_status(motor_data)
            
            print(f"🔧 {self.motor_names[i]}")
            print("-" * 40)
            
            if status == "CONNECTED":
                print(f"  📊 Status:      🟢 {status}")
                print(f"  ⚡ Voltage:     {motor_data['voltage']:8.2f} V")
                print(f"  🔋 Current:     {motor_data['current']:8.2f} A")
                print(f"  🌡️  FET Temp:    {motor_data['temp_fet']:8.1f} °C")
                print(f"  🔄 RPM:         {motor_data['rpm']:8.0f}")
                print(f"  ⚙️  Duty Cycle:  {motor_data['duty_cycle']:8.3f}")
                
                fault_desc = self.get_fault_description(motor_data['fault_code'])
                fault_icon = "🟢" if motor_data['fault_code'] == 0 else "🔴"
                print(f"  ⚠️  Fault:       {fault_icon} {fault_desc}")
                
                # Power calculation
                power = motor_data['voltage'] * motor_data['current']
                print(f"  ⚡ Power:       {power:8.2f} W")
            else:
                print(f"  📊 Status:      🔴 {status}")
                print(f"  ⚡ Voltage:     -------- V")
                print(f"  🔋 Current:     -------- A")
                print(f"  🌡️  FET Temp:    -------- °C")
                print(f"  🔄 RPM:         --------")
                print(f"  ⚙️  Duty Cycle:  --------")
                print(f"  ⚠️  Fault:       🔴 No data")
                print(f"  ⚡ Power:       -------- W")
            
            print()
        
        # Summary statistics
        connected_motors = []
        total_current = 0.0
        avg_voltage = 0.0
        total_power = 0.0
        
        for i in range(self.num_motors):
            motor_data = self.parse_motor_data(i)
            if self.get_connection_status(motor_data) == "CONNECTED":
                connected_motors.append(i + 1)
                total_current += motor_data['current']
                avg_voltage += motor_data['voltage']
                total_power += motor_data['voltage'] * motor_data['current']
        
        if connected_motors:
            avg_voltage /= len(connected_motors)
        
        print("📈 SYSTEM SUMMARY")
        print("-" * 40)
        print(f"  🔗 Connected Motors: {len(connected_motors)}/{self.num_motors} {connected_motors}")
        print(f"  ⚡ Average Voltage:  {avg_voltage:8.2f} V")
        print(f"  🔋 Total Current:    {total_current:8.2f} A")
        print(f"  ⚡ Total Power:      {total_power:8.2f} W")
        print()
        print("Press Ctrl+C to exit")
    
    def run(self):
        """Main loop"""
        rate = rospy.Rate(2)  # 2 Hz update rate
        
        try:
            while not rospy.is_shutdown():
                self.display_console()
                rate.sleep()
        except KeyboardInterrupt:
            print("\n\n👋 Telemetry Display stopped by user")
        except rospy.ROSInterruptException:
            print("\n\n🛑 ROS shutdown detected")


def main():
    try:
        display = TelemetryDisplay()
        display.run()
    except rospy.ROSInterruptException:
        pass


if __name__ == '__main__':
    main()
