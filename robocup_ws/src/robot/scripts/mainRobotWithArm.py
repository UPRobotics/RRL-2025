#!/usr/bin/env python3
import rospy
import serial
import struct
import time
import threading
import signal
import sys
import os
import re
import math
import json
from collections import defaultdict
from robotica_msgs.msg import ControlState, Data, RPMLimits, RobotStatus, MotorInversion, MotorNames, MotorControlModes, IndividualMotorLimits, MotorConnectionStatus, MotorTargets, IndividualMotorTest
from std_msgs.msg import String, Float32
from geometry_msgs.msg import Vector3

class VESCController:
    def __init__(self, serial_port, motor_id, baudrate=115200, timeout=0.1):
        self.serial_port = serial_port
        self.motor_id = motor_id
        self.baudrate = baudrate
        self.timeout = timeout
        self.ser = None
        self.running = False

    def connect(self):
        try:
            self.ser = serial.Serial(self.serial_port, self.baudrate, timeout=self.timeout)
            self.running = True
            rospy.loginfo(f"Conectado a {self.serial_port} ({self.motor_id})")
            return True
        except serial.SerialException as e:
            rospy.logerr(f"Error al conectar a {self.serial_port} ({self.motor_id}): {e}")
            self.ser = None
            self.running = False
            return False

    def disconnect(self):
        self.running = False
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
                rospy.loginfo(f"Desconectado de {self.serial_port} ({self.motor_id})")
            except serial.SerialException as e:
                rospy.logerr(f"Error al desconectar de {self.serial_port} ({self.motor_id}): {e}")
            finally:
                self.ser = None

    @staticmethod
    def crc16(data, poly=0x1021, init_val=0):
        crc = init_val
        for b in data:
            crc ^= (b << 8)
            for _ in range(8):
                if crc & 0x8000:
                    crc = ((crc << 1) ^ poly) & 0xFFFF
                else:
                    crc = (crc << 1) & 0xFFFF
        return crc

    @staticmethod
    def build_packet(payload):
        length = len(payload)
        header = bytearray([2, length])
        crc = VESCController.crc16(payload)
        packet = header + payload + bytearray([(crc >> 8) & 0xFF, crc & 0xFF, 3])
        return bytes(packet)

    def send_rpm(self, rpm):
        if not self.ser or not self.ser.is_open:
            rospy.logerr(f"No hay conexión activa en {self.serial_port} ({self.motor_id})")
            return
        try:
            payload = bytearray([8])  # COMM_SET_RPM
            payload.extend(struct.pack(">i", rpm))
            packet = self.build_packet(payload)
            self.ser.write(packet)
            # Add small delay after write like in working version
            time.sleep(0.01)
        except serial.SerialException as e:
            rospy.logerr(f"Error al enviar RPM a {self.serial_port} ({self.motor_id}): {e}")
            # Try to reconnect if write fails
            try:
                if self.ser:
                    self.ser.close()
                self.ser = None
                rospy.logwarn(f"Attempting to reconnect to {self.serial_port} ({self.motor_id})")
                self.connect()
            except:
                pass

    def send_duty_cycle(self, duty_cycle):
        if not self.ser or not self.ser.is_open:
            rospy.logerr(f"No hay conexión activa en {self.serial_port} ({self.motor_id})")
            return
        try:
            # Duty cycle debe estar entre -1.0 y 1.0, se convierte a entero * 100000
            duty_int = int(duty_cycle * 100000)
            payload = bytearray([5])  # COMM_SET_DUTY
            payload.extend(struct.pack(">i", duty_int))
            packet = self.build_packet(payload)
            self.ser.write(packet)
            # Add small delay after write like in working version
            time.sleep(0.01)
        except serial.SerialException as e:
            rospy.logerr(f"Error al enviar duty cycle a {self.serial_port} ({self.motor_id}): {e}")
            # Try to reconnect if write fails
            try:
                if self.ser:
                    self.ser.close()
                self.ser = None
                rospy.logwarn(f"Attempting to reconnect to {self.serial_port} ({self.motor_id})")
                self.connect()
            except:
                pass

    @staticmethod
    def find_packet(response):
        if not response or len(response) < 5:
            rospy.logdebug(f"Respuesta demasiado corta o vacía: {len(response)} bytes - {response.hex()}")
            return None
        
        for i in range(len(response) - 2):
            if response[i] == 2:
                length = response[i + 1]
                packet_end = i + 2 + length + 3
                if packet_end <= len(response) and response[packet_end - 1] == 3:
                    data = response[i + 2:i + 2 + length]
                    crc_received = (response[i + 2 + length] << 8) + response[i + 2 + length + 1]
                    crc_calculated = VESCController.crc16(data)
                    if crc_received == crc_calculated:
                        return data
        rospy.logdebug("No se encontró un paquete válido en la respuesta.")
        return None

    def get_values(self, data_lock, vesc_data_list):
        if not self.ser or not self.ser.is_open:
            rospy.logdebug(f"No hay conexión activa en {self.serial_port} ({self.motor_id})")
            return None

        try:
            payload = bytes([4])  # COMM_GET_VALUES
            packet = self.build_packet(payload)
            self.ser.write(packet)

            self.ser.reset_input_buffer()
            time.sleep(0.1)  # Increased for stability like in working version
            response = self.ser.read(100)

            if not response:
                rospy.logdebug(f"No se recibió respuesta de {self.serial_port} ({self.motor_id}).")
                return None

            data = self.find_packet(response)
            if not data:
                rospy.logdebug(f"No se extrajeron datos válidos de {self.serial_port} ({self.motor_id}).")
                return None
            rospy.logdebug(f"Longitud de datos: {len(data)} bytes")
            rospy.logdebug(f"Datos recibidos: {data.hex()}")

            # Parse according to official VESC firmware commands.c (COMM_GET_VALUES case)
            # The actual firmware sends data with specific data types and scaling
            
            offset = 1  # Skip the command byte (packet_id)
            vesc_data = {}
            
            # Mask bit 0: temp_fet - float16 with scale 1e1
            if len(data) >= offset + 2:
                temp_fet = struct.unpack(">h", data[offset:offset+2])[0] / 10.0
                vesc_data["temp_fet"] = temp_fet
                offset += 2
            else:
                vesc_data["temp_fet"] = 0.0
            
            # Mask bit 1: temp_motor - float16 with scale 1e1
            if len(data) >= offset + 2:
                temp_motor = struct.unpack(">h", data[offset:offset+2])[0] / 10.0
                vesc_data["temp_motor"] = temp_motor
                offset += 2
            else:
                vesc_data["temp_motor"] = 0.0
            
            # Mask bit 2: current_motor (avg_motor_current) - float32 with scale 1e2
            if len(data) >= offset + 4:
                current_motor = struct.unpack(">i", data[offset:offset+4])[0] / 100.0
                vesc_data["current_motor"] = current_motor
                offset += 4
            else:
                vesc_data["current_motor"] = 0.0
            
            # Mask bit 3: current_in (avg_input_current) - float32 with scale 1e2
            if len(data) >= offset + 4:
                current_in = struct.unpack(">i", data[offset:offset+4])[0] / 100.0
                vesc_data["current_in"] = current_in
                offset += 4
            else:
                vesc_data["current_in"] = 0.0
            
            # Mask bit 4: id (avg_id) - float32 with scale 1e2
            if len(data) >= offset + 4:
                current_id = struct.unpack(">i", data[offset:offset+4])[0] / 100.0
                vesc_data["current_id"] = current_id
                offset += 4
            else:
                vesc_data["current_id"] = 0.0
            
            # Mask bit 5: iq (avg_iq) - float32 with scale 1e2
            if len(data) >= offset + 4:
                current_iq = struct.unpack(">i", data[offset:offset+4])[0] / 100.0
                vesc_data["current_iq"] = current_iq
                offset += 4
            else:
                vesc_data["current_iq"] = 0.0
            
            # Mask bit 6: duty_now - float16 with scale 1e3
            if len(data) >= offset + 2:
                duty_cycle = struct.unpack(">h", data[offset:offset+2])[0] / 1000.0
                vesc_data["duty_cycle"] = duty_cycle
                offset += 2
            else:
                vesc_data["duty_cycle"] = 0.0
            
            # Mask bit 7: rpm - float32 with scale 1e0 (no scaling)
            if len(data) >= offset + 4:
                rpm = struct.unpack(">i", data[offset:offset+4])[0]  # No division, scale is 1e0
                vesc_data["rpm"] = rpm
                offset += 4
            else:
                vesc_data["rpm"] = 0
                vesc_data["current_id"] = current_id
                offset += 4
            
            # Mask bit 8: v_in (input_voltage) - float16 with scale 1e1
            if len(data) >= offset + 2:
                input_voltage = struct.unpack(">h", data[offset:offset+2])[0] / 10.0
                vesc_data["input_voltage"] = input_voltage
                offset += 2
            else:
                vesc_data["input_voltage"] = 0.0
            
            # Mask bit 9: amp_hours - float32 with scale 1e4
            if len(data) >= offset + 4:
                amp_hours = struct.unpack(">i", data[offset:offset+4])[0] / 10000.0
                vesc_data["amp_hours"] = amp_hours
                offset += 4
            else:
                vesc_data["amp_hours"] = 0.0
            
            # Mask bit 10: amp_hours_charged - float32 with scale 1e4
            if len(data) >= offset + 4:
                amp_hours_charged = struct.unpack(">i", data[offset:offset+4])[0] / 10000.0
                vesc_data["amp_hours_charged"] = amp_hours_charged
                offset += 4
            else:
                vesc_data["amp_hours_charged"] = 0.0
            
            # Mask bit 11: watt_hours - float32 with scale 1e4
            if len(data) >= offset + 4:
                watt_hours = struct.unpack(">i", data[offset:offset+4])[0] / 10000.0
                vesc_data["watt_hours"] = watt_hours
                offset += 4
            else:
                vesc_data["watt_hours"] = 0.0
            
            # Mask bit 12: watt_hours_charged - float32 with scale 1e4
            if len(data) >= offset + 4:
                watt_hours_charged = struct.unpack(">i", data[offset:offset+4])[0] / 10000.0
                vesc_data["watt_hours_charged"] = watt_hours_charged
                offset += 4
            else:
                vesc_data["watt_hours_charged"] = 0.0
            
            # Mask bit 13: tachometer - int32 (no scaling)
            if len(data) >= offset + 4:
                tachometer = struct.unpack(">i", data[offset:offset+4])[0]
                vesc_data["tachometer"] = tachometer
                offset += 4
            else:
                vesc_data["tachometer"] = 0
            
            # Mask bit 14: tachometer_abs - int32 (no scaling)
            if len(data) >= offset + 4:
                tachometer_abs = struct.unpack(">i", data[offset:offset+4])[0]
                vesc_data["tachometer_abs"] = tachometer_abs
                offset += 4
            else:
                vesc_data["tachometer_abs"] = 0
            
            # Mask bit 15: fault_code - uint8 (single byte)
            if len(data) >= offset + 1:
                fault_code = data[offset]
                vesc_data["fault_code"] = fault_code
                offset += 1
            else:
                vesc_data["fault_code"] = 0
            
            # Additional fields beyond the required ones for full protocol compatibility:
            # Mask bit 16: pid_pos - float32 with scale 1e6 (if present)
            # Mask bit 17: vesc_id - uint8 (if present)
            # ... etc.
            
            # Add raw data for debugging
            vesc_data["raw_data"] = data
            
            # Show parsed data for debugging  
            rospy.logdebug(f"Motor {self.motor_id} telemetry: "
                         f"Voltage={vesc_data['input_voltage']:.1f}V, "
                         f"Current={vesc_data['current_motor']:.2f}A, "
                         f"RPM={vesc_data['rpm']}, "
                         f"FET_Temp={vesc_data['temp_fet']:.1f}°C, "
                         f"Motor_Temp={vesc_data['temp_motor']:.1f}°C, "
                         f"Duty={vesc_data['duty_cycle']:.3f}, "
                         f"Fault={vesc_data['fault_code']}")
            rospy.logdebug(f"Raw data length: {len(data)} bytes, Data: {data.hex()}")

            # Update shared list
            with data_lock:
                vesc_data_list[self.motor_id] = vesc_data

            return vesc_data
        except (serial.SerialException, struct.error) as e:
            rospy.logerr(f"Error al obtener valores de {self.serial_port} ({self.motor_id}): {e}")
            return None

    @staticmethod
    def current_motor(data):
        # Motor current is at offset 4-8 in the official VESC protocol (mask bit 2)
        return struct.unpack(">i", data[4:8])[0] / 100.0 if len(data) >= 8 else 0.0

    @staticmethod
    def temp_mos1(data):
        # FET temperature is at offset 0-2 in the official VESC protocol (mask bit 0)
        return struct.unpack(">h", data[0:2])[0] / 10.0 if len(data) >= 2 else 0.0

    @staticmethod
    def temp_motor(data):
        # Motor temperature is at offset 2-4 in the official VESC protocol (mask bit 1)
        return struct.unpack(">h", data[2:4])[0] / 10.0 if len(data) >= 4 else 0.0

class RobotSystem:
    def __init__(self):
        # Initialize ROS first
        rospy.init_node('robot_system', anonymous=True)
        
        # Load configuration from JSON file
        self.config_path = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'config.json')
        rospy.loginfo(f"Config path calculated as: {self.config_path}")
        rospy.loginfo(f"Config file exists: {os.path.exists(self.config_path)}")
        self.load_config()
        
        self.vesc_controllers = []
        self.vesc_motors = [None] * 10  # Extended to 10 motors
        self.threads = []
        self.data_lock = threading.Lock()
        self.vesc_data_list = defaultdict(dict)
        self.running_flag = [True]
        
        # Button debounce variables
        self.button_states = [False] * 12  # Track button states
        self.last_button_time = [0.0] * 12  # Track last button press times
        self.debounce_delay = 0.3  # 300ms debounce delay
        

        
        # Pitch motor special behavior control
        self.pitch_always_send_enabled = rospy.get_param("~pitch_always_send", True)  # Enable/disable always send behavior for Pitch motor
        
        # Motor connection status tracking
        self.motor_connection_status = [False] * 10  # Track connection status for each motor
        self.motor_last_seen = ['Never'] * 10  # Track last successful communication timestamp
        self.motor_consecutive_failures = [0] * 10  # Track consecutive failures for each motor
        self.motor_consecutive_successes = [0] * 10  # Track consecutive successes for each motor
        self.CONNECTION_FAILURE_THRESHOLD = 5  # Number of consecutive failures before marking as disconnected
        self.CONNECTION_SUCCESS_THRESHOLD = 3  # Number of consecutive successes before marking as connected
        self.connection_timeout = 5.0  # Timeout in seconds to consider a motor disconnected
        
        # Motor targets tracking for telemetry display
        self.motor_target_rpm = [0.0] * 10  # Current target RPM for each motor
        self.motor_target_duty_cycle = [0.0] * 10  # Current target duty cycle for each motor
        self.controller_inputs = ["No input"] * 10  # Controller input descriptions for each motor
        
        # Initialize some test targets to verify publishing works
        self.motor_target_rpm[0] = 100.0  # Test value for Motor 1
        self.motor_target_duty_cycle[4] = 0.1  # Test value for Motor 5
        self.controller_inputs[0] = "Test RPM"
        self.controller_inputs[4] = "Test Duty"

        # Motor testing variables
        self.motor_test_enabled = [False] * 10  # Track which motors are being tested
        self.motor_test_mode = [0] * 10  # Test mode for each motor: 0 = RPM, 1 = Duty Cycle
        self.motor_test_value = [0.0] * 10  # Test value for each motor
        self.motor_test_previous_state = [False] * 10  # Track previous test state to detect when test stops

        self.BAUDRATE = 115200

        self.rate = rospy.Rate(30)
        self.sensor_pub = rospy.Publisher('sensor_data', Data, queue_size=10)
        self.rpm_limits_pub = rospy.Publisher('rpm_limits', RPMLimits, queue_size=1, latch=True)
        self.robot_status_pub = rospy.Publisher('robot_status', RobotStatus, queue_size=1, latch=True)
        self.motor_inversion_pub = rospy.Publisher('motor_inversion', MotorInversion, queue_size=1, latch=True)
        self.motor_names_pub = rospy.Publisher('motor_names', MotorNames, queue_size=1, latch=True)
        self.motor_control_modes_pub = rospy.Publisher('motor_control_modes', MotorControlModes, queue_size=1, latch=True)
        self.individual_motor_limits_pub = rospy.Publisher('individual_motor_limits', IndividualMotorLimits, queue_size=1, latch=True)
        self.motor_connection_status_pub = rospy.Publisher('motor_connection_status', MotorConnectionStatus, queue_size=1, latch=True)
        self.motor_targets_pub = rospy.Publisher('motor_targets', MotorTargets, queue_size=1)
        self.dhat_rpm_pub = rospy.Publisher('dhat_rpm', Float32, queue_size=1, latch=True)
        rospy.Subscriber('control_state', ControlState, self.control_callback)
        rospy.Subscriber('set_rpm_limits', RPMLimits, self.set_rpm_limits_callback)
        rospy.Subscriber('set_motor_inversion', MotorInversion, self.set_motor_inversion_callback)
        rospy.Subscriber('set_motor_control_modes', MotorControlModes, self.set_motor_control_modes_callback)
        rospy.Subscriber('set_individual_motor_limits', IndividualMotorLimits, self.set_individual_motor_limits_callback)
        rospy.Subscriber('individual_motor_test', IndividualMotorTest, self.individual_motor_test_callback)
        rospy.Subscriber('toggle_pitch_always_send', String, self.toggle_pitch_always_send_callback)
        rospy.Subscriber('save_config', String, self.save_config_callback)
        rospy.Subscriber('config_update', String, self.config_update_callback)
        rospy.Subscriber('restart_motors', String, self.restart_motors_callback)
        rospy.Subscriber('set_dhat_rpm', Float32, self.set_dhat_rpm_callback)
        
        # Publish initial RPM limits, robot status, motor inversion settings, motor names, control modes, individual limits, connection status, and motor targets
        self.publish_rpm_limits()
        self.publish_robot_status()
        self.publish_motor_inversion_settings()
        self.publish_motor_names()
        self.publish_motor_control_modes()
        self.publish_individual_motor_limits()
        self.publish_motor_connection_status()
        self.publish_motor_targets()
        self.publish_dhat_rpm()

        # Initialize based on mode
        self.initialize_hardware()
        
        # Give publishers time to establish connections and re-publish initial data
        rospy.sleep(1.0)
        self.publish_rpm_limits()
        self.publish_robot_status()
        self.publish_motor_inversion_settings()
        self.publish_motor_names()
        self.publish_motor_control_modes()
        self.publish_individual_motor_limits()
        self.publish_motor_connection_status()
        self.publish_motor_targets()
        rospy.loginfo("Initial configuration data published and re-published after delay")

    def load_config(self):
        """Load configuration from JSON file"""
        try:
            if os.path.exists(self.config_path):
                with open(self.config_path, 'r') as f:
                    self.config = json.load(f)
                rospy.loginfo(f"Loaded configuration from {self.config_path}")
            else:
                rospy.logwarn(f"Config file not found at {self.config_path}, using defaults")
                self.create_default_config()
                
            # Extract configuration values
            global_settings = self.config.get('global_settings', {})
            self.mobility_max_rpm = global_settings.get('mobility_max_rpm', 5000.0)
            self.flipper_max_rpm = global_settings.get('flipper_max_rpm', 5000.0)
            self.dhat_rpm = global_settings.get('dhat_rpm', 2000.0)  # D-Hat movement speed
            self.control_mode = global_settings.get('control_mode', 0)
            # Validate control_mode after removing gripper mode (mode 2)
            if self.control_mode >= 2:
                self.control_mode = 1  # Default to arm mode if it was gripper mode
                rospy.loginfo("Control mode was gripper (2), changed to arm mode (1)")
            
            # Extract motor configurations
            motors = self.config.get('motors', [])
            self.motor_names = []
            self.SERIAL_PORTS = {}
            self.motor_inversions = []
            self.motor_control_modes = []
            self.individual_rpm_limits = []
            self.individual_duty_cycle_limits = []
            
            rospy.loginfo(f"Loading configuration for {len(motors)} motors")
            
            for i, motor in enumerate(motors):
                motor_name = motor.get('name', f'Motor {i+1}')
                serial_port = motor.get('serial_port', f'/dev/ttyACM{i}')
                inverted = motor.get('inverted', False)
                control_mode = motor.get('control_mode', 0)
                rpm_limit = motor.get('rpm_limit', 5000.0)
                duty_cycle_limit = motor.get('duty_cycle_limit', 0.8)
                
                self.motor_names.append(motor_name)
                self.SERIAL_PORTS[serial_port] = {
                    "direction": 1, 
                    "motor_name": motor_name
                }
                self.motor_inversions.append(inverted)
                self.motor_control_modes.append(control_mode)
                self.individual_rpm_limits.append(rpm_limit)
                self.individual_duty_cycle_limits.append(duty_cycle_limit)
                
                rospy.loginfo(f"Motor {i+1}: {motor_name}, Port: {serial_port}, Inverted: {inverted}, Mode: {control_mode}, RPM: {rpm_limit}, Duty: {duty_cycle_limit}")
                
                # Debug: Verify what was actually read from config
                rospy.logdebug(f"Config debug - Motor {i+1} raw inverted value: {motor.get('inverted')} -> processed: {inverted}")
                
            # Create motor dictionary for compatibility
            self.MOTOR_DICT = {}
            for i, name in enumerate(self.motor_names):
                self.MOTOR_DICT[f"Motor {i+1}"] = name
            
            rospy.loginfo(f"Final motor inversions: {self.motor_inversions}")
            rospy.loginfo(f"Final motor names: {self.motor_names}")
            rospy.loginfo(f"Final MOTOR_DICT: {self.MOTOR_DICT}")
            rospy.loginfo(f"Final SERIAL_PORTS: {self.SERIAL_PORTS}")
                
        except FileNotFoundError:
            rospy.logwarn(f"Config file not found at {self.config_path}, creating default config")
            self.create_default_config()
        except json.JSONDecodeError as e:
            rospy.logerr(f"Error parsing configuration JSON: {e}")
            rospy.logerr("Using default configuration due to parse error")
            self.create_default_config()
        except Exception as e:
            rospy.logerr(f"Error loading configuration: {e}")
            rospy.logerr("Using default configuration due to error")
            self.create_default_config()
    
    def create_default_config(self):
        """Create default configuration"""
        rospy.logwarn("Creating default configuration - this will overwrite any existing settings!")
        self.config = {
            "global_settings": {
                "mobility_max_rpm": 5000.0,
                "flipper_max_rpm": 5000.0,
                "dhat_rpm": 2000.0,
                "control_mode": 0
            },
            "motors": [
                {"name": "Flipper Trasero", "serial_port": "/dev/ttyACM2", "inverted": False, "control_mode": 0, "rpm_limit": 5000.0, "duty_cycle_limit": 0.8},
                {"name": "Track Izquierdo", "serial_port": "/dev/ttyACM4", "inverted": False, "control_mode": 0, "rpm_limit": 5000.0, "duty_cycle_limit": 0.8},
                {"name": "Track Derecho", "serial_port": "/dev/ttyACM5", "inverted": False, "control_mode": 0, "rpm_limit": 5000.0, "duty_cycle_limit": 0.8},
                {"name": "Flipper Delantero", "serial_port": "/dev/ttyACM6", "inverted": False, "control_mode": 0, "rpm_limit": 5000.0, "duty_cycle_limit": 0.8},
                {"name": "Cadera", "serial_port": "/dev/ttyACM1", "inverted": False, "control_mode": 1, "rpm_limit": 3000.0, "duty_cycle_limit": 0.6},
                {"name": "Hombro", "serial_port": "/dev/ttyACM7", "inverted": False, "control_mode": 1, "rpm_limit": 3000.0, "duty_cycle_limit": 0.2},
                {"name": "Codo", "serial_port": "/dev/ttyACM3", "inverted": False, "control_mode": 1, "rpm_limit": 3000.0, "duty_cycle_limit": 0.2},
                {"name": "Roll", "serial_port": "/dev/ttyACM11", "inverted": False, "control_mode": 1, "rpm_limit": 2000.0, "duty_cycle_limit": 0.15},
                {"name": "Pitch", "serial_port": "/dev/ttyACM10", "inverted": False, "control_mode": 1, "rpm_limit": 1000.0, "duty_cycle_limit": 0.3},
                {"name": "Grip", "serial_port": "/dev/ttyACM0", "inverted": False, "control_mode": 1, "rpm_limit": 1000.0, "duty_cycle_limit": 0.1}
            ]
        }
        rospy.logwarn("Default configuration created. Use save_config() to persist to file if needed.")
        # Note: Not automatically saving to preserve any existing config file
        
        # Extract configuration values from default config
        global_settings = self.config.get('global_settings', {})
        self.mobility_max_rpm = global_settings.get('mobility_max_rpm', 5000.0)
        self.flipper_max_rpm = global_settings.get('flipper_max_rpm', 5000.0)
        self.control_mode = global_settings.get('control_mode', 0)
        
        # Extract motor configurations from default config
        motors = self.config.get('motors', [])
        self.motor_names = []
        self.SERIAL_PORTS = {}
        self.motor_inversions = []
        self.motor_control_modes = []
        self.individual_rpm_limits = []
        self.individual_duty_cycle_limits = []
        
        rospy.loginfo(f"Processing default configuration for {len(motors)} motors")
        
        for i, motor in enumerate(motors):
            motor_name = motor.get('name', f'Motor {i+1}')
            serial_port = motor.get('serial_port', f'/dev/ttyACM{i}')
            inverted = motor.get('inverted', False)
            control_mode = motor.get('control_mode', 0)
            rpm_limit = motor.get('rpm_limit', 5000.0)
            duty_cycle_limit = motor.get('duty_cycle_limit', 0.8)
            
            self.motor_names.append(motor_name)
            self.SERIAL_PORTS[serial_port] = {
                "direction": 1, 
                "motor_name": motor_name
            }
            self.motor_inversions.append(inverted)
            self.motor_control_modes.append(control_mode)
            self.individual_rpm_limits.append(rpm_limit)
            self.individual_duty_cycle_limits.append(duty_cycle_limit)
            
        # Create motor dictionary for compatibility
        self.MOTOR_DICT = {}
        for i, name in enumerate(self.motor_names):
            self.MOTOR_DICT[f"Motor {i+1}"] = name
            
        rospy.loginfo("Default configuration processing completed")
    
    def save_config(self):
        """Save current configuration to JSON file"""
        try:
            # Update config with current values
            self.config['global_settings']['mobility_max_rpm'] = self.mobility_max_rpm
            self.config['global_settings']['flipper_max_rpm'] = self.flipper_max_rpm
            self.config['global_settings']['control_mode'] = self.control_mode
            
            # Update motor configurations
            for i, motor in enumerate(self.config['motors']):
                if i < len(self.motor_inversions):
                    motor['inverted'] = self.motor_inversions[i]
                if i < len(self.motor_control_modes):
                    motor['control_mode'] = self.motor_control_modes[i]
                if i < len(self.individual_rpm_limits):
                    motor['rpm_limit'] = self.individual_rpm_limits[i]
                if i < len(self.individual_duty_cycle_limits):
                    motor['duty_cycle_limit'] = self.individual_duty_cycle_limits[i]
            
            with open(self.config_path, 'w') as f:
                json.dump(self.config, f, indent=2)
            rospy.loginfo(f"Configuration saved to {self.config_path}")
        except Exception as e:
            rospy.logerr(f"Error saving configuration: {e}")
    
    def save_config_callback(self, msg):
        """Handle save config requests from ROS"""
        self.save_config()

    def config_update_callback(self, msg):
        """Handle configuration updates from GUI"""
        try:
            # Check if this is a simple refresh request
            if msg.data.strip().lower() == "refresh":
                rospy.loginfo("Received refresh request from GUI - republishing configuration data")
                
                # Republish all configuration data
                self.publish_rpm_limits()
                self.publish_robot_status()
                self.publish_motor_inversion_settings()
                self.publish_motor_names()
                self.publish_motor_control_modes()
                self.publish_individual_motor_limits()
                self.publish_motor_connection_status()
                self.publish_motor_targets()
                
                rospy.loginfo("Configuration data republished in response to refresh request")
                return
            
            # Parse the received JSON configuration
            new_config = json.loads(msg.data)
            rospy.loginfo("Received configuration update from GUI")
            
            # Update the current configuration
            old_config = self.config.copy()
            self.config = new_config
            
            # Update global settings
            if "global_settings" in new_config:
                global_settings = new_config["global_settings"]
                self.mobility_max_rpm = global_settings.get("mobility_max_rpm", 5000.0)
                self.flipper_max_rpm = global_settings.get("flipper_max_rpm", 5000.0)
                self.control_mode = global_settings.get("control_mode", 0)
                rospy.loginfo(f"Updated global settings - Mobility: {self.mobility_max_rpm}, Flipper: {self.flipper_max_rpm}")
            
            # Update motor configurations
            if "motors" in new_config:
                motors = new_config["motors"]
                
                # Update motor names
                self.motor_names = [motor.get("name", f"Motor {i+1}") for i, motor in enumerate(motors)]
                
                # Update motor inversions
                self.motor_inversions = [motor.get("inverted", False) for motor in motors]
                
                # Update motor control modes
                self.motor_control_modes = [motor.get("control_mode", 0) for motor in motors]
                
                # Update individual motor limits
                self.individual_rpm_limits = [motor.get("rpm_limit", 5000.0) for motor in motors]
                self.individual_duty_cycle_limits = [motor.get("duty_cycle_limit", 0.8) for motor in motors]
                
                # Update serial ports and check if they changed
                new_serial_ports = {}
                serial_ports_changed = False
                
                for i, motor in enumerate(motors):
                    serial_port = motor.get("serial_port", f"/dev/ttyACM{i}")
                    new_serial_ports[serial_port] = {
                        "direction": 1,
                        "motor_name": motor.get("name", f"Motor {i+1}")
                    }
                    
                    # Check if serial port changed
                    if i < len(old_config.get("motors", [])):
                        old_port = old_config["motors"][i].get("serial_port", f"/dev/ttyACM{i}")
                        if serial_port != old_port:
                            serial_ports_changed = True
                            rospy.loginfo(f"Serial port changed for Motor {i+1}: {old_port} -> {serial_port}")
                
                self.SERIAL_PORTS = new_serial_ports
                
                rospy.loginfo(f"Updated motor configurations for {len(motors)} motors")
            
            # Save the updated configuration to file
            self.save_config()
            
            # Republish updated settings
            self.publish_rpm_limits()
            self.publish_robot_status()
            self.publish_motor_inversion_settings()
            self.publish_motor_names()
            self.publish_motor_control_modes()
            self.publish_individual_motor_limits()
            
            rospy.loginfo("Configuration update completed successfully")
            
            # Check if motor restart is needed due to serial port changes
            if serial_ports_changed:
                rospy.logwarn("Serial ports have changed. Motor restart may be required for changes to take effect.")
            
        except json.JSONDecodeError as e:
            rospy.logerr(f"Failed to parse configuration JSON: {e}")
        except Exception as e:
            rospy.logerr(f"Failed to update configuration: {e}")

    def restart_motors_callback(self, msg):
        """Handle motor restart requests from GUI"""
        try:
            rospy.loginfo("Received motor restart request from GUI")
            
            # Stop all current VESC controllers
            self.running_flag[0] = False
            
            # Wait for threads to finish
            rospy.loginfo("Stopping current motor threads...")
            for thread in self.threads:
                if thread.is_alive():
                    thread.join(timeout=2.0)
            
            # Stop aggregator thread
            if hasattr(self, 'aggregator_thread') and self.aggregator_thread.is_alive():
                self.aggregator_thread.join(timeout=2.0)
            
            # Disconnect all controllers
            for vesc in self.vesc_controllers:
                vesc.disconnect()
            
            # Clear controller list
            self.vesc_controllers.clear()
            self.threads.clear()
            self.vesc_motors = [None] * 10
            
            # Reset connection tracking
            self.motor_consecutive_failures = [0] * 10
            self.motor_consecutive_successes = [0] * 10
            self.motor_connection_status = [False] * 10
            self.motor_last_seen = ["Never"] * 10
            
            # Reset running flag
            self.running_flag[0] = True
            
            # Re-initialize hardware with new configuration
            rospy.loginfo("Restarting motors with new configuration...")
            self.initialize_hardware()
            
            rospy.loginfo("Motor restart completed successfully")
            
        except Exception as e:
            rospy.logerr(f"Failed to restart motors: {e}")

    def initialize_hardware(self):
        """Initialize hardware mode with real VESC controllers"""
        rospy.loginfo("Starting in HARDWARE MODE")
        
        # Reset all connection tracking counters
        self.motor_consecutive_failures = [0] * 10
        self.motor_consecutive_successes = [0] * 10
        self.motor_connection_status = [False] * 10
        self.motor_last_seen = ["Never"] * 10
        
        motor_ids = [f"Motor {i+1}" for i in range(10)]  # Motors 1-10
        for i, (port, config) in enumerate(self.SERIAL_PORTS.items()):
            if i < len(motor_ids):
                vesc = VESCController(port, motor_ids[i], self.BAUDRATE)
                self.vesc_controllers.append(vesc)
                if i < 10:
                    self.vesc_motors[i] = vesc
                
                # Try to connect, but don't fail if connection doesn't work
                if vesc.connect():
                    rospy.loginfo(f"Successfully connected to {port} ({motor_ids[i]} - {config.get('motor_name', 'Unknown')})")
                    # Initialize as connected with enough successes to pass threshold
                    self.motor_consecutive_successes[i] = self.CONNECTION_SUCCESS_THRESHOLD
                    self.motor_connection_status[i] = True
                    current_time = rospy.Time.now()
                    self.motor_last_seen[i] = current_time.to_sec()
                else:
                    rospy.logwarn(f"Failed to connect to {port} ({motor_ids[i]} - {config.get('motor_name', 'Unknown')}), will retry during operation")
                    # Initialize as disconnected
                    self.motor_consecutive_failures[i] = self.CONNECTION_FAILURE_THRESHOLD
                    self.motor_connection_status[i] = False

        # Start hardware threads
        self.aggregator_thread = threading.Thread(
            target=self.aggregate_data,
            args=(self.data_lock, self.vesc_data_list, self.running_flag)
        )
        self.aggregator_thread.start()

        for vesc in self.vesc_controllers:
            thread = threading.Thread(target=self.motor_thread, args=(vesc,))
            self.threads.append(thread)
            thread.start()

    def motor_thread(self, vesc):
        while not rospy.is_shutdown() and self.running_flag[0]:
            try:
                # Get motor index from motor_id (e.g., "Motor 1" -> index 0)
                motor_index = int(vesc.motor_id.split()[-1]) - 1
                
                # Check if connection is still active
                if not vesc.ser or not vesc.ser.is_open:
                    # Mark as consecutive failure
                    self.motor_consecutive_successes[motor_index] = 0
                    self.motor_consecutive_failures[motor_index] += 1
                    
                    # Only update status if we've reached the failure threshold
                    if (self.motor_consecutive_failures[motor_index] >= self.CONNECTION_FAILURE_THRESHOLD and 
                        self.motor_connection_status[motor_index]):
                        self.update_motor_connection_status(motor_index, False)
                        
                    rospy.logwarn(f"Connection lost for {vesc.motor_id}, attempting reconnect...")
                    if vesc.connect():
                        rospy.loginfo(f"Reconnected to {vesc.motor_id}")
                        # Reset failure count on successful reconnect
                        self.motor_consecutive_failures[motor_index] = 0
                        self.motor_consecutive_successes[motor_index] = 1
                        self.update_motor_connection_status(motor_index, True)
                    else:
                        time.sleep(1.0)
                        continue
                
                data = vesc.get_values(self.data_lock, self.vesc_data_list)
                if data:
                    # Motor responded successfully
                    self.motor_consecutive_failures[motor_index] = 0
                    self.motor_consecutive_successes[motor_index] += 1
                    
                    # Only update status if we've reached the success threshold
                    if (self.motor_consecutive_successes[motor_index] >= self.CONNECTION_SUCCESS_THRESHOLD and 
                        not self.motor_connection_status[motor_index]):
                        self.update_motor_connection_status(motor_index, True)
                        
                    rospy.logdebug(f"{vesc.motor_id}: RPM={data['rpm']}, Fault={data['fault_code']}")
                else:
                    # No data received - count as failure
                    self.motor_consecutive_successes[motor_index] = 0
                    self.motor_consecutive_failures[motor_index] += 1
                    
                    # Only update status if we've reached the failure threshold
                    if (self.motor_consecutive_failures[motor_index] >= self.CONNECTION_FAILURE_THRESHOLD and 
                        self.motor_connection_status[motor_index]):
                        self.update_motor_connection_status(motor_index, False)
                        rospy.logwarn(f"Motor {vesc.motor_id} marked as disconnected after {self.CONNECTION_FAILURE_THRESHOLD} consecutive failures")
                
                # Add small delay between operations
                time.sleep(0.03)
                
            except Exception as e:
                # Error occurred - count as failure
                motor_index = int(vesc.motor_id.split()[-1]) - 1
                self.motor_consecutive_successes[motor_index] = 0
                self.motor_consecutive_failures[motor_index] += 1
                
                # Only update status if we've reached the failure threshold
                if (self.motor_consecutive_failures[motor_index] >= self.CONNECTION_FAILURE_THRESHOLD and 
                    self.motor_connection_status[motor_index]):
                    self.update_motor_connection_status(motor_index, False)
                    
                rospy.logerr(f"Error in motor thread for {vesc.motor_id}: {e}")
                time.sleep(0.5)
                break

    def aggregate_data(self, data_lock, vesc_data_list, running_flag):
        while not rospy.is_shutdown() and running_flag[0]:
            with data_lock:
                if not vesc_data_list:
                    rospy.loginfo("No hay datos disponibles para promediar/sumar.")
                else:
                    voltages = [data["input_voltage"] for data in vesc_data_list.values()]
                    currents = [data["current_in"] for data in vesc_data_list.values()]
                    avg_voltage = sum(voltages) / len(voltages) if voltages else 0.0
                    total_current = sum(currents) if currents else 0.0
                    rospy.loginfo(f"Voltaje promedio: {avg_voltage:.2f} V, Amperaje total: {total_current:.2f} A")
            time.sleep(1.0)

    def generate_fallback_data(self):
        return {
            "input_voltage": 0.0,
            "current_motor": 0.0,
            "current_in": 0.0,
            "temp_fet": 0.0,
            "temp_motor": 0.0,
            "rpm": 0.0,
            "duty_cycle": 0.0,
            "fault_code": 0,
            "raw_data": b""
        }

    def publish_sensor_data(self):
        """Publish sensor data from all connected VESCs"""
        try:
            data = Data()
            
            # Get data from real VESCs
            sensor_values = []
            with self.data_lock:
                for vesc in self.vesc_controllers:
                    motor_data = self.vesc_data_list.get(vesc.motor_id, {})
                    if motor_data:
                        sensor_values.extend([
                            motor_data.get('input_voltage', 0.0),
                            motor_data.get('current_in', 0.0),
                            motor_data.get('temp_fet', 0.0),
                            motor_data.get('temp_motor', 0.0),
                            motor_data.get('rpm', 0.0),
                            motor_data.get('duty_cycle', 0.0),
                            motor_data.get('fault_code', 0.0)
                        ])
                    else:
                        # Default values for disconnected motors (7 values now)
                        sensor_values.extend([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            
            data.sensors = sensor_values
            self.sensor_pub.publish(data)
            
        except Exception as e:
            rospy.logerr(f"Error publishing sensor data: {e}")
    
    def apply_motor_inversion(self, motor_index, rpm):
        """Apply motor inversion if enabled for the specified motor"""
        try:
            if motor_index < len(self.motor_inversions) and self.motor_inversions[motor_index]:
                inverted_rpm = -rpm
                rospy.logdebug(f"Motor {motor_index + 1}: Applied inversion {rpm} -> {inverted_rpm}")
                return inverted_rpm
            return rpm
        except Exception as e:
            rospy.logerr(f"Error applying motor inversion for motor {motor_index + 1}: {e}")
            return rpm

    def left_motor_joystick(self, msg):
        X = msg.axes[0]
        Y = msg.axes[1]
        
        # Calculate target RPM values
        mov_left_motor = (X + Y) * self.mobility_max_rpm
        mov_right_motor = (X - Y) * self.mobility_max_rpm
        
        # Apply motor inversion - removed manual inversion for consistency
        left_rpm = self.apply_motor_inversion(1, int(mov_left_motor))  # Motor 2 (index 1)
        right_rpm = self.apply_motor_inversion(2, int(mov_right_motor))  # Motor 3 (index 2)
        
        # Update motor targets with controller inputs
        self.update_motor_targets(1, target_rpm=left_rpm, controller_input=f"L-Joy({X:.2f},{Y:.2f})")  # Motor 2
        self.update_motor_targets(2, target_rpm=right_rpm, controller_input=f"L-Joy({X:.2f},{Y:.2f})")  # Motor 3
        
        # Only send commands if there's actual joystick input
        if abs(X) > 0.01 or abs(Y) > 0.01:  # Small deadzone to avoid noise
            if self.vesc_motors[1]:
                self.vesc_motors[1].send_rpm(left_rpm)
                rospy.logdebug(f"Motor 2 (Left): RPM={left_rpm} (Invert: {self.motor_inversions[1] if len(self.motor_inversions) > 1 else False})")
            if self.vesc_motors[2]:
                self.vesc_motors[2].send_rpm(right_rpm)
                rospy.logdebug(f"Motor 3 (Right): RPM={right_rpm} (Invert: {self.motor_inversions[2] if len(self.motor_inversions) > 2 else False})")
        else:
            # Zero input - clear targets for mobility motors
            self.update_motor_targets(1, target_rpm=0.0, controller_input="No input")  # Motor 2
            self.update_motor_targets(2, target_rpm=0.0, controller_input="No input")  # Motor 3

    def flippers_joystick(self, msg):
        """Handle flipper control with right joystick axes - direct control without mode selection"""
        
        # Right joystick Y-axis (axes[3]) controls rear flipper (Motor 1)
        if len(msg.axes) > 3:
            rear_flipper_input = msg.axes[3]
            
            # Calculate target RPM for rear flipper
            rear_rpm = int(rear_flipper_input * self.flipper_max_rpm)
            rear_flipper_rpm = self.apply_motor_inversion(0, rear_rpm)  # Motor 1 (index 0) - removed manual inversion
            
            # Update targets and send commands if there's actual input
            if abs(rear_flipper_input) > 0.01:  # Small deadzone to avoid noise
                self.update_motor_targets(0, target_rpm=rear_flipper_rpm, controller_input=f"R-Joy-Y({rear_flipper_input:.2f})")
                if self.vesc_motors[0]:
                    self.vesc_motors[0].send_rpm(rear_flipper_rpm)
                    rospy.logdebug(f"Rear Flipper (Motor 1): RPM={rear_flipper_rpm} (Invert: {self.motor_inversions[0] if len(self.motor_inversions) > 0 else False})")
            else:
                # No input - clear rear flipper target
                self.update_motor_targets(0, target_rpm=0.0, controller_input="No input")
        
        # Right joystick trigger/axis (axes[4]) controls front flipper (Motor 4)  
        if len(msg.axes) > 4:
            front_flipper_input = msg.axes[4]
            
            # Calculate target RPM for front flipper
            front_rpm = int(front_flipper_input * self.flipper_max_rpm)
            front_flipper_rpm = self.apply_motor_inversion(3, front_rpm)  # Motor 4 (index 3) - removed manual inversion
            
            # Update targets and send commands if there's actual input
            if abs(front_flipper_input) > 0.01:  # Small deadzone to avoid noise
                self.update_motor_targets(3, target_rpm=front_flipper_rpm, controller_input=f"R-Trigger({front_flipper_input:.2f})")
                if self.vesc_motors[3]:
                    self.vesc_motors[3].send_rpm(front_flipper_rpm)
                    rospy.logdebug(f"Front Flipper (Motor 4): RPM={front_flipper_rpm} (Invert: {self.motor_inversions[3] if len(self.motor_inversions) > 3 else False})")
            else:
                # No input - clear front flipper target
                self.update_motor_targets(3, target_rpm=0.0, controller_input="No input")

    def set_rpm_limits_callback(self, msg):
        """Callback to update RPM limits from external command"""
        self.mobility_max_rpm = msg.mobility_max_rpm
        self.flipper_max_rpm = msg.flipper_max_rpm
        # Note: lower_arm_max_rpm and upper_arm_max_rpm are ignored since arm motors use individual limits
        
        # Update individual limits for mobility/flipper motors only (motors 1-4)
        self.individual_rpm_limits[1] = self.mobility_max_rpm     # Motor 2 - Track Izquierdo
        self.individual_rpm_limits[2] = self.mobility_max_rpm     # Motor 3 - Track Derecho
        self.individual_rpm_limits[0] = self.flipper_max_rpm      # Motor 1 - Flipper Trasero  
        self.individual_rpm_limits[3] = self.flipper_max_rpm      # Motor 4 - Flipper Delantero
        # Motors 5-10 (arm motors) keep their individual limits unchanged
        
        rospy.loginfo(f"Updated RPM limits - Mobility: {self.mobility_max_rpm}, "
                     f"Flipper: {self.flipper_max_rpm}")
        rospy.loginfo(f"Updated individual RPM limits for mobility/flipper motors to match global limits")
        
        # Save configuration to persist changes
        self.save_config()
        
        # Republish both the global limits and updated individual limits
        self.publish_rpm_limits()
        self.publish_individual_motor_limits()
    
    def publish_motor_inversion_settings(self):
        """Publish current motor inversion settings"""
        try:
            msg = MotorInversion()
            msg.motor_inversions = self.motor_inversions
            self.motor_inversion_pub.publish(msg)
            rospy.loginfo(f"Published motor inversion settings: {self.motor_inversions}")
            
            # Log individual motor inversion states for debugging
            for i, inverted in enumerate(self.motor_inversions):
                motor_name = self.motor_names[i] if i < len(self.motor_names) else f"Motor {i+1}"
                rospy.loginfo(f"  {motor_name} (Motor {i+1}): Inverted = {inverted}")
                
        except Exception as e:
            rospy.logerr(f"Error publishing motor inversion settings: {e}")

    def set_motor_inversion_callback(self, msg):
        """Handle motor inversion updates from GUI"""
        try:
            # Ensure we have enough motor inversions initialized
            while len(self.motor_inversions) < len(msg.motor_inversions):
                self.motor_inversions.append(False)
            
            # Update the motor inversions
            for i in range(len(msg.motor_inversions)):
                if i < len(self.motor_inversions):
                    self.motor_inversions[i] = msg.motor_inversions[i]
            
            rospy.loginfo(f"Robot System Updated motor inversions: {self.motor_inversions}")
            print(f"Robot System Updated motor inversions: {self.motor_inversions}")
            
            # Save configuration to persist changes
            self.save_config()
            
            # Republish the updated settings to confirm the change
            self.publish_motor_inversion_settings()
            
        except Exception as e:
            rospy.logerr(f"Error processing motor inversion update: {e}")
            print(f"Error processing motor inversion update: {e}")

    def set_motor_control_modes_callback(self, msg):
        """Handle motor control mode updates from GUI"""
        try:
            # Ensure we have enough motor control modes initialized
            while len(self.motor_control_modes) < len(msg.motor_control_modes):
                self.motor_control_modes.append(0)  # Default to RPM mode
            
            # Update the motor control modes
            for i in range(len(msg.motor_control_modes)):
                if i < len(self.motor_control_modes):
                    self.motor_control_modes[i] = msg.motor_control_modes[i]
            
            rospy.loginfo(f"Robot System Updated motor control modes: {self.motor_control_modes}")
            print(f"Robot System Updated motor control modes: {self.motor_control_modes}")
            
            # Save configuration to persist changes
            self.save_config()
            
            # Republish the updated settings to confirm the change
            self.publish_motor_control_modes()
            
        except Exception as e:
            rospy.logerr(f"Error processing motor control mode update: {e}")
            print(f"Error processing motor control mode update: {e}")

    def set_individual_motor_limits_callback(self, msg):
        """Handle individual motor limits updates from GUI"""
        try:
            # Update RPM limits
            if len(msg.rpm_limits) == len(self.individual_rpm_limits):
                self.individual_rpm_limits = list(msg.rpm_limits)
            else:
                rospy.logwarn(f"RPM limits array length mismatch: {len(msg.rpm_limits)} vs {len(self.individual_rpm_limits)}")
            
            # Update duty cycle limits
            if len(msg.duty_cycle_limits) == len(self.individual_duty_cycle_limits):
                self.individual_duty_cycle_limits = list(msg.duty_cycle_limits)
            else:
                rospy.logwarn(f"Duty cycle limits array length mismatch: {len(msg.duty_cycle_limits)} vs {len(self.individual_duty_cycle_limits)}")
            
            rospy.loginfo(f"Robot System Updated individual motor limits")
            print(f"Robot System Updated individual motor limits")
            
            # Save configuration to persist changes
            self.save_config()
            
            # Republish the updated settings to confirm the change
            self.publish_individual_motor_limits()
            
        except Exception as e:
            rospy.logerr(f"Error processing individual motor limits update: {e}")
            print(f"Error processing individual motor limits update: {e}")

    def individual_motor_test_callback(self, msg):
        """Handle individual motor test commands from GUI"""
        try:
            motor_index = msg.motor_index
            
            # Validate motor index
            if motor_index < 0 or motor_index >= 10:
                rospy.logwarn(f"Invalid motor index: {motor_index}")
                return
                
            # Log the received command for debugging
            rospy.loginfo(f"Received motor test command: Motor {motor_index + 1}, enable={msg.enable}, mode={msg.control_mode}, value={msg.target_value}")
                
            # Update motor test settings
            self.motor_test_enabled[motor_index] = msg.enable
            self.motor_test_mode[motor_index] = msg.control_mode
            self.motor_test_value[motor_index] = msg.target_value
            
            if msg.enable:
                mode_str = "RPM" if msg.control_mode == 0 else "Duty Cycle"
                rospy.loginfo(f"Motor {motor_index + 1} test ENABLED: {mode_str} mode, target value={msg.target_value}")
                
                # Check if motor exists
                if motor_index < len(self.vesc_motors):
                    if self.vesc_motors[motor_index]:
                        rospy.loginfo(f"Motor {motor_index + 1} is CONNECTED and ready for testing")
                    else:
                        rospy.logwarn(f"Motor {motor_index + 1} is NOT CONNECTED - test may not work")
                else:
                    rospy.logwarn(f"Motor {motor_index + 1} index out of range")
            else:
                rospy.loginfo(f"Motor {motor_index + 1} test DISABLED")
                
        except Exception as e:
            rospy.logerr(f"Error processing individual motor test command: {e}")

    def toggle_pitch_always_send_callback(self, msg):
        """Handle runtime toggle of pitch motor always send behavior"""
        try:
            command = msg.data.lower().strip()
            
            if command == "enable" or command == "on" or command == "true":
                self.pitch_always_send_enabled = True
                rospy.loginfo("Pitch motor 'always send' behavior ENABLED")
            elif command == "disable" or command == "off" or command == "false":
                self.pitch_always_send_enabled = False
                rospy.loginfo("Pitch motor 'always send' behavior DISABLED")
            elif command == "toggle":
                self.pitch_always_send_enabled = not self.pitch_always_send_enabled
                status = "ENABLED" if self.pitch_always_send_enabled else "DISABLED"
                rospy.loginfo(f"Pitch motor 'always send' behavior TOGGLED to: {status}")
            else:
                rospy.logwarn(f"Unknown command for pitch toggle: '{command}'. Use 'enable', 'disable', or 'toggle'")
                return
            
            # Log current state
            status = "ENABLED" if self.pitch_always_send_enabled else "DISABLED"
            rospy.loginfo(f"Pitch motor (Motor 9) always send behavior is now: {status}")
            
        except Exception as e:
            rospy.logerr(f"Error processing pitch always send toggle: {e}")

    def set_dhat_rpm_callback(self, msg):
        """Handle D-Hat RPM updates from GUI"""
        try:
            new_dhat_rpm = msg.data
            
            # Validate RPM value
            if new_dhat_rpm < 0:
                rospy.logwarn(f"Invalid D-Hat RPM value: {new_dhat_rpm}. Must be positive.")
                return
            
            if new_dhat_rpm > 50000:
                rospy.logwarn(f"D-Hat RPM value too high: {new_dhat_rpm}. Maximum is 50000.")
                return
            
            # Update the D-Hat RPM
            self.dhat_rpm = new_dhat_rpm
            rospy.loginfo(f"D-Hat RPM updated to: {self.dhat_rpm}")
            
            # Save configuration
            self.save_config()
            
        except Exception as e:
            rospy.logerr(f"Error processing D-Hat RPM update: {e}")

    def publish_dhat_rpm(self):
        """Publish current D-Hat RPM value"""
        try:
            msg = Float32()
            msg.data = self.dhat_rpm
            self.dhat_rpm_pub.publish(msg)
            rospy.logdebug(f"Published D-Hat RPM: {self.dhat_rpm}")
            
        except Exception as e:
            rospy.logerr(f"Error publishing D-Hat RPM: {e}")

    def publish_motor_commands(self, motor_index, rpm):
        """Publish motor commands to the specified motor"""
        try:
            if motor_index >= len(self.vesc_motors):
                rospy.logwarn(f"Motor index {motor_index + 1} out of range (max: {len(self.vesc_motors)})")
                return
                
            # Hardware mode
            if self.vesc_motors[motor_index]:
                self.vesc_motors[motor_index].send_rpm(rpm)
                motor_name = self.MOTOR_DICT.get(f"Motor {motor_index + 1}", "Unknown")
                rospy.logdebug(f"Motor {motor_index + 1} ({motor_name}): RPM={rpm} (Invert: {self.motor_inversions[motor_index]})")
            else:
                rospy.logwarn(f"Motor {motor_index + 1} not connected")
        except Exception as e:
            rospy.logerr(f"Error publishing motor command to motor {motor_index + 1}: {e}")

    def publish_motor_duty_cycle_commands(self, motor_index, duty_cycle):
        """Publish duty cycle commands to the specified motor"""
        try:
            if motor_index >= len(self.vesc_motors):
                rospy.logwarn(f"Motor index {motor_index + 1} out of range (max: {len(self.vesc_motors)})")
                return
                
            # Hardware mode
            if self.vesc_motors[motor_index]:
                self.vesc_motors[motor_index].send_duty_cycle(duty_cycle)
                motor_name = self.MOTOR_DICT.get(f"Motor {motor_index + 1}", "Unknown")
                rospy.logdebug(f"Motor {motor_index + 1} ({motor_name}): Duty Cycle={duty_cycle:.3f} (Invert: {self.motor_inversions[motor_index]})")
            else:
                rospy.logwarn(f"Motor {motor_index + 1} not connected")
        except Exception as e:
            rospy.logerr(f"Error publishing duty cycle command to motor {motor_index + 1}: {e}")

    def publish_rpm_limits(self):
        """Publish current RPM limits for mobility and flipper motors only"""
        msg = RPMLimits()
        msg.mobility_max_rpm = self.mobility_max_rpm
        msg.flipper_max_rpm = self.flipper_max_rpm
        msg.lower_arm_max_rpm = 0.0  # Not used - arm motors use individual limits
        msg.upper_arm_max_rpm = 0.0  # Not used - arm motors use individual limits
        
        self.rpm_limits_pub.publish(msg)
        rospy.loginfo(f"Published RPM limits - Mobility: {msg.mobility_max_rpm}, "
                     f"Flipper: {msg.flipper_max_rpm}")
        rospy.loginfo("Note: Arm motors use individual limits, not global limits")

    def publish_motor_names(self):
        """Publish motor names from configuration"""
        msg = MotorNames()
        msg.motor_names = self.motor_names
        
        # Add serial ports information
        msg.serial_ports = []
        for motor_name in self.motor_names:
            # Find the serial port for this motor
            serial_port = "Unknown"
            for port, config in self.SERIAL_PORTS.items():
                if config.get("motor_name") == motor_name:
                    serial_port = port
                    break
            msg.serial_ports.append(serial_port)
        
        msg.stamp = rospy.Time.now()
        
        self.motor_names_pub.publish(msg)
        rospy.loginfo(f"Published motor names: {self.motor_names}")
        rospy.loginfo(f"Published serial ports: {msg.serial_ports}")

    def publish_motor_control_modes(self):
        """Publish current motor control modes"""
        msg = MotorControlModes()
        msg.motor_control_modes = self.motor_control_modes
        msg.stamp = rospy.Time.now()
        
        self.motor_control_modes_pub.publish(msg)
        
        # Create readable mode strings for logging
        mode_strings = []
        for i, mode in enumerate(self.motor_control_modes):
            mode_str = "RPM" if mode == 0 else "DUTY"
            motor_name = self.MOTOR_DICT.get(f"Motor {i+1}", f"Motor {i+1}")
            mode_strings.append(f"{motor_name}: {mode_str}")
        
        rospy.loginfo(f"Published motor control modes: {mode_strings}")

    def publish_individual_motor_limits(self):
        """Publish current individual motor limits"""
        msg = IndividualMotorLimits()
        msg.rpm_limits = self.individual_rpm_limits
        msg.duty_cycle_limits = self.individual_duty_cycle_limits
        msg.stamp = rospy.Time.now()
        
        self.individual_motor_limits_pub.publish(msg)
        
        rospy.loginfo(f"Published individual motor limits:")
        for i in range(len(self.individual_rpm_limits)):
            motor_name = self.MOTOR_DICT.get(f"Motor {i+1}", f"Motor {i+1}")
            rospy.loginfo(f"  {motor_name}: RPM={self.individual_rpm_limits[i]}, Duty={self.individual_duty_cycle_limits[i]:.2f}")

    def publish_robot_status(self):
        """Publish current robot status (control mode and selected flipper)"""
        msg = RobotStatus()
        msg.control_mode = self.control_mode
        msg.stamp = rospy.Time.now()
        
        self.robot_status_pub.publish(msg)
        
        mode_str = "ROBOT" if self.control_mode == 0 else "BRAZO"
        rospy.loginfo(f"Estado del Robot - Modo: {mode_str}")
        
        # Log motor dictionary for reference
        if self.control_mode == 1:  # Arm mode
            rospy.loginfo("Motores del Brazo:")
            for motor_id, description in self.MOTOR_DICT.items():
                if "Motor" in motor_id and int(motor_id.split()[1]) > 4:
                    rospy.loginfo(f"  {motor_id}: {description}")

    def handle_dhat_movement(self, msg):
        """Handle D-Hat directional pad movement - controls tracks like a joystick"""
        if len(msg.hat) == 0:
            return
        
        # Get D-Hat values
        dhat_x = msg.hat[0] if len(msg.hat) > 0 else 0  # Left(-1)/Right(1)
        dhat_y = msg.hat[1] if len(msg.hat) > 1 else 0  # Down(-1)/Up(1)
        
        # Convert D-Hat discrete values to joystick-like behavior
        # Use D-Hat as X/Y input like a joystick but with discrete values
        X = float(dhat_x)  # Convert to float for joystick math
        Y = float(dhat_y)  # Convert to float for joystick math
        
        # Calculate target RPM values using same logic as left joystick
        mov_left_motor = (X + Y) * self.dhat_rpm
        mov_right_motor = (X - Y) * self.dhat_rpm
        
        # Apply motor inversion for tracks only (Motor 2 and Motor 3) - removed manual inversion
        left_rpm = self.apply_motor_inversion(1, int(mov_left_motor))  # Motor 2 (index 1) - Track Izquierdo
        right_rpm = self.apply_motor_inversion(2, int(mov_right_motor))  # Motor 3 (index 2) - Track Derecho
        
        # Update motor targets and send commands if there's D-Hat input
        if dhat_x != 0 or dhat_y != 0:
            controller_input = f"D-Hat({dhat_x},{dhat_y})"
            
            # Update targets for tracks only
            self.update_motor_targets(1, target_rpm=left_rpm, controller_input=controller_input)  # Motor 2 - Track Izquierdo
            self.update_motor_targets(2, target_rpm=right_rpm, controller_input=controller_input)  # Motor 3 - Track Derecho
            
            # Send commands to track motors only
            if self.vesc_motors[1]:  # Motor 2 - Track Izquierdo
                self.vesc_motors[1].send_rpm(left_rpm)
            if self.vesc_motors[2]:  # Motor 3 - Track Derecho
                self.vesc_motors[2].send_rpm(right_rpm)
                
            rospy.logdebug(f"D-Hat Track Control: Left RPM={left_rpm}, Right RPM={right_rpm}")
        else:
            # Clear D-Hat targets when not pressed (tracks only)
            self.update_motor_targets(1, target_rpm=0.0, controller_input="D-Hat(0,0)")  # Motor 2 - Track Izquierdo
            self.update_motor_targets(2, target_rpm=0.0, controller_input="D-Hat(0,0)")  # Motor 3 - Track Derecho

    def control_callback(self, msg):
        """Handle button input for mode/flipper switching"""
        self.handle_button_input(msg)
        
        # Handle pitch motor control in both modes (different behavior per mode)
        self.handle_pitch_motor_control(msg)
        
        # Check if D-Hat is active (has input)
        dhat_active = False
        if len(msg.hat) > 0:
            dhat_x = msg.hat[0] if len(msg.hat) > 0 else 0
            dhat_y = msg.hat[1] if len(msg.hat) > 1 else 0
            dhat_active = (dhat_x != 0 or dhat_y != 0)
        
        # Handle D-Hat movement for all modes
        self.handle_dhat_movement(msg)
        
        # Handle movement based on current control mode
        if self.control_mode == 0:  # Movement mode
            # Only use joystick if D-Hat is not active to avoid conflicts
            if not dhat_active:
                self.left_motor_joystick(msg)
            self.flippers_joystick(msg)
        elif self.control_mode == 1:  # Arm mode
            self.handle_arm_control(msg)
        
        # Gripper control is available in all modes via buttons 4 and 5
        self.handle_gripper_buttons(msg)
    
    def handle_arm_control(self, msg):
        """Handle arm control inputs when in arm mode with deadzone and axis-locking"""
        
        # Define deadzone threshold for joystick input
        JOYSTICK_DEADZONE = 0.15  # Larger deadzone for user input
        AXIS_LOCK_THRESHOLD = 0.3  # Threshold for axis locking (when one axis is dominant)
        
        # Get joystick values with deadzone applied
        def apply_deadzone(value, deadzone=JOYSTICK_DEADZONE):
            """Apply deadzone to joystick input"""
            if abs(value) < deadzone:
                return 0.0
            # Scale the remaining range to maintain smooth control
            sign = 1 if value >= 0 else -1
            scaled_value = (abs(value) - deadzone) / (1.0 - deadzone)
            return sign * scaled_value
        
        # Left joystick control (Cadera and Hombro) with axis-locking
        if len(msg.axes) > 1:
            raw_x = msg.axes[0]  # Cadera (Motor 5)
            raw_y = msg.axes[1]  # Hombro (Motor 6)
            
            # Apply deadzone
            x_value = apply_deadzone(raw_x)
            y_value = apply_deadzone(raw_y)
            
            # Axis locking: if one axis is significantly larger, ignore the other
            if abs(x_value) > AXIS_LOCK_THRESHOLD and abs(y_value) < AXIS_LOCK_THRESHOLD:
                # Horizontal movement dominates - lock vertical
                y_value = 0.0
                rospy.logdebug("Left joystick: Horizontal axis locked")
            elif abs(y_value) > AXIS_LOCK_THRESHOLD and abs(x_value) < AXIS_LOCK_THRESHOLD:
                # Vertical movement dominates - lock horizontal
                x_value = 0.0
                rospy.logdebug("Left joystick: Vertical axis locked")
            
            # Cadera control - x-left joystick - Motor 5 (index 4)
            motor_index = 4  # Motor 5
            if abs(x_value) > 0.01:  # Small deadzone to avoid motor noise
                if self.motor_control_modes[motor_index] == 0:  # RPM mode
                    cadera_rpm = int(x_value * self.individual_rpm_limits[motor_index])
                    cadera_rpm = self.apply_motor_inversion(motor_index, cadera_rpm)
                    self.update_motor_targets(motor_index, target_rpm=cadera_rpm, controller_input=f"L-Joy-X({x_value:.2f})")
                    self.publish_motor_commands(motor_index, cadera_rpm)
                    rospy.logdebug(f"Cadera (Motor 5): RPM={cadera_rpm} (Invert: {self.motor_inversions[motor_index] if len(self.motor_inversions) > motor_index else False})")
                else:  # Duty cycle mode
                    cadera_duty_cycle = x_value * self.individual_duty_cycle_limits[motor_index]
                    if motor_index < len(self.motor_inversions) and self.motor_inversions[motor_index]:
                        cadera_duty_cycle = -cadera_duty_cycle
                    self.update_motor_targets(motor_index, target_duty_cycle=cadera_duty_cycle, controller_input=f"L-Joy-X({x_value:.2f})")
                    self.publish_motor_duty_cycle_commands(motor_index, cadera_duty_cycle)
                    rospy.logdebug(f"Cadera (Motor 5): Duty Cycle={cadera_duty_cycle:.3f} (Invert: {self.motor_inversions[motor_index] if len(self.motor_inversions) > motor_index else False})")
            else:
                # No input - clear targets
                self.update_motor_targets(motor_index, target_rpm=0.0, target_duty_cycle=0.0, controller_input="No input")
            
            # Hombro control - y-left joystick - Motor 6 (index 5)
            motor_index = 5  # Motor 6
            if abs(y_value) > 0.01:  # Small deadzone to avoid motor noise
                if self.motor_control_modes[motor_index] == 0:  # RPM mode
                    hombro_rpm = int(y_value * self.individual_rpm_limits[motor_index])
                    hombro_rpm = self.apply_motor_inversion(motor_index, hombro_rpm)
                    self.update_motor_targets(motor_index, target_rpm=hombro_rpm, controller_input=f"L-Joy-Y({y_value:.2f})")
                    self.publish_motor_commands(motor_index, hombro_rpm)
                    rospy.logdebug(f"Hombro (Motor 6): RPM={hombro_rpm} (Invert: {self.motor_inversions[motor_index] if len(self.motor_inversions) > motor_index else False})")
                else:  # Duty cycle mode
                    hombro_duty_cycle = y_value * self.individual_duty_cycle_limits[motor_index]
                    if motor_index < len(self.motor_inversions) and self.motor_inversions[motor_index]:
                        hombro_duty_cycle = -hombro_duty_cycle
                    self.update_motor_targets(motor_index, target_duty_cycle=hombro_duty_cycle, controller_input=f"L-Joy-Y({y_value:.2f})")
                    self.publish_motor_duty_cycle_commands(motor_index, hombro_duty_cycle)
                    rospy.logdebug(f"Hombro (Motor 6): Duty Cycle={hombro_duty_cycle:.3f} (Invert: {self.motor_inversions[motor_index] if len(self.motor_inversions) > motor_index else False})")
            else:
                # No input - clear targets
                self.update_motor_targets(motor_index, target_rpm=0.0, target_duty_cycle=0.0, controller_input="No input")
        
        # Right joystick control (Codo only) 
        if len(msg.axes) > 3:
            raw_y = msg.axes[3]  # Codo (Motor 7)
            
            # Apply deadzone
            y_value = apply_deadzone(raw_y)
            
            # Codo control - y-right joystick - Motor 7 (index 6)
            motor_index = 6  # Motor 7
            if abs(y_value) > 0.01:  # Small deadzone to avoid motor noise
                if self.motor_control_modes[motor_index] == 0:  # RPM mode
                    codo_rpm = int(y_value * self.individual_rpm_limits[motor_index])
                    codo_rpm = self.apply_motor_inversion(motor_index, codo_rpm)
                    self.update_motor_targets(motor_index, target_rpm=codo_rpm, controller_input=f"R-Joy-Y({y_value:.2f})")
                    self.publish_motor_commands(motor_index, codo_rpm)
                    rospy.logdebug(f"Codo (Motor 7): RPM={codo_rpm} (Invert: {self.motor_inversions[motor_index] if len(self.motor_inversions) > motor_index else False})")
                else:  # Duty cycle mode
                    codo_duty_cycle = y_value * self.individual_duty_cycle_limits[motor_index]
                    if motor_index < len(self.motor_inversions) and self.motor_inversions[motor_index]:
                        codo_duty_cycle = -codo_duty_cycle
                    self.update_motor_targets(motor_index, target_duty_cycle=codo_duty_cycle, controller_input=f"R-Joy-Y({y_value:.2f})")
                    self.publish_motor_duty_cycle_commands(motor_index, codo_duty_cycle)
                    rospy.logdebug(f"Codo (Motor 7): Duty Cycle={codo_duty_cycle:.3f} (Invert: {self.motor_inversions[motor_index] if len(self.motor_inversions) > motor_index else False})")
            else:
                # No input - clear targets
                self.update_motor_targets(motor_index, target_rpm=0.0, target_duty_cycle=0.0, controller_input="No input")
        
        # Roll control - triggers (axes[2] and axes[5]) - Motor 8 (index 7)
        # Left trigger (axes[2]): Roll left when pressed (rest=-1, pressed=+1)
        # Right trigger (axes[5]): Roll right when pressed (rest=-1, pressed=+1)
        # If both pressed: Cancel out (do nothing)
        roll_value = 0.0
        left_trigger_value = 0.0
        right_trigger_value = 0.0
        
        if len(msg.axes) > 2:
            # Convert trigger from (-1 to +1) to (0 to 1) where 0=released, 1=fully pressed
            left_trigger_raw = msg.axes[2]  # Left trigger
            left_trigger_value = (left_trigger_raw + 1.0) / 2.0  # Convert to 0-1 range
        
        if len(msg.axes) > 5:
            # Convert trigger from (-1 to +1) to (0 to 1) where 0=released, 1=fully pressed  
            right_trigger_raw = msg.axes[5]  # Right trigger
            right_trigger_value = (right_trigger_raw + 1.0) / 2.0  # Convert to 0-1 range
        
        # Calculate roll value: left trigger = negative (roll left), right trigger = positive (roll right)
        roll_value = right_trigger_value - left_trigger_value
        
        motor_index = 7  # Motor 8
        # Only send command if there's actual trigger input (avoid noise)
        if abs(roll_value) > 0.05:  # Small deadzone for trigger noise
            if self.motor_control_modes[motor_index] == 0:  # RPM mode
                roll_rpm = int(roll_value * self.individual_rpm_limits[motor_index])
                roll_rpm = self.apply_motor_inversion(motor_index, roll_rpm)
                self.update_motor_targets(motor_index, target_rpm=roll_rpm, controller_input=f"L/R-Triggers({roll_value:.2f})")
                self.publish_motor_commands(motor_index, roll_rpm)
                rospy.logdebug(f"Roll (Motor 8): RPM={roll_rpm} (L:{left_trigger_value:.2f}, R:{right_trigger_value:.2f}) (Invert: {self.motor_inversions[motor_index] if len(self.motor_inversions) > motor_index else False})")
            else:  # Duty cycle mode
                roll_duty_cycle = roll_value * self.individual_duty_cycle_limits[motor_index]
                if motor_index < len(self.motor_inversions) and self.motor_inversions[motor_index]:
                    roll_duty_cycle = -roll_duty_cycle
                self.update_motor_targets(motor_index, target_duty_cycle=roll_duty_cycle, controller_input=f"L/R-Triggers({roll_value:.2f})")
                self.publish_motor_duty_cycle_commands(motor_index, roll_duty_cycle)
                rospy.logdebug(f"Roll (Motor 8): Duty Cycle={roll_duty_cycle:.3f} (L:{left_trigger_value:.2f}, R:{right_trigger_value:.2f}) (Invert: {self.motor_inversions[motor_index] if len(self.motor_inversions) > motor_index else False})")
        else:
            # No input - clear targets
            self.update_motor_targets(motor_index, target_rpm=0.0, target_duty_cycle=0.0, controller_input="No input")
        
        # Pitch control - joystick axis (axes[4]) - Motor 9 (index 8)
        # Special handling: Can be configured to always send commands or only on input (controlled by pitch_always_send_enabled)
        # Joystick axis conventions: center = 0, up = +1, down = -1
        pitch_value = 0
        if len(msg.axes) > 4:
            pitch_axis = msg.axes[4]  # Pitch axis (center=0, up=+1, down=-1)
            pitch_value = apply_deadzone(pitch_axis)
        
        motor_index = 8  # Motor 9
        # Send command to Pitch motor based on the toggle setting
        should_send_command = self.pitch_always_send_enabled or abs(pitch_value) > 0.01
        
        if should_send_command:
            if self.motor_control_modes[motor_index] == 0:  # RPM mode
                pitch_rpm = int(pitch_value * self.individual_rpm_limits[motor_index])
                pitch_rpm = self.apply_motor_inversion(motor_index, pitch_rpm)
                self.update_motor_targets(motor_index, target_rpm=pitch_rpm, controller_input=f"Pitch-Axis({pitch_value:.2f})")
                self.publish_motor_commands(motor_index, pitch_rpm)
                log_suffix = "[ALWAYS SEND]" if self.pitch_always_send_enabled else ""
                rospy.logdebug(f"Pitch (Motor 9): RPM={pitch_rpm} (Invert: {self.motor_inversions[motor_index] if len(self.motor_inversions) > motor_index else False}) {log_suffix}")
            else:  # Duty cycle mode
                pitch_duty_cycle = pitch_value * self.individual_duty_cycle_limits[motor_index]
                if motor_index < len(self.motor_inversions) and self.motor_inversions[motor_index]:
                    pitch_duty_cycle = -pitch_duty_cycle
                self.update_motor_targets(motor_index, target_duty_cycle=pitch_duty_cycle, controller_input=f"Pitch-Axis({pitch_value:.2f})")
                self.publish_motor_duty_cycle_commands(motor_index, pitch_duty_cycle)
                log_suffix = "[ALWAYS SEND]" if self.pitch_always_send_enabled else ""
                rospy.logdebug(f"Pitch (Motor 9): Duty Cycle={pitch_duty_cycle:.3f} (Invert: {self.motor_inversions[motor_index] if len(self.motor_inversions) > motor_index else False}) {log_suffix}")
        else:
            # No input or always send disabled - clear targets
            self.update_motor_targets(motor_index, target_rpm=0.0, target_duty_cycle=0.0, controller_input="No input")

    def handle_pitch_motor_control(self, msg):
        """Handle pitch motor control for both movement and arm modes"""
        # Define deadzone threshold for joystick input
        JOYSTICK_DEADZONE = 0.15  # Same as used in arm control
        
        def apply_deadzone(value, deadzone=JOYSTICK_DEADZONE):
            """Apply deadzone to joystick input"""
            if abs(value) < deadzone:
                return 0.0
            # Scale the remaining range to maintain smooth control
            sign = 1 if value >= 0 else -1
            scaled_value = (abs(value) - deadzone) / (1.0 - deadzone)
            return sign * scaled_value
        
        # Get pitch axis value
        pitch_value = 0
        if len(msg.axes) > 4:
            pitch_axis = msg.axes[4]  # Pitch axis (center=0, up=+1, down=-1)
            raw_pitch_value = apply_deadzone(pitch_axis)
        else:
            raw_pitch_value = 0
        
        motor_index = 8  # Motor 9
        
        # Behavior depends on control mode
        if self.control_mode == 0:  # Movement mode
            # In movement mode: ALWAYS send zero regardless of joystick position
            pitch_value = 0.0
            should_send_command = self.pitch_always_send_enabled  # Only depends on always_send setting
            rospy.logdebug("Pitch control: Movement mode - forcing zero")
        elif self.control_mode == 1:  # Arm mode
            # In arm mode: Use actual joystick value
            pitch_value = raw_pitch_value
            should_send_command = self.pitch_always_send_enabled or abs(pitch_value) > 0.01
            rospy.logdebug(f"Pitch control: Arm mode - using joystick value {pitch_value}")
        else:
            # Unknown mode - default to zero
            pitch_value = 0.0
            should_send_command = self.pitch_always_send_enabled
        
        # Send command to Pitch motor
        if should_send_command:
            if self.motor_control_modes[motor_index] == 0:  # RPM mode
                pitch_rpm = int(pitch_value * self.individual_rpm_limits[motor_index])
                pitch_rpm = self.apply_motor_inversion(motor_index, pitch_rpm)
                self.update_motor_targets(motor_index, target_rpm=pitch_rpm, controller_input=f"Pitch-Mode({pitch_value:.2f})")
                self.publish_motor_commands(motor_index, pitch_rpm)
                mode_suffix = "MOVEMENT" if self.control_mode == 0 else "ARM"
                log_suffix = f"[{mode_suffix}]" + ("[ALWAYS SEND]" if self.pitch_always_send_enabled else "")
                rospy.logdebug(f"Pitch (Motor 9): RPM={pitch_rpm} (Invert: {self.motor_inversions[motor_index] if len(self.motor_inversions) > motor_index else False}) {log_suffix}")
            else:  # Duty cycle mode
                pitch_duty_cycle = pitch_value * self.individual_duty_cycle_limits[motor_index]
                if motor_index < len(self.motor_inversions) and self.motor_inversions[motor_index]:
                    pitch_duty_cycle = -pitch_duty_cycle
                self.update_motor_targets(motor_index, target_duty_cycle=pitch_duty_cycle, controller_input=f"Pitch-Mode({pitch_value:.2f})")
                self.publish_motor_duty_cycle_commands(motor_index, pitch_duty_cycle)
                mode_suffix = "MOVEMENT" if self.control_mode == 0 else "ARM"
                log_suffix = f"[{mode_suffix}]" + ("[ALWAYS SEND]" if self.pitch_always_send_enabled else "")
                rospy.logdebug(f"Pitch (Motor 9): Duty Cycle={pitch_duty_cycle:.3f} (Invert: {self.motor_inversions[motor_index] if len(self.motor_inversions) > motor_index else False}) {log_suffix}")
        else:
            # No command should be sent - clear targets
            self.update_motor_targets(motor_index, target_rpm=0.0, target_duty_cycle=0.0, controller_input="No input")

    # Arm motor control functions integrated into handle_arm_control method above
    # Motors 5-10 are now fully implemented with joystick controls

    def handle_button_input(self, msg):
        """Handle button input with debouncing"""
        current_time = time.time()
        
        # Button 1: Toggle control mode (with debounce) - DEPRECATED, now using button 3
        if len(msg.buttons) > 1 and msg.buttons[1]:
            if not self.button_states[1] and (current_time - self.last_button_time[1]) > self.debounce_delay:
                self.control_mode = (self.control_mode + 1) % 2  # Cycle through 0, 1 (removed gripper mode)
                self.button_states[1] = True
                self.last_button_time[1] = current_time
                self.save_config()  # Save configuration when mode changes
                self.publish_robot_status()  # Publish updated status
        else:
            self.button_states[1] = False
        
        # Button 3: Toggle control mode between robot and arm (with debounce)
        if len(msg.buttons) > 3 and msg.buttons[3]:
            if not self.button_states[3] and (current_time - self.last_button_time[3]) > self.debounce_delay:
                self.control_mode = (self.control_mode + 1) % 2  # Cycle through 0, 1 (removed gripper mode)
                self.button_states[3] = True
                self.last_button_time[3] = current_time
                mode_names = ["MOVEMENT", "ARM"]
                mode_name = mode_names[self.control_mode]
                rospy.loginfo(f"Modo cambiado a: {mode_name}")
                self.save_config()  # Save configuration when mode changes
                self.publish_robot_status()  # Publish updated status
        else:
            self.button_states[3] = False
    
    def handle_gripper_buttons(self, msg):
        """Handle gripper control using buttons 4 and 5"""
        motor_index = 9  # Motor 10 (Grip) - index 9
        gripper_command = 0.0
        controller_description = "No input"
        
        # Button 4: Close gripper (negative direction)
        if len(msg.buttons) > 4 and msg.buttons[4]:
            gripper_command = -1.0  # Full speed close
            controller_description = "Button 4 (Close)"
            rospy.loginfo("Gripper: CLOSING (Button 4)")
        
        # Button 5: Open gripper (positive direction)
        elif len(msg.buttons) > 5 and msg.buttons[5]:
            gripper_command = 1.0   # Full speed open
            controller_description = "Button 5 (Open)"
            rospy.loginfo("Gripper: OPENING (Button 5)")
        
        # No button pressed: stop gripper
        else:
            gripper_command = 0.0
            controller_description = "No button"
        
        # Apply gripper command
        if gripper_command != 0.0:
            # Use duty cycle mode for gripper (more responsive)
            if self.motor_control_modes[motor_index] == 0:  # RPM mode
                gripper_rpm = int(gripper_command * self.individual_rpm_limits[motor_index])
                gripper_rpm = self.apply_motor_inversion(motor_index, gripper_rpm)
                self.update_motor_targets(motor_index, target_rpm=gripper_rpm, controller_input=controller_description)
                self.publish_motor_commands(motor_index, gripper_rpm)
                rospy.logdebug(f"Gripper: RPM={gripper_rpm} (Button control)")
            else:  # Duty cycle mode (preferred for gripper)
                gripper_duty_cycle = gripper_command * self.individual_duty_cycle_limits[motor_index]
                if motor_index < len(self.motor_inversions) and self.motor_inversions[motor_index]:
                    gripper_duty_cycle = -gripper_duty_cycle
                self.update_motor_targets(motor_index, target_duty_cycle=gripper_duty_cycle, controller_input=controller_description)
                self.publish_motor_duty_cycle_commands(motor_index, gripper_duty_cycle)
                rospy.logdebug(f"Gripper: Duty Cycle={gripper_duty_cycle:.3f} (Button control)")
        else:
            # Stop gripper
            self.update_motor_targets(motor_index, target_rpm=0.0, target_duty_cycle=0.0, controller_input=controller_description)
            if self.motor_control_modes[motor_index] == 0:  # RPM mode
                self.publish_motor_commands(motor_index, 0)
            else:  # Duty cycle mode
                self.publish_motor_duty_cycle_commands(motor_index, 0.0)

    def handle_motor_testing(self):
        """Handle individual motor testing commands"""
        for motor_index in range(10):
            # Check if test state changed from enabled to disabled
            if self.motor_test_previous_state[motor_index] and not self.motor_test_enabled[motor_index]:
                # Motor test was just disabled, send zero command to stop motor
                rospy.loginfo(f"Motor {motor_index + 1} test stopped - sending zero command")
                self.update_motor_targets(motor_index, target_rpm=0.0, target_duty_cycle=0.0, controller_input="Test stopped")
                self.publish_motor_commands(motor_index, 0)
            
            # Update previous state for next iteration
            self.motor_test_previous_state[motor_index] = self.motor_test_enabled[motor_index]
            
            if self.motor_test_enabled[motor_index]:
                test_value = self.motor_test_value[motor_index]
                
                # Debug logging to see what's happening
                rospy.loginfo(f"Motor {motor_index + 1} test ACTIVE: mode={self.motor_test_mode[motor_index]}, value={test_value}")
                
                if self.motor_test_mode[motor_index] == 0:  # RPM mode
                    # Apply motor inversion if needed
                    if motor_index < len(self.motor_inversions) and self.motor_inversions[motor_index]:
                        test_value = -test_value
                        rospy.loginfo(f"Motor {motor_index + 1}: Applied inversion, new value={test_value}")
                    
                    # Apply RPM limits
                    if motor_index < len(self.individual_rpm_limits):
                        max_rpm = self.individual_rpm_limits[motor_index]
                        original_value = test_value
                        test_value = max(-max_rpm, min(max_rpm, test_value))
                        if original_value != test_value:
                            rospy.loginfo(f"Motor {motor_index + 1}: Applied RPM limit, {original_value} -> {test_value} (max: {max_rpm})")
                    
                    # Check if motor is connected before sending command
                    if motor_index < len(self.vesc_motors) and self.vesc_motors[motor_index]:
                        rospy.loginfo(f"Motor {motor_index + 1}: Sending RPM command={test_value}")
                        self.update_motor_targets(motor_index, target_rpm=test_value, controller_input=f"Test-RPM({test_value})")
                        # Ensure test_value is an integer for RPM commands
                        self.publish_motor_commands(motor_index, int(test_value))
                    else:
                        rospy.logwarn(f"Motor {motor_index + 1}: NOT CONNECTED - cannot send RPM command")
                    
                else:  # Duty cycle mode
                    # Apply motor inversion if needed
                    if motor_index < len(self.motor_inversions) and self.motor_inversions[motor_index]:
                        test_value = -test_value
                        rospy.loginfo(f"Motor {motor_index + 1}: Applied inversion, new value={test_value}")
                    
                    # Apply duty cycle limits
                    if motor_index < len(self.individual_duty_cycle_limits):
                        max_duty = self.individual_duty_cycle_limits[motor_index]
                        original_value = test_value
                        test_value = max(-max_duty, min(max_duty, test_value))
                        if original_value != test_value:
                            rospy.loginfo(f"Motor {motor_index + 1}: Applied duty cycle limit, {original_value} -> {test_value} (max: {max_duty})")
                    
                    # Check if motor is connected before sending command
                    if motor_index < len(self.vesc_motors) and self.vesc_motors[motor_index]:
                        rospy.loginfo(f"Motor {motor_index + 1}: Sending duty cycle command={test_value}")
                        self.update_motor_targets(motor_index, target_duty_cycle=test_value, controller_input=f"Test-Duty({test_value:.3f})")
                        # Ensure test_value is a float for duty cycle commands
                        self.publish_motor_duty_cycle_commands(motor_index, float(test_value))
                    else:
                        rospy.logwarn(f"Motor {motor_index + 1}: NOT CONNECTED - cannot send duty cycle command")
    
    def run(self):
        try:
            while not rospy.is_shutdown():
                self.publish_sensor_data()
                self.handle_motor_testing()
                self.publish_motor_targets()  # Publish targets regularly for GUI
                self.rate.sleep()
        except rospy.ROSInterruptException:
            pass
        finally:
            rospy.loginfo("Shutting down robot system...")
            self.running_flag[0] = False
            
            # Stop hardware
            for vesc in self.vesc_controllers:
                vesc.disconnect()
            for thread in self.threads:
                thread.join()
            rospy.loginfo("Hardware stopped.")

    def publish_motor_connection_status(self):
        """Publish current motor connection status"""
        try:
            msg = MotorConnectionStatus()
            
            # Get motor names
            motor_names = []
            for i in range(1, 11):
                motor_key = f"Motor {i}"
                motor_names.append(self.MOTOR_DICT.get(motor_key, motor_key))
            
            # Convert last_seen timestamps to strings for ROS message
            last_seen_strings = []
            for last_seen in self.motor_last_seen:
                if isinstance(last_seen, str):
                    last_seen_strings.append(last_seen)
                else:
                    # Convert timestamp to readable string
                    try:
                        timestamp = rospy.Time(last_seen)
                        last_seen_strings.append(timestamp.to_sec().__str__())
                    except:
                        last_seen_strings.append("Never")
            
            msg.motor_names = motor_names
            msg.connection_status = self.motor_connection_status.copy()
            msg.last_seen = last_seen_strings
            msg.stamp = rospy.Time.now()
            
            self.motor_connection_status_pub.publish(msg)
            
            # Log connection status
            connected_count = sum(self.motor_connection_status)
            rospy.loginfo(f"Published motor connection status: {connected_count}/10 motors connected")
            for i, (name, status) in enumerate(zip(motor_names, self.motor_connection_status)):
                status_str = "CONNECTED" if status else "DISCONNECTED"
                rospy.logdebug(f"  {name}: {status_str} (Last seen: {last_seen_strings[i]})")
                
        except Exception as e:
            rospy.logerr(f"Error publishing motor connection status: {e}")

    def update_motor_connection_status(self, motor_index, is_connected):
        """Update the connection status for a specific motor"""
        try:
            if 0 <= motor_index < len(self.motor_connection_status):
                # Update connection status
                old_status = self.motor_connection_status[motor_index]
                self.motor_connection_status[motor_index] = is_connected
                
                # Update last seen timestamp
                if is_connected:
                    current_time = rospy.Time.now()
                    self.motor_last_seen[motor_index] = current_time.to_sec()
                
                # Only log and republish if status actually changed
                if old_status != is_connected:
                    motor_name = self.MOTOR_DICT.get(f"Motor {motor_index + 1}", f"Motor {motor_index + 1}")
                    status_str = "CONNECTED" if is_connected else "DISCONNECTED"
                    
                    # Log the change with additional context
                    if is_connected:
                        rospy.loginfo(f"Motor status changed: {motor_name} is now {status_str} "
                                    f"(after {self.motor_consecutive_successes[motor_index]} consecutive successes)")
                    else:
                        rospy.loginfo(f"Motor status changed: {motor_name} is now {status_str} "
                                    f"(after {self.motor_consecutive_failures[motor_index]} consecutive failures)")
                    
                    # Republish connection status only when there's an actual change
                    self.publish_motor_connection_status()
                    
        except Exception as e:
            rospy.logerr(f"Error updating motor connection status for motor {motor_index}: {e}")

    def update_motor_targets(self, motor_index, target_rpm=None, target_duty_cycle=None, controller_input=None):
        """Update the target values for a specific motor"""
        try:
            if 0 <= motor_index < len(self.motor_target_rpm):
                if target_rpm is not None:
                    self.motor_target_rpm[motor_index] = target_rpm
                if target_duty_cycle is not None:
                    self.motor_target_duty_cycle[motor_index] = target_duty_cycle
                if controller_input is not None:
                    # Ensure controller input is always a string
                    self.controller_inputs[motor_index] = str(controller_input)
                    
                # Don't publish here - let the main loop handle publishing
                    
        except Exception as e:
            rospy.logerr(f"Error updating motor targets for motor {motor_index}: {e}")

    def publish_motor_targets(self):
        """Publish current motor target values"""
        try:
            msg = MotorTargets()
            msg.target_rpm = self.motor_target_rpm.copy()
            msg.target_duty_cycle = self.motor_target_duty_cycle.copy()
            
            # Ensure all controller inputs are strings
            msg.controller_inputs = [str(input_val) for input_val in self.controller_inputs]
            
            msg.header.stamp = rospy.Time.now()
            msg.header.frame_id = "robot_base"
            
            self.motor_targets_pub.publish(msg)
            
            rospy.loginfo("Published motor targets")
                
        except Exception as e:
            rospy.logerr(f"Error publishing motor targets: {e}")

def signal_handler(sig, frame):
    rospy.loginfo("Shutting down robot system...")
    rospy.signal_shutdown("Signal received")
    sys.exit(0)

def main():
    try:
        signal.signal(signal.SIGINT, signal_handler)
        robot = RobotSystem()
        robot.run()
    except Exception as e:
        rospy.logerr(f"Ocurrió un error: {e}")
        sys.exit(1)

if __name__ == "__main__":
    main()
