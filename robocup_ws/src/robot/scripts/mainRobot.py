#!/usr/bin/env python3
import rospy
import serial
import struct
import time
import threading
import signal
import sys
import os
from collections import defaultdict
from robotica_msgs.msg import ControlState, Data, RPMLimits, RobotStatus, MotorInversion, MotorNames, MotorControlModes, IndividualMotorLimits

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

            # rospy.logdebug(f"Longitud de datos: {len(data)} bytes")
            # rospy.logdebug(f"Datos recibidos: {data.hex()}")

            if len(data) < 61:  # Updated minimum length for temp_mos1 at offset 59-60
                rospy.logdebug(f"Datos demasiado cortos: {len(data)} bytes, esperado al menos 61")
                return None
            
            # Updated structure based on working VESCRPM.py offsets
            # This matches the actual VESC response structure being used successfully
            # 5-8: Motor current (float32, scale 1e2)
            # 9-12: Input current (float32, scale 1e2)
            # 21-22: Duty cycle (float16, scale 1e3)
            # 23-26: RPM (float32, scale 1e0)
            # 27-28: Input voltage (float16, scale 1e1)
            # 29-32: Amp hours (float32, scale 1e4)
            # 33-36: Amp hours charged (float32, scale 1e4)
            # 45-48: Tachometer (int32)
            # 49-52: Tachometer abs (int32)
            # 53: Fault code (uint8)
            # 59-60: FET temp (temp_mos1) (float16, scale 1e1)
            
            vesc_data = {
                "temp_fet": struct.unpack(">h", data[59:61])[0] / 10.0 if len(data) >= 61 else 0.0,  # FET temperature (temp_mos1)
                "temp_motor": 0.0,  # Motor temperature not available in this structure
                "current_motor": struct.unpack(">i", data[5:9])[0] / 100.0 if len(data) >= 9 else 0.0,  # Motor current
                "current_in": struct.unpack(">i", data[9:13])[0] / 100.0 if len(data) >= 13 else 0.0,  # Input current
                "current_id": 0.0,  # Id current not available in this structure
                "current_iq": 0.0,  # Iq current not available in this structure
                "duty_cycle": struct.unpack(">h", data[21:23])[0] / 1000.0 if len(data) >= 23 else 0.0,  # Duty cycle
                "rpm": struct.unpack(">i", data[23:27])[0] if len(data) >= 27 else 0,  # RPM
                "input_voltage": struct.unpack(">h", data[27:29])[0] / 10.0 if len(data) >= 29 else 0.0,  # Input voltage
                "amp_hours": struct.unpack(">i", data[29:33])[0] / 10000.0 if len(data) >= 33 else 0.0,  # Amp hours
                "amp_hours_charged": struct.unpack(">i", data[33:37])[0] / 10000.0 if len(data) >= 37 else 0.0,  # Amp hours charged
                "watt_hours": 0.0,  # Watt hours not available in this structure
                "watt_hours_charged": 0.0,  # Watt hours charged not available in this structure
                "tachometer": struct.unpack(">i", data[45:49])[0] if len(data) >= 49 else 0,  # Tachometer
                "tachometer_abs": struct.unpack(">i", data[49:53])[0] if len(data) >= 53 else 0,  # Tachometer absolute
                "fault_code": struct.unpack(">B", data[53:54])[0] if len(data) >= 54 else 0,  # Fault code
                "raw_data": data
            }
            
            # Show only important data like in working version
            rospy.logdebug(f"{self.motor_id}:")
            rospy.logdebug(f"  fault_code: {vesc_data['fault_code']}")
            rospy.logdebug(f"  rpm: {vesc_data['rpm']}")

            # Update shared list
            with data_lock:
                vesc_data_list[self.motor_id] = vesc_data

            return vesc_data
        except (serial.SerialException, struct.error) as e:
            rospy.logerr(f"Error al obtener valores de {self.serial_port} ({self.motor_id}): {e}")
            return None

    @staticmethod
    def current_motor(data):
        # Motor current is now at offset 5-9 in the updated structure (matches VESCRPM.py)
        return struct.unpack(">i", data[5:9])[0] / 100.0 if len(data) >= 9 else 0.0

    @staticmethod
    def temp_mos1(data):
        # FET temperature is now at offset 59-61 in the updated structure (matches VESCRPM.py)
        return struct.unpack(">h", data[59:61])[0] / 10.0 if len(data) >= 61 else 0.0

    @staticmethod
    def temp_motor(data):
        # Motor temperature not available in this structure, return 0.0
        return 0.0

class RobotSystem:
    def __init__(self):
        # Initialize ROS first
        rospy.init_node('robot_system', anonymous=True)
        
        # Motor dictionary with names and descriptions
        self.MOTOR_DICT = {
            "Motor 1": "Flipper Trasero",
            "Motor 2": "Track Izquierdo", 
            "Motor 3": "Track Derecho",
            "Motor 4": "Flipper Delantero",
            "Motor 5": "Cadera",         # x-left joystick
            "Motor 6": "Hombro",         # y-left joystick
            "Motor 7": "Codo",           # y-right joystick
            "Motor 8": "Roll",           # x-right joystick
            "Motor 9": "Pitch",          # triggers left/right (left down)
            "Motor 10": "Grip"           # triggers up (right close, left open)
        }
        
        self.vesc_controllers = []
        self.vesc_motors = [None] * 10  # Extended to 10 motors
        self.threads = []
        self.data_lock = threading.Lock()
        self.vesc_data_list = defaultdict(dict)
        self.running_flag = [True]
        
        # Control state variables
        self.selected_flipper = 0  # 0 = rear flipper (Motor 1), 1 = front flipper (Motor 4)
        self.control_mode = 0      # 0 = movement mode, 1 = arm mode
        
        # Button debounce variables
        self.button_states = [False] * 12  # Track button states
        self.last_button_time = [0.0] * 12  # Track last button press times
        self.debounce_delay = 0.3  # 300ms debounce delay
        
        # Check if we're in simulation mode - IMPORTANT: check this after rospy.init_node
        self.simulation_mode = rospy.get_param("~simulation_mode", False)
        self.simulated_vesc_manager = None
        
        # RPM limits with default values
        self.mobility_max_rpm = 5000.0
        self.flipper_max_rpm = 5000.0
        self.lower_arm_max_rpm = 5000.0
        self.upper_arm_max_rpm = 5000.0
        self.cadera_max_rpm = 3000.0      # Motor 5 - Cadera
        self.hombro_max_rpm = 3000.0      # Motor 6 - Hombro  
        self.codo_max_rpm = 3000.0        # Motor 7 - Codo
        self.roll_max_rpm = 2000.0        # Motor 8 - Roll
        self.pitch_max_rpm = 1000.0       # Motor 9 - Pitch
        self.grip_max_rpm = 1000.0        # Motor 10 - Grip
        
        # Motor inversion settings (default all false)
        self.motor_inversions = [False] * 10  # For 10 motors
        
        # Motor control modes (0 = RPM, 1 = duty cycle) - defaults to current implementation
        self.motor_control_modes = [0, 0, 0, 0, 0, 1, 1, 0, 0, 0]  # Motors 6,7 default to duty cycle
        
        # Individual motor limits
        self.individual_rpm_limits = [
            self.flipper_max_rpm,     # Motor 1 - Flipper Trasero
            self.mobility_max_rpm,    # Motor 2 - Track Izquierdo
            self.mobility_max_rpm,    # Motor 3 - Track Derecho
            self.flipper_max_rpm,     # Motor 4 - Flipper Delantero
            self.cadera_max_rpm,      # Motor 5 - Cadera
            self.hombro_max_rpm,      # Motor 6 - Hombro
            self.codo_max_rpm,        # Motor 7 - Codo
            self.roll_max_rpm,        # Motor 8 - Roll
            self.pitch_max_rpm,       # Motor 9 - Pitch
            self.grip_max_rpm         # Motor 10 - Grip
        ]
        
        self.individual_duty_cycle_limits = [
            0.8,  # Motor 1 - Flipper Trasero (80%)
            0.8,  # Motor 2 - Track Izquierdo (80%)
            0.8,  # Motor 3 - Track Derecho (80%)
            0.8,  # Motor 4 - Flipper Delantero (80%)
            0.6,  # Motor 5 - Cadera (60%)
            0.2,  # Motor 6 - Hombro (20%) - current implementation
            0.2,  # Motor 7 - Codo (20%) - current implementation
            0.4,  # Motor 8 - Roll (40%)
            0.3,  # Motor 9 - Pitch (30%)
            0.3   # Motor 10 - Grip (30%)
        ]

        self.SERIAL_PORTS = {
            "/dev/ttyACM3": {"direction": 1, "motor_name": "Flipper trasero"},     # Motor 1
            "/dev/ttyACM4": {"direction": 1, "motor_name": "Track derecho"},       # Motor 2
            "/dev/ttyACM0": {"direction": 1, "motor_name": "Track izquierdo"},     # Motor 3
            "/dev/ttyACM1": {"direction": 1, "motor_name": "Flipper delantero"},   # Motor 4
            "/dev/ttyACM4": {"direction": 1, "motor_name": "Cadera"},              # Motor 5
            "/dev/ttyACM5": {"direction": 1, "motor_name": "Hombro"},              # Motor 6
            "/dev/ttyACM2": {"direction": 1, "motor_name": "Codo"},                # Motor 7
            "/dev/ttyACM7": {"direction": 1, "motor_name": "Roll"},                # Motor 8
            "/dev/ttyACM8": {"direction": 1, "motor_name": "Pitch"},               # Motor 9
            "/dev/ttyACM9": {"direction": 1, "motor_name": "Grip"}                 # Motor 10
        }
        self.BAUDRATE = 115200

        self.rate = rospy.Rate(10)
        self.sensor_pub = rospy.Publisher('sensor_data', Data, queue_size=10)
        self.rpm_limits_pub = rospy.Publisher('rpm_limits', RPMLimits, queue_size=1, latch=True)
        self.robot_status_pub = rospy.Publisher('robot_status', RobotStatus, queue_size=1, latch=True)
        self.motor_inversion_pub = rospy.Publisher('motor_inversion', MotorInversion, queue_size=1, latch=True)
        self.motor_names_pub = rospy.Publisher('motor_names', MotorNames, queue_size=1, latch=True)
        self.motor_control_modes_pub = rospy.Publisher('motor_control_modes', MotorControlModes, queue_size=1, latch=True)
        self.individual_motor_limits_pub = rospy.Publisher('individual_motor_limits', IndividualMotorLimits, queue_size=1, latch=True)
        rospy.Subscriber('control_state', ControlState, self.control_callback)
        rospy.Subscriber('set_rpm_limits', RPMLimits, self.set_rpm_limits_callback)
        rospy.Subscriber('set_motor_inversion', MotorInversion, self.set_motor_inversion_callback)
        rospy.Subscriber('set_motor_control_modes', MotorControlModes, self.set_motor_control_modes_callback)
        rospy.Subscriber('set_individual_motor_limits', IndividualMotorLimits, self.set_individual_motor_limits_callback)
        
        # Publish initial RPM limits, robot status, motor inversion settings, motor names, control modes, and individual limits
        self.publish_rpm_limits()
        self.publish_robot_status()
        self.publish_motor_inversion_settings()
        self.publish_motor_names()
        self.publish_motor_control_modes()
        self.publish_individual_motor_limits()

        # Initialize based on mode
        if self.simulation_mode:
            self.initialize_simulation()
        else:
            self.initialize_hardware()

    def initialize_simulation(self):
        """Initialize simulation mode by connecting to simulated VESC manager"""
        rospy.loginfo("Starting in SIMULATION MODE")
        try:
            # Try to import and connect to simulated VESC manager
            from simulated_vesc import SimulatedVESCManager
            self.simulated_vesc_manager = SimulatedVESCManager()
            
            # Create dummy VESC controllers for compatibility
            motor_ids = [f"Motor {i+1}" for i in range(10)]  # Motors 1-10
            for i, motor_id in enumerate(motor_ids):
                # Create a mock VESC controller for simulation
                vesc = type('MockVESC', (), {
                    'motor_id': motor_id,
                    'send_rpm': lambda self, rpm, mid=motor_id: self.parent.send_rpm_to_simulation(mid, rpm),
                    'ser': None,
                    'running': True
                })()
                vesc.parent = self
                self.vesc_controllers.append(vesc)
                if i < 10:
                    self.vesc_motors[i] = vesc
            
            # Start simulation data thread
            self.simulation_thread = threading.Thread(target=self.simulation_data_loop)
            self.simulation_thread.start()
            
            rospy.loginfo("Simulation mode initialized successfully")
            
        except ImportError as e:
            rospy.logerr(f"Failed to import simulated VESC: {e}")
            rospy.logerr("Make sure simulated_vesc.py is in the same directory")
            sys.exit(1)
        except Exception as e:
            rospy.logerr(f"Failed to initialize simulation: {e}")
            sys.exit(1)

    def initialize_hardware(self):
        """Initialize hardware mode with real VESC controllers"""
        rospy.loginfo("Starting in HARDWARE MODE")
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
                else:
                    rospy.logwarn(f"Failed to connect to {port} ({motor_ids[i]} - {config.get('motor_name', 'Unknown')}), will retry during operation")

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

    def send_rpm_to_simulation(self, motor_id, rpm):
        """Send RPM command to simulated VESC"""
        if self.simulated_vesc_manager:
            self.simulated_vesc_manager.set_motor_rpm(motor_id, rpm)

    def simulation_data_loop(self):
        """Continuously update data from simulated VESCs"""
        while not rospy.is_shutdown() and self.running_flag[0]:
            if self.simulated_vesc_manager:
                sim_data = self.simulated_vesc_manager.get_all_data()
                with self.data_lock:
                    self.vesc_data_list.update(sim_data)
            time.sleep(0.05)  # 20Hz update rate

    def motor_thread(self, vesc):
        while not rospy.is_shutdown() and self.running_flag[0]:
            try:
                # Check if connection is still active
                if not vesc.ser or not vesc.ser.is_open:
                    rospy.logwarn(f"Connection lost for {vesc.motor_id}, attempting reconnect...")
                    if vesc.connect():
                        rospy.loginfo(f"Reconnected to {vesc.motor_id}")
                    else:
                        time.sleep(1.0)
                        continue
                
                data = vesc.get_values(self.data_lock, self.vesc_data_list)
                if data:
                    rospy.logdebug(f"{vesc.motor_id}: RPM={data['rpm']}, Fault={data['fault_code']}")
                
                # Add small delay between operations
                time.sleep(0.1)
                
            except Exception as e:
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
            
            if self.simulation_mode:
                # Get data from simulated VESCs
                if self.simulated_vesc_manager:
                    sensor_values = self.simulated_vesc_manager.get_sensor_data()
                    data.sensors = sensor_values
            else:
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
                return -rpm  # Invert the RPM
            return rpm
        except Exception as e:
            rospy.logerr(f"Error applying motor inversion for motor {motor_index}: {e}")
            return rpm

    def arm_motor_5_control(self, command):
        """Placeholder for arm motor 5 control (not implemented)"""
        rospy.logdebug(f"Arm motor 5 control: {command} (not implemented)")
        pass

    def arm_motor_6_control(self, command):
        """Placeholder for arm motor 6 control (not implemented)"""
        rospy.logdebug(f"Arm motor 6 control: {command} (not implemented)")
        pass

    def arm_motor_7_control(self, command):
        """Placeholder for arm motor 7 control (not implemented)"""
        rospy.logdebug(f"Arm motor 7 control: {command} (not implemented)")
        pass

    def arm_motor_8_control(self, command):
        """Placeholder for arm motor 8 control (not implemented)"""
        rospy.logdebug(f"Arm motor 8 control: {command} (not implemented)")
        pass

    def arm_motor_9_control(self, command):
        """Placeholder for arm motor 9 control (not implemented)"""
        rospy.logdebug(f"Arm motor 9 control: {command} (not implemented)")
        pass

    def arm_motor_10_control(self, command):
        """Placeholder for arm motor 10 control (not implemented)"""
        rospy.logdebug(f"Arm motor 10 control: {command} (not implemented)")
        pass

    def left_motor_joystick(self, msg):
        X = msg.axes[0]
        Y = msg.axes[1]
        mov_left_motor = (X + Y) * self.mobility_max_rpm
        mov_right_motor = (X - Y) * self.mobility_max_rpm
        
        # Apply motor inversion
        left_rpm = self.apply_motor_inversion(1, int(mov_left_motor * -1))  # Motor 2 (index 1)
        right_rpm = self.apply_motor_inversion(2, int(mov_right_motor * -1))  # Motor 3 (index 2)
        
        if self.simulation_mode:
            # In simulation mode, send RPM directly to simulated VESCs
            self.send_rpm_to_simulation("Motor 2", left_rpm)
            self.send_rpm_to_simulation("Motor 3", right_rpm)
            rospy.loginfo(f"Motor 2 (Left): RPM={left_rpm} [SIM] (Invert: {self.motor_inversions[1] if len(self.motor_inversions) > 1 else False})")
            rospy.loginfo(f"Motor 3 (Right): RPM={right_rpm} [SIM] (Invert: {self.motor_inversions[2] if len(self.motor_inversions) > 2 else False})")
        else:
            # Hardware mode
            if self.vesc_motors[1]:
                self.vesc_motors[1].send_rpm(left_rpm)
                rospy.loginfo(f"Motor 2 (Left): RPM={left_rpm} (Invert: {self.motor_inversions[1] if len(self.motor_inversions) > 1 else False})")
            if self.vesc_motors[2]:
                self.vesc_motors[2].send_rpm(right_rpm)
                rospy.loginfo(f"Motor 3 (Right): RPM={right_rpm} (Invert: {self.motor_inversions[2] if len(self.motor_inversions) > 2 else False})")

    def flippers_joystick(self, msg):
        rpm = int(msg.axes[4] * self.flipper_max_rpm)
        
        if self.simulation_mode:
            # In simulation mode, send RPM directly to simulated VESCs
            if self.selected_flipper == 0:
                flipper_rpm = self.apply_motor_inversion(0, rpm * -1)  # Motor 1 (index 0)
                self.send_rpm_to_simulation("Motor 1", flipper_rpm)
                rospy.loginfo(f"Motor 1 (Flipper): RPM={flipper_rpm} [SIM] (Invert: {self.motor_inversions[0] if len(self.motor_inversions) > 0 else False})")
            elif self.selected_flipper == 1:
                flipper_rpm = self.apply_motor_inversion(3, rpm * -1)  # Motor 4 (index 3)
                self.send_rpm_to_simulation("Motor 4", flipper_rpm)
                rospy.loginfo(f"Motor 4 (Flipper): RPM={flipper_rpm} [SIM] (Invert: {self.motor_inversions[3] if len(self.motor_inversions) > 3 else False})")
        else:
            # Hardware mode
            if self.selected_flipper == 0 and self.vesc_motors[0]:
                flipper_rpm = self.apply_motor_inversion(0, rpm * -1)  # Motor 1 (index 0)
                self.vesc_motors[0].send_rpm(flipper_rpm)
                rospy.loginfo(f"Motor 1 (Flipper): RPM={flipper_rpm} (Invert: {self.motor_inversions[0] if len(self.motor_inversions) > 0 else False})")
            elif self.selected_flipper == 1 and self.vesc_motors[3]:
                flipper_rpm = self.apply_motor_inversion(3, rpm * -1)  # Motor 4 (index 3)
                self.vesc_motors[3].send_rpm(flipper_rpm)
                rospy.loginfo(f"Motor 4 (Flipper): RPM={flipper_rpm} (Invert: {self.motor_inversions[3] if len(self.motor_inversions) > 3 else False})")

    def set_rpm_limits_callback(self, msg):
        """Callback to update RPM limits from external command"""
        self.mobility_max_rpm = msg.mobility_max_rpm
        self.flipper_max_rpm = msg.flipper_max_rpm
        self.lower_arm_max_rpm = msg.lower_arm_max_rpm
        self.upper_arm_max_rpm = msg.upper_arm_max_rpm
        
        rospy.loginfo(f"Updated RPM limits - Mobility: {self.mobility_max_rpm}, "
                     f"Flipper: {self.flipper_max_rpm}, "
                     f"Lower Arm: {self.lower_arm_max_rpm}, "
                     f"Upper Arm: {self.upper_arm_max_rpm}")
        
        # Republish the updated limits
        self.publish_rpm_limits()
    
    def publish_motor_inversion_settings(self):
        """Publish current motor inversion settings"""
        try:
            msg = MotorInversion()
            msg.motor_inversions = self.motor_inversions
            self.motor_inversion_pub.publish(msg)
        except Exception as e:
            rospy.logerr(f"Error publishing motor inversion settings: {e}")

    def set_motor_inversion_callback(self, msg):
        """Handle motor inversion updates from GUI"""
        try:
            if len(msg.motor_inversions) == len(self.motor_inversions):
                self.motor_inversions = list(msg.motor_inversions)
                rospy.loginfo(f"Updated motor inversions: {self.motor_inversions}")
            else:
                rospy.logwarn(f"Motor inversion message has wrong length: {len(msg.motor_inversions)} vs {len(self.motor_inversions)}")
        except Exception as e:
            rospy.logerr(f"Error processing motor inversion update: {e}")

    def publish_motor_commands(self, motor_index, rpm):
        """Publish motor commands to the specified motor"""
        try:
            if self.simulation_mode:
                # In simulation mode, send RPM directly to simulated VESCs
                motor_id = f"Motor {motor_index + 1}"
                self.send_rpm_to_simulation(motor_id, rpm)
                rospy.loginfo(f"Motor {motor_index + 1}: RPM={rpm} [SIM] (Invert: {self.motor_inversions[motor_index]})")
            else:
                # Hardware mode
                if self.vesc_motors[motor_index]:
                    self.vesc_motors[motor_index].send_rpm(rpm)
                    rospy.loginfo(f"Motor {motor_index + 1}: RPM={rpm} (Invert: {self.motor_inversions[motor_index]})")
        except Exception as e:
            rospy.logerr(f"Error publishing motor command to motor {motor_index + 1}: {e}")

    def publish_rpm_limits(self):
        """Publish current RPM limits"""
        msg = RPMLimits()
        msg.mobility_max_rpm = self.mobility_max_rpm
        msg.flipper_max_rpm = self.flipper_max_rpm
        msg.lower_arm_max_rpm = self.lower_arm_max_rpm
        msg.upper_arm_max_rpm = self.upper_arm_max_rpm
        
        self.rpm_limits_pub.publish(msg)
        rospy.loginfo(f"Published RPM limits - Mobility: {msg.mobility_max_rpm}, "
                     f"Flipper: {msg.flipper_max_rpm}, "
                     f"Lower Arm: {msg.lower_arm_max_rpm}, "
                     f"Upper Arm: {msg.upper_arm_max_rpm}")

    def publish_robot_status(self):
        """Publish current robot status (control mode and selected flipper)"""
        msg = RobotStatus()
        msg.control_mode = self.control_mode
        msg.selected_flipper = self.selected_flipper
        msg.stamp = rospy.Time.now()
        
        self.robot_status_pub.publish(msg)
        
        mode_str = "MOVEMENT" if self.control_mode == 0 else "ARM"
        flipper_str = "REAR" if self.selected_flipper == 0 else "FRONT"
        rospy.loginfo(f"Robot Status - Mode: {mode_str}, Selected Flipper: {flipper_str}")

    def control_callback(self, msg):
        """Handle button input for mode/flipper switching"""
        self.handle_button_input(msg)
        
        # Handle movement based on current control mode
        if self.control_mode == 0:  # Movement mode
            self.left_motor_joystick(msg)
            self.flippers_joystick(msg)
        elif self.control_mode == 1:  # Arm mode
            self.handle_arm_control(msg)
    
    def handle_arm_control(self, msg):
        """Handle arm control inputs when in arm mode"""
        # Placeholder for arm control logic
        # Use axes[2], axes[3], etc. for arm control
        # This is where you would implement the arm motor control logic
        rospy.logdebug("Arm control mode - motor 5-10 control disabled (not implemented)")
        
        # Motors 5-10 are not implemented yet, so we disable these calls
        # to prevent AttributeError exceptions
        
        # Example: Use different axes for arm motors (disabled until motors 5-10 are implemented)
        # if len(msg.axes) >= 3:
        #     arm_command = msg.axes[2] * self.lower_arm_max_rpm
        #     self.arm_motor_5_control(arm_command)
        #     self.arm_motor_6_control(arm_command)
        # 
        # if len(msg.axes) >= 4:
        #     arm_command = msg.axes[3] * self.upper_arm_max_rpm
        #     self.arm_motor_7_control(arm_command)
        #     self.arm_motor_8_control(arm_command)
        #     self.arm_motor_9_control(arm_command)
        #     self.arm_motor_10_control(arm_command)

    def publish_motor_names(self):
        """Publish motor names from MOTOR_DICT"""
        msg = MotorNames()
        # Extract motor names in order from Motor 1 to Motor 10
        motor_names = []
        for i in range(1, 11):  # Motor 1 to Motor 10
            motor_key = f"Motor {i}"
            if motor_key in self.MOTOR_DICT:
                motor_names.append(self.MOTOR_DICT[motor_key])
            else:
                motor_names.append(f"Motor {i}")  # Fallback name
        
        msg.motor_names = motor_names
        msg.stamp = rospy.Time.now()
        
        self.motor_names_pub.publish(msg)
        rospy.loginfo(f"Published motor names: {motor_names}")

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
            
            # Republish the updated settings to confirm the change
            self.publish_motor_control_modes()
            
        except Exception as e:
            rospy.logerr(f"Error processing motor control mode update: {e}")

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
            
            # Republish the updated settings to confirm the change
            self.publish_individual_motor_limits()
            
        except Exception as e:
            rospy.logerr(f"Error processing individual motor limits update: {e}")

    # Arm motor control functions (placeholder for future implementation)
    def arm_motor_5_control(self, command):
        """Control arm motor 5 (placeholder - not implemented)"""
        rospy.logdebug(f"Arm Motor 5 command: {command} (disabled - not implemented)")
        pass

    def arm_motor_6_control(self, command):
        """Control arm motor 6 (placeholder - not implemented)"""
        rospy.logdebug(f"Arm Motor 6 command: {command} (disabled - not implemented)")
        pass

    def arm_motor_7_control(self, command):
        """Control arm motor 7 (placeholder - not implemented)"""
        rospy.logdebug(f"Arm Motor 7 command: {command} (disabled - not implemented)")
        pass

    def arm_motor_8_control(self, command):
        """Control arm motor 8 (placeholder - not implemented)"""
        rospy.logdebug(f"Arm Motor 8 command: {command} (disabled - not implemented)")
        pass

    def arm_motor_9_control(self, command):
        """Control arm motor 9 (placeholder - not implemented)"""
        rospy.logdebug(f"Arm Motor 9 command: {command} (disabled - not implemented)")
        pass

    def arm_motor_10_control(self, command):
        """Control arm motor 10 (placeholder - not implemented)"""
        rospy.logdebug(f"Arm Motor 10 command: {command} (disabled - not implemented)")
        pass

    def handle_button_input(self, msg):
        """Handle button input with debouncing"""
        current_time = time.time()
        
        # Button 0: Toggle selected flipper (with debounce)
        if len(msg.buttons) > 0 and msg.buttons[0]:
            if not self.button_states[0] and (current_time - self.last_button_time[0]) > self.debounce_delay:
                self.selected_flipper = 1 - self.selected_flipper  # Toggle between 0 and 1
                self.button_states[0] = True
                self.last_button_time[0] = current_time
                self.publish_robot_status()  # Publish updated status
        else:
            self.button_states[0] = False
        
        # Button 1: Toggle control mode (with debounce)
        if len(msg.buttons) > 1 and msg.buttons[1]:
            if not self.button_states[1] and (current_time - self.last_button_time[1]) > self.debounce_delay:
                self.control_mode = 1 - self.control_mode  # Toggle between 0 and 1
                self.button_states[1] = True
                self.last_button_time[1] = current_time
                self.publish_robot_status()  # Publish updated status
        else:
            self.button_states[1] = False
    
    def run(self):
        try:
            while not rospy.is_shutdown():
                self.publish_sensor_data()
                self.rate.sleep()
        except rospy.ROSInterruptException:
            pass
        finally:
            rospy.loginfo("Shutting down robot system...")
            self.running_flag[0] = False
            
            if self.simulation_mode:
                # Stop simulation
                if self.simulated_vesc_manager:
                    self.simulated_vesc_manager.stop()
                if hasattr(self, 'simulation_thread') and self.simulation_thread.is_alive():
                    self.simulation_thread.join()
                rospy.loginfo("Simulation stopped.")
            else:
                # Stop hardware
                for vesc in self.vesc_controllers:
                    vesc.disconnect()
                for thread in self.threads:
                    thread.join()
                rospy.loginfo("Hardware stopped.")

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
