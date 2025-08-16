#!/usr/bin/env python3
"""
Telemetry Display Node - GUI Interface
Subscribes to sensor_data topic and displays motor telemetry in a graphical interface.
"""

import rospy
import tkinter as tk
from tkinter import ttk
import threading
from robotica_msgs.msg import Data, RPMLimits, RobotStatus, MotorInversion, MotorNames, MotorControlModes, IndividualMotorLimits, MotorConnectionStatus, MotorTargets
from std_msgs.msg import String, Float32
from datetime import datetime
import queue


class TelemetryGUI:
    def __init__(self):
        # Initialize ROS node
        rospy.init_node('telemetry_gui', anonymous=True)
        
        # Motor configuration - will be auto-detected from first data message
        self.values_per_motor = 7  # Updated to handle: voltage, current, temp_fet, temp_motor, rpm, duty_cycle, fault_code
        self.num_motors = 0  # Will be auto-detected once at startup
        self.motor_names = []  # Will be generated once at startup
        self.motors_initialized = False  # Flag to ensure one-time initialization
        
        # Configuration parameters (can be set via ROS params)
        self.max_motors = rospy.get_param('~max_motors', 10)  # Maximum expected motors
        self.motor_name_prefix = rospy.get_param('~motor_name_prefix', 'Motor')
        self.custom_motor_names = rospy.get_param('~motor_names', [])  # Custom names if provided
        self.motors_per_row = rospy.get_param('~motors_per_row', 4)  # Motors per row in GUI (back to 4 with compact frames)
        self.voltage_offset = rospy.get_param('~voltage_offset', 2.1)  # Voltage offset correction in volts
        
        # Data storage
        self.latest_data = None
        self.data_received = False
        self.data_queue = queue.Queue()
        
        # RPM limits storage
        self.latest_rpm_limits = None
        self.rpm_limits_received = False
        
        # Robot status storage
        self.latest_robot_status = None
        self.robot_status_received = False
        
        # Motor inversion storage
        self.latest_motor_inversion = None
        self.motor_inversion_received = False
        self.motor_inversions = []  # Will store current inversion states
        
        # Motor names storage
        self.latest_motor_names = None
        self.motor_names_received = False
        self.received_motor_names = []  # Will store motor names from robot system
        self.received_serial_ports = []  # Will store serial ports from robot system
        
        # Motor control modes storage
        self.latest_motor_control_modes = None
        self.motor_control_modes_received = False
        self.motor_control_modes = []  # Will store current control modes (0=RPM, 1=duty cycle)
        
        # Individual motor limits storage
        self.latest_individual_motor_limits = None
        self.individual_motor_limits_received = False
        self.individual_rpm_limits = []  # Will store individual RPM limits
        self.individual_duty_cycle_limits = []  # Will store individual duty cycle limits
        
        # Motor connection status storage
        self.latest_motor_connection_status = None
        self.motor_connection_status_received = False
        self.motor_connection_status = []  # Will store connection status for each motor
        self.motor_last_seen = []  # Will store last seen timestamps
        
        # Motor targets storage
        self.latest_motor_targets = None
        self.motor_targets_received = False
        self.motor_target_rpm = []  # Will store current target RPM for each motor
        self.motor_target_duty_cycle = []  # Will store current target duty cycle for each motor
        self.controller_inputs = []  # Will store raw controller input values for each motor
        
        # Current RPM limit values (defaults) - only global limits for mobility/flipper
        self.mobility_max_rpm = 5000.0
        self.flipper_max_rpm = 5000.0
        self.dhat_rpm = 2000.0
        # Note: Arm motors use individual limits, not global limits
        
        # GUI components for multiple windows
        self.motor_window = None
        self.control_window = None
        self.motor_frames = []
        self.motor_labels = {}
        self.motor_inversion_vars = {}  # Checkbox variables for motor inversion
        self.motor_control_mode_vars = {}  # Variables for motor control mode switches
        self.motor_rpm_limit_entries = {}  # Entry widgets for individual RPM limits
        self.motor_duty_limit_entries = {}  # Entry widgets for individual duty cycle limits
        self.robot_status_labels = {}
        self.summary_labels = {}
        self.control_entries = {}  # For RPM target input boxes
        self.control_labels = {}   # For displaying current values
        
        # Battery alert system
        self.low_battery_threshold = 22.5  # Voltage threshold for low battery alert
        self.battery_alert_active = False  # Flag to track if alert is active
        self.alert_flash_state = False  # Toggle for red/white flashing
        self.alert_counter = 0  # Counter for alert timing
        self.normal_bg_color = '#2c3e50'  # Normal background color
        self.alert_red_color = '#e74c3c'  # Red color for alert
        self.alert_white_color = '#ecf0f1'  # White color for alert
        
        # Initialize GUI windows
        self.setup_gui()
        
        # Subscribe to sensor data
        self.subscriber = rospy.Subscriber('sensor_data', Data, self.sensor_callback)
        
        # Subscribe to RPM limits
        self.rpm_limits_subscriber = rospy.Subscriber('rpm_limits', RPMLimits, self.rpm_limits_callback)
        
        # Subscribe to robot status
        self.robot_status_subscriber = rospy.Subscriber('robot_status', RobotStatus, self.robot_status_callback)
        
        # Subscribe to motor inversion settings
        self.motor_inversion_subscriber = rospy.Subscriber('motor_inversion', MotorInversion, self.motor_inversion_callback)
        
        # Subscribe to motor names
        self.motor_names_subscriber = rospy.Subscriber('motor_names', MotorNames, self.motor_names_callback)
        
        # Subscribe to motor control modes
        self.motor_control_modes_subscriber = rospy.Subscriber('motor_control_modes', MotorControlModes, self.motor_control_modes_callback)
        
        # Subscribe to individual motor limits
        self.individual_motor_limits_subscriber = rospy.Subscriber('individual_motor_limits', IndividualMotorLimits, self.individual_motor_limits_callback)
        
        # Subscribe to motor connection status
        self.motor_connection_status_subscriber = rospy.Subscriber('motor_connection_status', MotorConnectionStatus, self.motor_connection_status_callback)
        
        # Subscribe to motor targets
        self.motor_targets_subscriber = rospy.Subscriber('motor_targets', MotorTargets, self.motor_targets_callback)
        
        # Subscriber for D-Hat RPM updates
        self.dhat_rpm_subscriber = rospy.Subscriber('dhat_rpm', Float32, self.dhat_rpm_callback)
        
        # Publisher for setting new RPM limits
        self.set_rpm_limits_publisher = rospy.Publisher('set_rpm_limits', RPMLimits, queue_size=1)
        
        # Publisher for robot status (to force mode/flipper changes)
        self.robot_status_publisher = rospy.Publisher('robot_status', RobotStatus, queue_size=1)
        
        # Publisher for motor inversion settings
        self.set_motor_inversion_publisher = rospy.Publisher('set_motor_inversion', MotorInversion, queue_size=1)
        
        # Publisher for motor control modes
        self.set_motor_control_modes_publisher = rospy.Publisher('set_motor_control_modes', MotorControlModes, queue_size=1)
        
        # Publisher for individual motor limits
        self.set_individual_motor_limits_publisher = rospy.Publisher('set_individual_motor_limits', IndividualMotorLimits, queue_size=1)
        
        # Publisher for saving configuration
        self.save_config_publisher = rospy.Publisher('save_config', String, queue_size=1)
        
        # Publisher for D-Hat RPM updates
        self.set_dhat_rpm_publisher = rospy.Publisher('set_dhat_rpm', Float32, queue_size=1)
        
        # Start ROS spin in separate thread
        self.ros_thread = threading.Thread(target=self.ros_spin, daemon=True)
        self.ros_thread.start()
        
        # Start GUI update loop
        self.update_gui()
        
        rospy.loginfo(f"Telemetry GUI initialized - waiting for motor data, RPM limits, and motor names")
        rospy.loginfo(f"Voltage offset correction: {self.voltage_offset}V (readings will be reduced by this amount)")
    
    def setup_gui(self):
        """Setup the GUI interface - now with multiple windows"""
        # Create the main control window
        self.setup_control_window()
        
        # Create the motor display window
        self.setup_motor_window()
        
        # Set up close handlers
        self.control_window.protocol("WM_DELETE_WINDOW", self.on_closing)
        self.motor_window.protocol("WM_DELETE_WINDOW", self.on_closing)
        
        # Set the root reference for the update loop
        self.root = self.control_window
        
        rospy.loginfo("Multi-window GUI setup complete")
    
    def setup_control_window(self):
        """Setup the control and status window"""
        self.control_window = tk.Tk()
        self.control_window.title("Robot Control & Status")
        self.control_window.geometry("800x600")
        self.control_window.configure(bg='#2c3e50')
        
        # Position window on the right side of the screen
        self.control_window.geometry("800x600+800+100")
        
        # Main container
        main_frame = ttk.Frame(self.control_window)
        main_frame.pack(fill='both', expand=True, padx=10, pady=10)
        
        # Title
        self.control_title_label = tk.Label(main_frame, text="ROBOT CONTROL & STATUS", 
                              font=('Arial', 20, 'bold'), 
                              bg='#2c3e50', fg='#ecf0f1')
        self.control_title_label.pack(pady=10)
        
        # Time label
        self.time_label = tk.Label(main_frame, text="", 
                                  font=('Arial', 12), 
                                  bg='#2c3e50', fg='#bdc3c7')
        self.time_label.pack()
        
        # Motor count label
        self.motor_count_label = tk.Label(main_frame, text="Motors: Auto-detecting...", 
                                         font=('Arial', 10), 
                                         bg='#2c3e50', fg='#95a5a6')
        self.motor_count_label.pack()
        
        # Control panel
        self.create_control_panel(main_frame)
        
        # Robot status panel
        self.create_robot_status_panel(main_frame)
        
        # Summary frame
        self.create_summary_frame(main_frame)
        
        # Status bar
        self.status_label = tk.Label(main_frame, text="Waiting for sensor data...", 
                                    font=('Arial', 10), 
                                    bg='#2c3e50', fg='#f39c12')
        self.status_label.pack(side='bottom', pady=5)
    
    def setup_motor_window(self):
        """Setup the motor telemetry window"""
        self.motor_window = tk.Toplevel()
        self.motor_window.title("Motor Telemetry Display")
        self.motor_window.geometry("1400x900")  # Slightly larger to accommodate 4 motors per row
        self.motor_window.configure(bg='#2c3e50')
        
        # Position window on the left side of the screen
        self.motor_window.geometry("1400x900+50+50")  # Start higher
        
        # Main container
        main_frame = ttk.Frame(self.motor_window)
        main_frame.pack(fill='both', expand=True, padx=5, pady=5)  # Reduced padding
        
        # Title - smaller
        self.motor_title_label = tk.Label(main_frame, text="MOTOR TELEMETRY DISPLAY", 
                              font=('Arial', 16, 'bold'),  # Smaller font
                              bg='#2c3e50', fg='#ecf0f1')
        self.motor_title_label.pack(pady=5)  # Reduced padding
        
        # Motor frames container
        self.motors_frame = ttk.Frame(main_frame)
        self.motors_frame.pack(fill='both', expand=True, pady=10)  # Reduced padding
        
        # Create motor display frames (initially empty)
        self.motor_frames = []
        self.motor_labels = {}
        
        # Motor window status bar
        self.motor_status_label = tk.Label(main_frame, text="Waiting for motor data...", 
                                          font=('Arial', 10), 
                                          bg='#2c3e50', fg='#f39c12')
        self.motor_status_label.pack(side='bottom', pady=5)
    
    def on_closing(self):
        """Handle window closing"""
        try:
            if self.motor_window:
                self.motor_window.destroy()
            if self.control_window:
                self.control_window.destroy()
            rospy.signal_shutdown("GUI closed")
        except:
            pass
    
    def create_motor_frame(self, parent, motor_index):
        """Create a frame for displaying motor data"""
        # Calculate grid position
        row = motor_index // self.motors_per_row
        col = motor_index % self.motors_per_row
        
        # Get serial port for this motor
        serial_port = "Unknown"
        if self.motor_names_received and motor_index < len(self.received_serial_ports):
            serial_port = self.received_serial_ports[motor_index]
        
        # Motor container with name and serial port in title - more compact
        motor_container = ttk.LabelFrame(parent, text=f"  {self.motor_names[motor_index]} ({serial_port})  ", 
                                        padding=5)  # Reduced padding
        motor_container.grid(row=row, column=col, 
                           padx=5, pady=5, sticky='nsew')  # Reduced padding
        
        # Configure grid weights
        parent.grid_rowconfigure(row, weight=1)
        parent.grid_columnconfigure(col, weight=1)
        
        # Status indicator - more compact
        status_frame = ttk.Frame(motor_container)
        status_frame.pack(fill='x', pady=2)  # Reduced padding
        
        status_label = tk.Label(status_frame, text="Status:", font=('Arial', 8, 'bold'))  # Smaller font
        status_label.pack(side='left')
        
        status_value = tk.Label(status_frame, text="DISCONNECTED", 
                               font=('Arial', 8, 'bold'), fg='red')  # Smaller font
        status_value.pack(side='right')
        
        # Motor inversion checkbox - more compact
        inversion_frame = ttk.Frame(motor_container)
        inversion_frame.pack(fill='x', pady=1)  # Reduced padding
        
        inversion_var = tk.BooleanVar()
        inversion_checkbox = tk.Checkbutton(inversion_frame, text="Invert", 
                                          variable=inversion_var,
                                          font=('Arial', 7),  # Smaller font
                                          command=lambda idx=motor_index: self.on_motor_inversion_changed(idx))
        inversion_checkbox.pack(side='left')
        
        # Store inversion variable
        self.motor_inversion_vars[motor_index] = inversion_var
        
        # Motor control mode selection for arm motors (Motor 5-10) - more compact
        motor_num = motor_index + 1
        if motor_num >= 5 and motor_num <= 10:
            control_mode_frame = ttk.LabelFrame(motor_container, text="Mode", padding=2)  # Smaller padding and text
            control_mode_frame.pack(fill='x', pady=2)
            
            # Control mode variable
            control_mode_var = tk.IntVar()
            control_mode_var.set(self.motor_control_modes[motor_index] if motor_index < len(self.motor_control_modes) else 0)
            
            # RPM mode radio button
            rpm_radio = tk.Radiobutton(control_mode_frame, text="RPM", 
                                     variable=control_mode_var, value=0,
                                     font=('Arial', 7),  # Smaller font
                                     command=lambda idx=motor_index: self.on_motor_control_mode_changed(idx))
            rpm_radio.pack(side='left', padx=2)
            
            # Duty cycle mode radio button
            duty_radio = tk.Radiobutton(control_mode_frame, text="Duty", 
                                      variable=control_mode_var, value=1,
                                      font=('Arial', 7),  # Smaller font
                                      command=lambda idx=motor_index: self.on_motor_control_mode_changed(idx))
            duty_radio.pack(side='left', padx=2)
            
            # Store control mode variable
            self.motor_control_mode_vars[motor_index] = control_mode_var
            
            # Individual limits frame - more compact
            limits_frame = ttk.LabelFrame(motor_container, text="Limits", padding=2)  # Smaller padding and text
            limits_frame.pack(fill='x', pady=2)
            
            # RPM limit - more compact
            rpm_limit_frame = ttk.Frame(limits_frame)
            rpm_limit_frame.pack(fill='x', pady=1)
            
            tk.Label(rpm_limit_frame, text="RPM:", font=('Arial', 7)).pack(side='left')  # Smaller font
            rpm_limit_entry = tk.Entry(rpm_limit_frame, width=6, font=('Arial', 7))  # Smaller width and font
            rpm_limit_entry.insert(0, str(int(self.individual_rpm_limits[motor_index] if motor_index < len(self.individual_rpm_limits) else 5000)))
            rpm_limit_entry.pack(side='right', padx=2)  # Reduced padding
            
            # Duty cycle limit - more compact
            duty_limit_frame = ttk.Frame(limits_frame)
            duty_limit_frame.pack(fill='x', pady=1)
            
            tk.Label(duty_limit_frame, text="Duty:", font=('Arial', 7)).pack(side='left')  # Smaller font and text
            duty_limit_entry = tk.Entry(duty_limit_frame, width=6, font=('Arial', 7))  # Smaller width and font
            duty_limit_entry.insert(0, str(self.individual_duty_cycle_limits[motor_index] if motor_index < len(self.individual_duty_cycle_limits) else 1.0))
            duty_limit_entry.pack(side='right', padx=2)  # Reduced padding
            
            # Update button for this motor's limits - more compact
            update_button = tk.Button(limits_frame, text="Update", font=('Arial', 7),  # Smaller font
                                    command=lambda idx=motor_index: self.update_individual_motor_limits(idx))
            update_button.pack(pady=2)  # Reduced padding
            
            # Store limit entry variables
            self.motor_rpm_limit_entries[motor_index] = rpm_limit_entry
            self.motor_duty_limit_entries[motor_index] = duty_limit_entry
        
        # Data display grid - split into two columns for better visibility, more compact
        data_frame = ttk.Frame(motor_container)
        data_frame.pack(fill='both', expand=True)
        
        # Create labels for each parameter - split into left and right columns, more compact
        left_parameters = [
            ("Voltage:", "V"),
            ("Current:", "A"),
            ("FET Temp:", "°C"),
            ("Motor Temp:", "°C")
        ]
        
        right_parameters = [
            ("RPM:", ""),
            ("Duty:", "%"),
            ("Fault:", ""),
            ("Power:", "W")
        ]
        
        labels = {}
        
        # Left column parameters - more compact
        for i, (param, unit) in enumerate(left_parameters):
            # Parameter name
            param_label = tk.Label(data_frame, text=param, font=('Arial', 7, 'bold'))  # Smaller font
            param_label.grid(row=i, column=0, sticky='w', padx=2, pady=1)  # Reduced padding
            
            # Parameter value
            value_label = tk.Label(data_frame, text="--------", font=('Arial', 7))  # Smaller font
            value_label.grid(row=i, column=1, sticky='e', padx=2, pady=1)  # Reduced padding
            
            # Unit
            unit_label = tk.Label(data_frame, text=unit, font=('Arial', 7))  # Smaller font
            unit_label.grid(row=i, column=2, sticky='w', padx=1, pady=1)  # Reduced padding
            
            labels[param] = value_label
        
        # Right column parameters - more compact
        for i, (param, unit) in enumerate(right_parameters):
            # Parameter name
            param_label = tk.Label(data_frame, text=param, font=('Arial', 7, 'bold'))  # Smaller font
            param_label.grid(row=i, column=3, sticky='w', padx=8, pady=1)  # Reduced padding to separate columns
            
            # Parameter value
            value_label = tk.Label(data_frame, text="--------", font=('Arial', 7))  # Smaller font
            value_label.grid(row=i, column=4, sticky='e', padx=2, pady=1)  # Reduced padding
            
            # Unit
            unit_label = tk.Label(data_frame, text=unit, font=('Arial', 7))  # Smaller font
            unit_label.grid(row=i, column=5, sticky='w', padx=1, pady=1)  # Reduced padding
            
            labels[param] = value_label
        
        # Target values display section - add after regular data
        targets_frame = ttk.LabelFrame(motor_container, text="Targets", padding=2)
        targets_frame.pack(fill='x', pady=2)
        
        # Target parameters - compact display
        target_parameters = [
            ("Target RPM:", ""),
            ("Target Duty:", "%"),
            ("Controller:", "")
        ]
        
        target_labels = {}
        for i, (param, unit) in enumerate(target_parameters):
            # Parameter name
            param_label = tk.Label(targets_frame, text=param, font=('Arial', 7, 'bold'))
            param_label.grid(row=i, column=0, sticky='w', padx=2, pady=1)
            
            # Parameter value
            value_label = tk.Label(targets_frame, text="0.0", font=('Arial', 7), fg='#e74c3c')  # Red color for targets
            value_label.grid(row=i, column=1, sticky='e', padx=2, pady=1)
            
            # Unit
            unit_label = tk.Label(targets_frame, text=unit, font=('Arial', 7))
            unit_label.grid(row=i, column=2, sticky='w', padx=1, pady=1)
            
            target_labels[param] = value_label
        
        # Store references including targets and motor container for title updates
        self.motor_labels[motor_index] = {
            'status': status_value,
            'data': labels,
            'targets': target_labels,
            'container': motor_container  # Store container for title updates
        }
        
        return motor_container
    
    def create_summary_frame(self, parent):
        """Create summary statistics frame"""
        summary_frame = ttk.LabelFrame(parent, text="  SYSTEM SUMMARY  ", padding=5)  # Reduced padding
        summary_frame.pack(fill='x', pady=5)  # Reduced padding
        
        # Summary grid
        summary_grid = ttk.Frame(summary_frame)
        summary_grid.pack()
        
        # Summary parameters
        summary_params = [
            ("Connected Motors:", ""),
            ("Average Voltage:", "V"),
            ("Total Current:", "A"),
            ("Total Power:", "W")
        ]
        
        self.summary_labels = {}
        for i, (param, unit) in enumerate(summary_params):
            # Parameter name - smaller font
            param_label = tk.Label(summary_grid, text=param, font=('Arial', 9, 'bold'))  # Reduced font
            param_label.grid(row=0, column=i*3, sticky='w', padx=5)  # Reduced padding
            
            # Parameter value - smaller font
            value_label = tk.Label(summary_grid, text="--", font=('Arial', 9, 'bold'), fg='#2980b9')  # Reduced font
            value_label.grid(row=0, column=i*3+1, sticky='e', padx=3)  # Reduced padding
            
            # Unit - smaller font
            unit_label = tk.Label(summary_grid, text=unit, font=('Arial', 9))  # Reduced font
            unit_label.grid(row=0, column=i*3+2, sticky='w', padx=1)  # Reduced padding
            
            self.summary_labels[param] = value_label
    
    def create_control_panel(self, parent):
        """Create RPM limits control panel with input boxes and update button"""
        control_frame = ttk.LabelFrame(parent, text="  GLOBAL RPM LIMITS CONTROL  ", padding=10)
        control_frame.pack(fill='x', pady=10)
        
        # Info label
        info_label = tk.Label(control_frame, text="Note: These limits apply to mobility and flipper motors only. Arm motors use individual limits.", 
                             font=('Arial', 9), fg='#7f8c8d')
        info_label.pack(pady=5)
        
        # Control grid
        control_grid = ttk.Frame(control_frame)
        control_grid.pack(fill='x')
        
        # Control parameters (removed lower_arm and upper_arm)
        control_params = [
            ("Mobility Max RPM:", "mobility", self.mobility_max_rpm),
            ("Flipper Max RPM:", "flipper", self.flipper_max_rpm),
            ("D-Hat RPM:", "dhat", self.dhat_rpm)
        ]
        
        self.control_entries = {}
        self.control_labels = {}
        
        for i, (label_text, key, default_value) in enumerate(control_params):
            row = 0  # Single row since we have 3 parameters now
            col = i * 3  # Space them out horizontally
            
            # Parameter label
            label = tk.Label(control_grid, text=label_text, font=('Arial', 10, 'bold'))
            label.grid(row=row, column=col, sticky='w', padx=5, pady=5)
            
            # Entry box for max RPM
            entry = tk.Entry(control_grid, width=8, font=('Arial', 10))
            entry.insert(0, str(int(default_value)))
            entry.grid(row=row, column=col+1, sticky='w', padx=5, pady=5)
            self.control_entries[key] = entry
            
            # Current value label
            current_label = tk.Label(control_grid, text=f"Current: {int(default_value)}", 
                                   font=('Arial', 9), fg='#2980b9')
            current_label.grid(row=row, column=col+2, sticky='w', padx=10, pady=5)
            self.control_labels[key] = current_label
        
        # Update button
        button_frame = ttk.Frame(control_frame)
        button_frame.pack(fill='x', pady=10)
        
        update_button = tk.Button(button_frame, text="Update Global RPM Limits", 
                                 font=('Arial', 12, 'bold'), 
                                 bg='#27ae60', fg='white',
                                 command=self.update_rpm_limits)
        update_button.pack(side='left', padx=10)
        
        # Status label
        self.rpm_status_label = tk.Label(button_frame, text="Ready to update", 
                                        font=('Arial', 10), fg='#7f8c8d')
        self.rpm_status_label.pack(side='left', padx=20)
    
    def create_robot_status_panel(self, parent):
        """Create robot status display panel"""
        status_frame = ttk.LabelFrame(parent, text="  ROBOT STATUS & CONTROL  ", padding=10)
        status_frame.pack(fill='x', pady=5)
        
        # Status grid
        status_grid = ttk.Frame(status_frame)
        status_grid.pack(fill='x')
        
        # Status parameters
        status_params = [
            ("Control Mode:", "control_mode"),
            ("Connection:", "connection"),
            ("Last Update:", "last_update")
        ]
        
        self.robot_status_labels = {}
        
        for i, (label_text, key) in enumerate(status_params):
            row = i // 2
            col = (i % 2) * 3
            
            # Parameter label
            label = tk.Label(status_grid, text=label_text, font=('Arial', 11, 'bold'))
            label.grid(row=row, column=col, sticky='w', padx=10, pady=5)
            
            # Parameter value
            value_label = tk.Label(status_grid, text="--", font=('Arial', 11, 'bold'), 
                                  fg='#e74c3c')
            value_label.grid(row=row, column=col+1, sticky='w', padx=10, pady=5)
            
            self.robot_status_labels[key] = value_label
        
        # Control buttons frame
        control_buttons_frame = ttk.Frame(status_frame)
        control_buttons_frame.pack(fill='x', pady=10)
        
        # Mode control buttons
        mode_frame = ttk.Frame(control_buttons_frame)
        mode_frame.pack(side='left', padx=10)
        
        mode_label = tk.Label(mode_frame, text="Force Mode:", font=('Arial', 10, 'bold'))
        mode_label.pack(side='top', pady=2)
        
        mode_buttons_frame = ttk.Frame(mode_frame)
        mode_buttons_frame.pack(side='top')
        
        movement_button = tk.Button(mode_buttons_frame, text="Movement", 
                                   font=('Arial', 10, 'bold'), 
                                   bg='#2ecc71', fg='white', width=10,
                                   command=lambda: self.force_mode_change(0))
        movement_button.pack(side='left', padx=2)
        
        arm_button = tk.Button(mode_buttons_frame, text="Arm", 
                              font=('Arial', 10, 'bold'), 
                              bg='#e67e22', fg='white', width=10,
                              command=lambda: self.force_mode_change(1))
        arm_button.pack(side='left', padx=2)
        
        # Status message for control actions
        self.control_status_label = tk.Label(control_buttons_frame, text="Ready to send commands", 
                                           font=('Arial', 10), fg='#7f8c8d')
        self.control_status_label.pack(side='right', padx=20)
        
        # Configure grid weights
        for i in range(2):
            status_grid.grid_columnconfigure(i*3, weight=1)
            status_grid.grid_columnconfigure(i*3+1, weight=1)
    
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
        self.create_motor_frames()
        self.motors_initialized = True
        
        # Update connection status display if we already have the data
        if self.motor_connection_status_received:
            self.update_motor_connection_display()
        
        rospy.loginfo(f"Motor system initialized: {self.num_motors} motors detected")
        rospy.loginfo(f"Motor names: {self.motor_names}")
        
        return True
    
    def generate_motor_names(self):
        """Generate motor names based on configuration"""
        self.motor_names = []
        
        # Priority order: received motor names > custom names > default names
        if self.motor_names_received and len(self.received_motor_names) >= self.num_motors:
            # Use received motor names from robot system
            self.motor_names = self.received_motor_names[:self.num_motors]
            rospy.loginfo(f"Using received motor names: {self.motor_names}")
        elif self.custom_motor_names and len(self.custom_motor_names) >= self.num_motors:
            # Use custom names if provided
            self.motor_names = self.custom_motor_names[:self.num_motors]
            rospy.loginfo(f"Using custom motor names: {self.motor_names}")
        else:
            # Generate default names
            for i in range(self.num_motors):
                self.motor_names.append(f"{self.motor_name_prefix} {i+1}")
            rospy.loginfo(f"Using default motor names: {self.motor_names}")
    
    def update_motor_frame_names(self):
        """Update motor frame names with received names"""
        try:
            # Update motor names array
            self.motor_names = self.received_motor_names[:self.num_motors]
            
            # Update GUI frame titles with motor names and serial ports
            for i in range(self.num_motors):
                if i < len(self.motor_frames) and i < len(self.motor_names):
                    # Get serial port for this motor
                    serial_port = "Unknown"
                    if len(self.received_serial_ports) > i:
                        serial_port = self.received_serial_ports[i]
                    
                    # Update the labelframe text with both name and serial port
                    new_title = f"  {self.motor_names[i]} ({serial_port})  "
                    self.motor_frames[i].configure(text=new_title)
            
            # Update window titles
            self.control_window.title(f"Robot Control & Status - {self.num_motors} Motors")
            self.motor_window.title(f"Motor Telemetry Display - {self.num_motors} Motors")
            
            rospy.loginfo(f"Updated motor frame names: {self.motor_names}")
            if len(self.received_serial_ports) >= self.num_motors:
                rospy.loginfo(f"Updated serial port displays in titles: {self.received_serial_ports[:self.num_motors]}")
            
        except Exception as e:
            rospy.logerr(f"Error updating motor frame names: {e}")
    
    def create_motor_frames(self):
        """Create motor frames after motor count is determined"""
        # Calculate window size based on motor count
        cols = min(self.motors_per_row, self.num_motors)
        rows = (self.num_motors + cols - 1) // cols
        
        # Initialize motor inversions array (only if not already received from robot system)
        if not self.motor_inversion_received:
            self.motor_inversions = [False] * self.num_motors
        else:
            # Ensure we have the right number of elements
            while len(self.motor_inversions) < self.num_motors:
                self.motor_inversions.append(False)
            # Trim if we have too many
            self.motor_inversions = self.motor_inversions[:self.num_motors]
        
        # Initialize motor control modes array with defaults
        # Motor 1-5, 8, 10 use RPM mode (0), Motor 6-7, 9 use duty cycle mode (1)
        default_modes = []
        for i in range(self.num_motors):
            motor_num = i + 1
            if motor_num in [6, 7, 9]:  # Hombro, Codo, and Pitch motors use duty cycle
                default_modes.append(1)  # DUTY_CYCLE_MODE
            else:
                default_modes.append(0)  # RPM_MODE
        self.motor_control_modes = default_modes
        
        # Initialize motor connection status arrays with defaults (all disconnected initially)
        self.motor_connection_status = [False] * self.num_motors
        self.motor_last_seen = ['Never'] * self.num_motors
        
        # Initialize individual motor limits arrays with defaults
        # Set reasonable defaults for each motor
        default_rpm_limits = [5000.0] * self.num_motors
        default_duty_limits = [1.0] * self.num_motors
        
        # Set specific defaults for arm motors
        for i in range(self.num_motors):
            motor_num = i + 1
            if motor_num == 5:  # Cadera
                default_rpm_limits[i] = 3000.0
                default_duty_limits[i] = 0.1
            elif motor_num == 6:  # Hombro
                default_rpm_limits[i] = 3000.0
                default_duty_limits[i] = 0.1
            elif motor_num == 7:  # Codo
                default_rpm_limits[i] = 3000.0
                default_duty_limits[i] = 0.1
            elif motor_num == 8:  # Roll
                default_rpm_limits[i] = 2000.0
                default_duty_limits[i] = 0.1
            elif motor_num == 9:  # Pitch
                default_rpm_limits[i] = 1000.0
                default_duty_limits[i] = 0.1
            elif motor_num == 10:  # Grip
                default_rpm_limits[i] = 1000.0
                default_duty_limits[i] = 0.1
        
        self.individual_rpm_limits = default_rpm_limits
        self.individual_duty_cycle_limits = default_duty_limits
        
        # Create motor frames
        for i in range(self.num_motors):
            motor_frame = self.create_motor_frame(self.motors_frame, i)
            self.motor_frames.append(motor_frame)
        
        # Update checkboxes with received motor inversion data (if available)
        if self.motor_inversion_received and len(self.motor_inversions) >= self.num_motors:
            rospy.loginfo(f"Updating checkboxes with received motor inversion data: {self.motor_inversions}")
            for i in range(self.num_motors):
                if i in self.motor_inversion_vars:
                    self.motor_inversion_vars[i].set(self.motor_inversions[i])
                    rospy.loginfo(f"Motor {i+1}: checkbox set to {self.motor_inversions[i]}")
        else:
            rospy.loginfo("No motor inversion data received yet - checkboxes will be updated when data arrives")
        
        # Update motor frame titles with serial ports if available
        if self.motor_names_received and len(self.received_serial_ports) >= self.num_motors:
            rospy.loginfo(f"Updating motor frame titles with received serial port data: {self.received_serial_ports}")
            for i in range(self.num_motors):
                if i < len(self.motor_frames):
                    serial_port = self.received_serial_ports[i] if i < len(self.received_serial_ports) else "Unknown"
                    new_title = f"  {self.motor_names[i]} ({serial_port})  "
                    self.motor_frames[i].configure(text=new_title)
                    rospy.loginfo(f"Motor {i+1}: title updated to '{new_title}'")
        else:
            rospy.loginfo("No serial port data received yet - titles will be updated when data arrives")
        
        # Update window titles
        self.control_window.title(f"Robot Control & Status - {self.num_motors} Motors")
        self.motor_window.title(f"Motor Telemetry Display - {self.num_motors} Motors")
        
        # Resize motor window based on motor count
        width = max(800, cols * 250)
        height = max(600, rows * 350 + 150)  # Increased height for checkbox
        self.motor_window.geometry(f"{width}x{height}+50+100")
        
        # Update motor window status
        self.motor_status_label.config(text=f"Displaying {self.num_motors} motors")
        
        rospy.loginfo(f"Created GUI frames for {self.num_motors} motors in motor window")
    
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
        
        try:
            self.data_queue.put(msg.sensors, block=False)
        except queue.Full:
            pass  # Skip if queue is full
    
    def parse_motor_data(self, motor_index):
        """Parse sensor data for a specific motor"""
        if not self.latest_data or len(self.latest_data) < (motor_index + 1) * self.values_per_motor:
            return None
        
        start_idx = motor_index * self.values_per_motor
        motor_data = self.latest_data[start_idx:start_idx + self.values_per_motor]
        
        # Apply voltage offset correction
        corrected_voltage = motor_data[0] - self.voltage_offset
        
        return {
            'voltage': corrected_voltage,
            'current': motor_data[1],
            'temp_fet': motor_data[2],
            'temp_motor': motor_data[3],
            'rpm': motor_data[4],
            'duty_cycle': motor_data[5],
            'fault_code': int(motor_data[6])
        }
    
    def get_connection_status(self, motor_data):
        """Determine if motor is connected based on data"""
        if motor_data is None:
            return "DISCONNECTED"
        
        # Check using raw voltage (before offset correction) to detect disconnection
        # A motor is considered disconnected if all critical values are zero
        if (motor_data['voltage'] + self.voltage_offset <= 0.5 and  # Check raw voltage is very low
            motor_data['current'] == 0.0 and 
            motor_data['temp_fet'] == 0.0):
            return "DISCONNECTED"
        else:
            return "CONNECTED"
    
    def get_fault_description(self, fault_code):
        """Get human-readable fault description with color coding"""
        fault_codes = {
            0: ("No fault", "green"),
            1: ("Over voltage", "red"),
            2: ("Under voltage", "red"), 
            3: ("DRV error", "red"),
            4: ("Abs over current", "red"),
            5: ("Over temp FET", "orange"),
            6: ("Over temp motor", "orange"),
            7: ("Over temp ACCEL", "orange"),
            8: ("Over temp PCBA", "orange"),
            9: ("CAN command", "blue"),
            10: ("BMS limit", "red"),
            11: ("Encoder SPI", "red"),
            12: ("Encoder SINCOS", "red"),
            13: ("Encoder resolver", "red"),
            14: ("Flash corruption", "red"),
            15: ("High offset current sensor 1", "red"),
            16: ("High offset current sensor 2", "red"),
            17: ("High offset current sensor 3", "red"),
            18: ("Unbalanced currents", "red")
        }
        
        if fault_code in fault_codes:
            return fault_codes[fault_code]
        else:
            return (f"Unknown ({fault_code})", "red")
    
    def update_motor_display(self, motor_index):
        """Update display for a specific motor"""
        motor_data = self.parse_motor_data(motor_index)
        status = self.get_connection_status(motor_data)
        labels = self.motor_labels[motor_index]
        
        if status == "CONNECTED":
            # Update status
            labels['status'].config(text="CONNECTED", fg='green')
            
            # Update data with color coding for safety monitoring
            labels['data']["Voltage:"].config(text=f"{motor_data['voltage']:8.2f}", fg='black')
            labels['data']["Current:"].config(text=f"{motor_data['current']:8.2f}", fg='black')
            
            # Display FET temperature with color coding
            fet_temp = motor_data['temp_fet']
            temp_color = 'black'
            if fet_temp > 70:  # Warning temperature
                temp_color = 'orange'
            elif fet_temp > 85:  # Critical temperature
                temp_color = 'red'
            labels['data']["FET Temp:"].config(text=f"{fet_temp:8.1f}", fg=temp_color)
            
            # Display motor temperature with color coding
            motor_temp = motor_data['temp_motor']
            motor_temp_color = 'black'
            if motor_temp > 80:  # Warning temperature for motor
                motor_temp_color = 'orange'
            elif motor_temp > 100:  # Critical temperature for motor
                motor_temp_color = 'red'
            labels['data']["Motor Temp:"].config(text=f"{motor_temp:8.1f}", fg=motor_temp_color)
            
            labels['data']["RPM:"].config(text=f"{motor_data['rpm']:8.0f}", fg='black')
            
            # Display duty cycle as percentage with color coding
            duty_percent = motor_data['duty_cycle'] * 100
            duty_color = 'black'
            if abs(duty_percent) > 80:  # High duty cycle warning
                duty_color = 'orange'
            elif abs(duty_percent) > 95:  # Very high duty cycle warning
                duty_color = 'red'
            labels['data']["Duty:"].config(text=f"{duty_percent:8.1f}", fg=duty_color)
            
            # Display fault with color coding
            fault_desc, fault_color = self.get_fault_description(motor_data['fault_code'])
            labels['data']["Fault:"].config(text=fault_desc, fg=fault_color)
            
            # Calculate and display power
            power = motor_data['voltage'] * motor_data['current']
            labels['data']["Power:"].config(text=f"{power:8.2f}", fg='black')
            
        else:
            # Update status
            labels['status'].config(text="DISCONNECTED", fg='red')
            
            # Clear data
            for param in labels['data']:
                labels['data'][param].config(text="--------", fg='gray')
        
        # Update target values regardless of connection status
        if 'targets' in labels and self.motor_targets_received:
            try:
                # Update target RPM
                if motor_index < len(self.motor_target_rpm):
                    target_rpm = self.motor_target_rpm[motor_index]
                    labels['targets']["Target RPM:"].config(text=f"{target_rpm:8.0f}")
                
                # Update target duty cycle
                if motor_index < len(self.motor_target_duty_cycle):
                    target_duty = self.motor_target_duty_cycle[motor_index] * 100  # Convert to percentage
                    labels['targets']["Target Duty:"].config(text=f"{target_duty:8.1f}")
                
                # Update controller input
                if motor_index < len(self.controller_inputs):
                    controller_input = self.controller_inputs[motor_index]
                    labels['targets']["Controller:"].config(text=str(controller_input))
                    
            except (IndexError, AttributeError) as e:
                rospy.logdebug(f"Error updating targets for motor {motor_index}: {e}")
        elif 'targets' in labels:
            # Clear target values if no data received
            for param in labels['targets']:
                labels['targets'][param].config(text="0.0")
    
    def update_summary(self):
        """Update summary statistics"""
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
        
        # Check for low battery alert
        if avg_voltage > 0 and avg_voltage < self.low_battery_threshold:
            if not self.battery_alert_active:
                self.battery_alert_active = True
                rospy.logwarn(f"LOW BATTERY ALERT! Average voltage: {avg_voltage:.2f}V (threshold: {self.low_battery_threshold}V)")
        else:
            if self.battery_alert_active:
                self.battery_alert_active = False
                self.reset_alert_colors()
                rospy.loginfo("Battery voltage back to normal")
        
        # Update summary labels
        self.summary_labels["Connected Motors:"].config(text=f"{len(connected_motors)}/{self.num_motors}")
        self.summary_labels["Average Voltage:"].config(text=f"{avg_voltage:6.2f}")
        self.summary_labels["Total Current:"].config(text=f"{total_current:6.2f}")
        self.summary_labels["Total Power:"].config(text=f"{total_power:6.2f}")
        
        # Handle battery alert flashing
        if self.battery_alert_active:
            self.handle_battery_alert()
    
    def handle_battery_alert(self):
        """Handle the battery alert flashing between red and white"""
        self.alert_counter += 1
        
        # Flash every 3 update cycles (approximately 1.5 seconds at 500ms intervals)
        if self.alert_counter % 3 == 0:
            self.alert_flash_state = not self.alert_flash_state
            
            if self.alert_flash_state:
                # Red color
                bg_color = self.alert_red_color
                fg_color = '#ffffff'  # White text on red background
                alert_text = " ⚠️ BATERÍA BAJA ⚠️"
            else:
                # White color
                bg_color = self.alert_white_color
                fg_color = '#000000'  # Black text on white background
                alert_text = " ⚠️ BATERÍA BAJA ⚠️"
            
            # Update both windows' background colors and titles
            try:
                if self.control_window:
                    self.control_window.configure(bg=bg_color)
                    if self.num_motors > 0:
                        self.control_window.title(f"Robot Control & Status - {self.num_motors} Motors{alert_text}")
                    else:
                        self.control_window.title(f"Robot Control & Status{alert_text}")
                    
                    # Update labels in control window
                    if hasattr(self, 'control_title_label'):
                        self.control_title_label.configure(bg=bg_color, fg=fg_color, text=f"ROBOT CONTROL & STATUS{alert_text}")
                    if hasattr(self, 'time_label'):
                        self.time_label.configure(bg=bg_color, fg=fg_color)
                    if hasattr(self, 'motor_count_label'):
                        self.motor_count_label.configure(bg=bg_color, fg=fg_color)
                    if hasattr(self, 'status_label'):
                        self.status_label.configure(bg=bg_color, fg=fg_color)
                
                if self.motor_window:
                    self.motor_window.configure(bg=bg_color)
                    if self.num_motors > 0:
                        self.motor_window.title(f"Motor Telemetry Display - {self.num_motors} Motors{alert_text}")
                    else:
                        self.motor_window.title(f"Motor Telemetry Display{alert_text}")
                    
                    # Update motor window labels
                    if hasattr(self, 'motor_title_label'):
                        self.motor_title_label.configure(bg=bg_color, fg=fg_color, text=f"MOTOR TELEMETRY DISPLAY{alert_text}")
                    if hasattr(self, 'motor_status_label'):
                        self.motor_status_label.configure(bg=bg_color, fg=fg_color)
                        
            except Exception as e:
                rospy.logerr(f"Error updating alert colors: {e}")
    
    def reset_alert_colors(self):
        """Reset window colors to normal when alert is disabled"""
        try:
            if self.control_window:
                self.control_window.configure(bg=self.normal_bg_color)
                if self.num_motors > 0:
                    self.control_window.title(f"Robot Control & Status - {self.num_motors} Motors")
                else:
                    self.control_window.title("Robot Control & Status")
                
                # Reset labels in control window
                if hasattr(self, 'control_title_label'):
                    self.control_title_label.configure(bg=self.normal_bg_color, fg='#ecf0f1', text="ROBOT CONTROL & STATUS")
                if hasattr(self, 'time_label'):
                    self.time_label.configure(bg=self.normal_bg_color, fg='#bdc3c7')
                if hasattr(self, 'motor_count_label'):
                    self.motor_count_label.configure(bg=self.normal_bg_color, fg='#95a5a6')
                if hasattr(self, 'status_label'):
                    self.status_label.configure(bg=self.normal_bg_color, fg='#f39c12')
            
            if self.motor_window:
                self.motor_window.configure(bg=self.normal_bg_color)
                if self.num_motors > 0:
                    self.motor_window.title(f"Motor Telemetry Display - {self.num_motors} Motors")
                else:
                    self.motor_window.title("Motor Telemetry Display")
                
                # Reset motor window labels
                if hasattr(self, 'motor_title_label'):
                    self.motor_title_label.configure(bg=self.normal_bg_color, fg='#ecf0f1', text="MOTOR TELEMETRY DISPLAY")
                if hasattr(self, 'motor_status_label'):
                    self.motor_status_label.configure(bg=self.normal_bg_color, fg='#f39c12')
                    
        except Exception as e:
            rospy.logerr(f"Error resetting alert colors: {e}")
        
        # Reset alert state
        self.alert_flash_state = False
        self.alert_counter = 0
    
    def update_gui(self):
        """Update GUI periodically - handles multiple windows"""
        try:
            # Check if windows are still alive
            if not self.control_window or not self.motor_window:
                return
            
            # Check for new data
            try:
                while True:
                    self.latest_data = self.data_queue.get_nowait()
                    self.data_received = True
            except queue.Empty:
                pass
            
            # Update time
            current_time = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
            self.time_label.config(text=f"Time: {current_time}")
            
            # Update motor count display
            if self.motors_initialized:
                self.motor_count_label.config(text=f"Motors: {self.num_motors} initialized")
            else:
                self.motor_count_label.config(text="Motors: Waiting for data to initialize...")
            
            # Update control panel
            self.update_control_panel()
            
            # Update robot status panel
            self.update_robot_status_panel()
            
            # Update displays
            if self.data_received and self.motors_initialized:
                self.status_label.config(text="Receiving telemetry data", fg='green')
                self.motor_status_label.config(text="Displaying live motor data", fg='green')
                
                # Update each motor display
                for i in range(self.num_motors):
                    self.update_motor_display(i)
                
                # Update summary
                self.update_summary()
            else:
                if not self.motors_initialized:
                    self.status_label.config(text="Waiting for first data to initialize motors...", fg='orange')
                    self.motor_status_label.config(text="Waiting for motor data...", fg='orange')
                else:
                    self.status_label.config(text="Waiting for sensor data...", fg='orange')
                    self.motor_status_label.config(text="Waiting for sensor data...", fg='orange')
            
        except Exception as e:
            rospy.logerr(f"GUI update error: {e}")
        
        # Schedule next update
        self.root.after(500, self.update_gui)  # Update every 500ms
    
    def update_control_panel(self):
        """Update control panel with current global RPM limit values"""
        try:
            # Update current RPM limit labels if we have received limits (mobility, flipper, and dhat)
            if self.rpm_limits_received and hasattr(self, 'control_labels'):
                if 'mobility' in self.control_labels:
                    self.control_labels['mobility'].config(text=f"Current: {int(self.mobility_max_rpm)}")
                if 'flipper' in self.control_labels:
                    self.control_labels['flipper'].config(text=f"Current: {int(self.flipper_max_rpm)}")
                if 'dhat' in self.control_labels:
                    self.control_labels['dhat'].config(text=f"Current: {int(self.dhat_rpm)}")
            
            # Update status
            if hasattr(self, 'rpm_status_label'):
                if self.rpm_limits_received:
                    self.rpm_status_label.config(text="Global RPM limits received from robot", fg='green')
                else:
                    self.rpm_status_label.config(text="Waiting for global RPM limits...", fg='orange')
            
        except Exception as e:
            rospy.logerr(f"Control panel update error: {e}")
    
    def update_rpm_limits(self):
        """Update global RPM limits from GUI input boxes and publish"""
        try:
            # Get values from GUI entries (mobility, flipper, and dhat)
            mobility_rpm = float(self.control_entries['mobility'].get())
            flipper_rpm = float(self.control_entries['flipper'].get())
            dhat_rpm = float(self.control_entries['dhat'].get())
            
            # Validate values
            if any(rpm < 0 for rpm in [mobility_rpm, flipper_rpm, dhat_rpm]):
                self.rpm_status_label.config(text="Error: RPM values must be positive", fg='red')
                return
            
            if any(rpm > 50000 for rpm in [mobility_rpm, flipper_rpm, dhat_rpm]):
                self.rpm_status_label.config(text="Error: RPM values too high (max 50000)", fg='red')
                return
            
            # Create and publish RPM limits message (for mobility and flipper)
            limits_msg = RPMLimits()
            limits_msg.mobility_max_rpm = mobility_rpm
            limits_msg.flipper_max_rpm = flipper_rpm
            limits_msg.lower_arm_max_rpm = 0.0  # Not used - arm motors use individual limits
            limits_msg.upper_arm_max_rpm = 0.0  # Not used - arm motors use individual limits
            
            self.set_rpm_limits_publisher.publish(limits_msg)
            
            # Publish D-Hat RPM separately
            dhat_msg = Float32()
            dhat_msg.data = dhat_rpm
            self.set_dhat_rpm_publisher.publish(dhat_msg)
            
            # Request to save configuration
            self.request_save_config()
            
            self.rpm_status_label.config(text="Global RPM limits updated successfully!", fg='green')
            
            rospy.loginfo(f"Published new global RPM limits - Mobility: {mobility_rpm}, "
                         f"Flipper: {flipper_rpm}, D-Hat: {dhat_rpm}")
            rospy.loginfo("Note: Arm motors use individual limits, not global limits")
            
        except ValueError as e:
            self.rpm_status_label.config(text="Error: Invalid number format", fg='red')
            rospy.logerr(f"Invalid RPM limit values: {e}")
        except Exception as e:
            self.rpm_status_label.config(text="Error: Failed to update limits", fg='red')
            rospy.logerr(f"RPM limits update error: {e}")
    
    def ros_spin(self):
        """ROS spin in separate thread"""
        rospy.spin()
    
    def run(self):
        """Start the GUI - handles multi-window setup"""
        try:
            # Start the main event loop
            self.root.mainloop()
        except KeyboardInterrupt:
            rospy.loginfo("GUI stopped by user")
        except Exception as e:
            rospy.logerr(f"GUI error: {e}")
        finally:
            rospy.signal_shutdown("GUI closed")


    def rpm_limits_callback(self, msg):
        """Callback function for global RPM limits data"""
        try:
            self.latest_rpm_limits = msg
            self.rpm_limits_received = True
            
            # Update internal values (only mobility and flipper)
            self.mobility_max_rpm = msg.mobility_max_rpm
            self.flipper_max_rpm = msg.flipper_max_rpm
            # Note: lower_arm_max_rpm and upper_arm_max_rpm are ignored since arm motors use individual limits
            
            rospy.loginfo(f"Received global RPM limits - Mobility: {self.mobility_max_rpm}, "
                         f"Flipper: {self.flipper_max_rpm}")
            rospy.loginfo("Note: Arm motors use individual limits, not global limits")
            
        except Exception as e:
            rospy.logerr(f"RPM limits callback error: {e}")
    
    def robot_status_callback(self, msg):
        """Callback function for robot status data"""
        try:
            self.latest_robot_status = msg
            self.robot_status_received = True
            
            mode_str = "MOVEMENT" if msg.control_mode == 0 else "ARM"
            flipper_str = "REAR" if msg.selected_flipper == 0 else "FRONT"
            
            rospy.loginfo(f"Received robot status - Mode: {mode_str}, "
                         f"Selected Flipper: {flipper_str}")
            
        except Exception as e:
            rospy.logerr(f"Robot status callback error: {e}")
    
    def update_robot_status_panel(self):
        """Update robot status display panel"""
        if self.robot_status_received and self.latest_robot_status:
            msg = self.latest_robot_status
            
            # Update control mode
            if msg.control_mode == 0:
                mode_str = "MOVEMENT"
                mode_color = '#2ecc71'
            elif msg.control_mode == 1:
                mode_str = "ARM"
                mode_color = '#e67e22'
            else:
                mode_str = "UNKNOWN"
                mode_color = '#e74c3c'
            
            self.robot_status_labels['control_mode'].config(text=mode_str, fg=mode_color)
            
            # Update connection status
            self.robot_status_labels['connection'].config(text="CONNECTED", fg='#2ecc71')
            
            # Update last update time
            current_time = datetime.now().strftime('%H:%M:%S')
            self.robot_status_labels['last_update'].config(text=current_time, fg='#95a5a6')
        else:
            # No robot status received
            self.robot_status_labels['control_mode'].config(text="UNKNOWN", fg='#e74c3c')
            self.robot_status_labels['connection'].config(text="DISCONNECTED", fg='#e74c3c')
            self.robot_status_labels['last_update'].config(text="--", fg='#e74c3c')
    
    def force_mode_change(self, new_mode):
        """Force a mode change by publishing robot status"""
        try:
            # Create robot status message
            status_msg = RobotStatus()
            status_msg.control_mode = new_mode
            
            # Publish the status change
            self.robot_status_publisher.publish(status_msg)
            
            # Request to save configuration
            self.request_save_config()
            
            # Update status message
            if new_mode == 0:
                mode_str = "MOVEMENT"
            elif new_mode == 1:
                mode_str = "ARM"
            else:
                mode_str = "UNKNOWN"
            
            self.control_status_label.config(text=f"Forced mode change to {mode_str}", fg='green')
            
            rospy.loginfo(f"GUI forced mode change to {mode_str} (mode={new_mode})")
            
        except Exception as e:
            self.control_status_label.config(text="Error: Failed to change mode", fg='red')
            rospy.logerr(f"Mode change error: {e}")
    
    def motor_inversion_callback(self, msg):
        """Callback function for motor inversion data"""
        try:
            self.latest_motor_inversion = msg
            self.motor_inversion_received = True
            
            # Update internal motor inversions array
            self.motor_inversions = list(msg.motor_inversions)
            
            rospy.loginfo(f"Received motor inversion settings: {self.motor_inversions}")
            
            # Update GUI checkboxes if motors are initialized
            if self.motors_initialized and len(self.motor_inversions) >= self.num_motors:
                rospy.loginfo(f"Updating GUI checkboxes for {self.num_motors} motors")
                for i in range(self.num_motors):
                    if i in self.motor_inversion_vars:
                        old_value = self.motor_inversion_vars[i].get()
                        new_value = self.motor_inversions[i]
                        self.motor_inversion_vars[i].set(new_value)
                        rospy.loginfo(f"Motor {i+1}: checkbox updated from {old_value} to {new_value}")
                    else:
                        rospy.logwarn(f"Motor {i+1}: inversion variable not found in motor_inversion_vars")
            else:
                if not self.motors_initialized:
                    rospy.loginfo("Motors not yet initialized - will update checkboxes when motors are created")
                else:
                    rospy.logwarn(f"Motor inversion array length mismatch: received {len(self.motor_inversions)}, need {self.num_motors}")
            
            rospy.loginfo(f"Motor inversion callback completed successfully")
            
        except Exception as e:
            rospy.logerr(f"Motor inversion callback error: {e}")
    
    def motor_names_callback(self, msg):
        """Callback function for motor names data"""
        try:
            self.latest_motor_names = msg
            self.motor_names_received = True
            
            # Update internal motor names array
            self.received_motor_names = list(msg.motor_names)
            
            # Update internal serial ports array
            if hasattr(msg, 'serial_ports') and msg.serial_ports:
                self.received_serial_ports = list(msg.serial_ports)
            else:
                # If no serial ports received, create default values
                self.received_serial_ports = [f"Unknown-{i+1}" for i in range(len(self.received_motor_names))]
            
            rospy.loginfo(f"Received motor names: {self.received_motor_names}")
            rospy.loginfo(f"Received serial ports: {self.received_serial_ports}")
            
            # If motors are already initialized, update the GUI frames
            if self.motors_initialized and len(self.received_motor_names) >= self.num_motors:
                self.update_motor_frame_names()
            
        except Exception as e:
            rospy.logerr(f"Motor names callback error: {e}")
    
    def on_motor_inversion_changed(self, motor_index):
        """Handle motor inversion checkbox change"""
        try:
            if motor_index in self.motor_inversion_vars:
                new_state = self.motor_inversion_vars[motor_index].get()
                
                # Update internal state
                # Ensure the array is large enough
                while len(self.motor_inversions) <= motor_index:
                    self.motor_inversions.append(False)
                
                # Update the specific motor inversion
                self.motor_inversions[motor_index] = new_state
                
                # Publish the updated motor inversion settings
                self.publish_motor_inversion_settings()
                
                # Request to save configuration
                self.request_save_config()
                
                rospy.loginfo(f"Motor {motor_index + 1} inversion changed to: {new_state}")
                
        except Exception as e:
            rospy.logerr(f"Motor inversion change error: {e}")
    
    def publish_motor_inversion_settings(self):
        """Publish current motor inversion settings"""
        try:
            # Create motor inversion message
            inversion_msg = MotorInversion()
            inversion_msg.motor_inversions = self.motor_inversions
            
            # Publish the settings
            self.set_motor_inversion_publisher.publish(inversion_msg)
            
            rospy.loginfo(f"GUI Published motor inversion settings: {self.motor_inversions}")
            print(f"GUI Published motor inversion settings: {self.motor_inversions}")
            
        except Exception as e:
            rospy.logerr(f"Failed to publish motor inversion settings: {e}")
            print(f"Failed to publish motor inversion settings: {e}")
    
    def request_save_config(self):
        """Request the robot system to save configuration"""
        try:
            save_msg = String()
            save_msg.data = "save"
            self.save_config_publisher.publish(save_msg)
            rospy.loginfo("Requested configuration save")
        except Exception as e:
            rospy.logerr(f"Failed to request configuration save: {e}")

    def motor_control_modes_callback(self, msg):
        """Callback function for motor control modes data"""
        try:
            self.latest_motor_control_modes = msg
            self.motor_control_modes_received = True
            
            # Update internal motor control modes array
            self.motor_control_modes = list(msg.motor_control_modes)
            
            # Update GUI radio buttons if motors are initialized
            if self.motors_initialized and len(self.motor_control_modes) >= self.num_motors:
                for i in range(self.num_motors):
                    if i in self.motor_control_mode_vars:
                        self.motor_control_mode_vars[i].set(self.motor_control_modes[i])
            
            rospy.loginfo(f"Received motor control modes: {self.motor_control_modes}")
            
        except Exception as e:
            rospy.logerr(f"Motor control modes callback error: {e}")

    def individual_motor_limits_callback(self, msg):
        """Callback function for individual motor limits data"""
        try:
            self.latest_individual_motor_limits = msg
            self.individual_motor_limits_received = True
            
            # Update internal limits arrays
            self.individual_rpm_limits = list(msg.rpm_limits)
            self.individual_duty_cycle_limits = list(msg.duty_cycle_limits)
            
            # Update GUI entry boxes if motors are initialized
            if self.motors_initialized:
                for i in range(min(self.num_motors, len(self.individual_rpm_limits))):
                    if i in self.motor_rpm_limit_entries:
                        self.motor_rpm_limit_entries[i].delete(0, tk.END)
                        self.motor_rpm_limit_entries[i].insert(0, str(int(self.individual_rpm_limits[i])))
                
                for i in range(min(self.num_motors, len(self.individual_duty_cycle_limits))):
                    if i in self.motor_duty_limit_entries:
                        self.motor_duty_limit_entries[i].delete(0, tk.END)
                        self.motor_duty_limit_entries[i].insert(0, str(self.individual_duty_cycle_limits[i]))
            
            rospy.loginfo(f"Received individual motor limits - RPM: {self.individual_rpm_limits}, Duty: {self.individual_duty_cycle_limits}")
            
        except Exception as e:
            rospy.logerr(f"Individual motor limits callback error: {e}")

    def on_motor_control_mode_changed(self, motor_index):
        """Handle motor control mode radio button change"""
        try:
            if motor_index in self.motor_control_mode_vars:
                new_mode = self.motor_control_mode_vars[motor_index].get()
                
                # Update internal state
                # Ensure the array is large enough
                while len(self.motor_control_modes) <= motor_index:
                    self.motor_control_modes.append(0)  # Default to RPM mode
                
                # Update the specific motor control mode
                self.motor_control_modes[motor_index] = new_mode
                
                # Publish the updated motor control modes
                self.publish_motor_control_modes()
                
                # Request to save configuration
                self.request_save_config()
                
                mode_name = "RPM" if new_mode == 0 else "Duty Cycle"
                rospy.loginfo(f"Motor {motor_index + 1} control mode changed to: {mode_name}")
                
        except Exception as e:
            rospy.logerr(f"Motor control mode change error: {e}")

    def update_individual_motor_limits(self, motor_index):
        """Update individual motor limits for a specific motor"""
        try:
            if motor_index not in self.motor_rpm_limit_entries or motor_index not in self.motor_duty_limit_entries:
                rospy.logwarn(f"Limit entries not found for motor {motor_index + 1}")
                return
            
            # Get values from entries
            rpm_limit = float(self.motor_rpm_limit_entries[motor_index].get())
            duty_limit = float(self.motor_duty_limit_entries[motor_index].get())
            
            # Validate values
            if rpm_limit < 0 or rpm_limit > 50000:
                rospy.logerr(f"Invalid RPM limit for motor {motor_index + 1}: {rpm_limit}")
                return
            
            if duty_limit < 0 or duty_limit > 1.0:
                rospy.logerr(f"Invalid duty cycle limit for motor {motor_index + 1}: {duty_limit}")
                return
            
            # Update internal arrays
            while len(self.individual_rpm_limits) <= motor_index:
                self.individual_rpm_limits.append(5000.0)
            while len(self.individual_duty_cycle_limits) <= motor_index:
                self.individual_duty_cycle_limits.append(1.0)
            
            self.individual_rpm_limits[motor_index] = rpm_limit
            self.individual_duty_cycle_limits[motor_index] = duty_limit
            
            # Publish the updated limits
            self.publish_individual_motor_limits()
            
            # Request to save configuration
            self.request_save_config()
            
            rospy.loginfo(f"Updated limits for Motor {motor_index + 1}: RPM={rpm_limit}, Duty={duty_limit}")
            
        except ValueError as e:
            rospy.logerr(f"Invalid limit values for motor {motor_index + 1}: {e}")
        except Exception as e:
            rospy.logerr(f"Update individual motor limits error: {e}")

    def publish_motor_control_modes(self):
        """Publish current motor control modes"""
        try:
            # Create motor control modes message
            modes_msg = MotorControlModes()
            modes_msg.motor_control_modes = self.motor_control_modes
            modes_msg.stamp = rospy.Time.now()
            
            # Publish the settings
            self.set_motor_control_modes_publisher.publish(modes_msg)
            
            rospy.loginfo(f"GUI Published motor control modes: {self.motor_control_modes}")
            
        except Exception as e:
            rospy.logerr(f"Failed to publish motor control modes: {e}")

    def publish_individual_motor_limits(self):
        """Publish current individual motor limits"""
        try:
            # Create individual motor limits message
            limits_msg = IndividualMotorLimits()
            limits_msg.rpm_limits = self.individual_rpm_limits
            limits_msg.duty_cycle_limits = self.individual_duty_cycle_limits
            limits_msg.stamp = rospy.Time.now()
            
            # Publish the settings
            self.set_individual_motor_limits_publisher.publish(limits_msg)
            
            rospy.loginfo(f"GUI Published individual motor limits - RPM: {self.individual_rpm_limits}, Duty: {self.individual_duty_cycle_limits}")
            
        except Exception as e:
            rospy.logerr(f"Failed to publish individual motor limits: {e}")

    def motor_connection_status_callback(self, msg):
        """Callback function for motor connection status data"""
        try:
            self.latest_motor_connection_status = msg
            self.motor_connection_status_received = True
            
            # Update internal connection status arrays
            self.motor_connection_status = list(msg.connection_status)
            self.motor_last_seen = list(msg.last_seen)
            
            # Update GUI if motors are initialized
            if self.motors_initialized:
                self.update_motor_connection_display()
            
            # Log connection status change
            connected_count = sum(self.motor_connection_status)
            rospy.loginfo(f"Motor connection status updated: {connected_count}/{len(self.motor_connection_status)} motors connected")
            
        except Exception as e:
            rospy.logerr(f"Error processing motor connection status update: {e}")
    
    def update_motor_connection_display(self):
        """Update the GUI to reflect current motor connection status"""
        try:
            for motor_index in range(min(len(self.motor_connection_status), self.num_motors)):
                if motor_index in self.motor_labels:
                    status_label = self.motor_labels[motor_index]['status']
                    is_connected = self.motor_connection_status[motor_index]
                    
                    if is_connected:
                        status_label.config(text="CONNECTED", fg='green')
                    else:
                        status_label.config(text="DISCONNECTED", fg='red')
            
            # Update summary count
            if hasattr(self, 'summary_labels') and 'Connected Motors:' in self.summary_labels:
                connected_count = sum(self.motor_connection_status) if self.motor_connection_status else 0
                total_motors = len(self.motor_connection_status) if self.motor_connection_status else self.num_motors
                self.summary_labels['Connected Motors:'].config(text=f"{connected_count}/{total_motors}")
                
        except Exception as e:
            rospy.logerr(f"Error updating motor connection display: {e}")
    
    def motor_targets_callback(self, msg):
        """Callback function for motor targets data"""
        try:
            self.latest_motor_targets = msg
            self.motor_targets_received = True
            
            # Update internal target arrays
            self.motor_target_rpm = list(msg.target_rpm)
            self.motor_target_duty_cycle = list(msg.target_duty_cycle)
            self.controller_inputs = list(msg.controller_inputs)
            
            rospy.logdebug("Motor targets updated")
            
        except Exception as e:
            rospy.logerr(f"Error processing motor targets update: {e}")

    def dhat_rpm_callback(self, msg):
        """Callback function for D-Hat RPM updates"""
        try:
            self.dhat_rpm = msg.data
            rospy.logdebug(f"D-Hat RPM updated to: {self.dhat_rpm}")
            
        except Exception as e:
            rospy.logerr(f"Error processing D-Hat RPM update: {e}")


if __name__ == "__main__":
    try:
        import sys
        
        # Create and run the telemetry GUI
        gui = TelemetryGUI()
        gui.run()
        
    except KeyboardInterrupt:
        rospy.loginfo("Telemetry GUI interrupted by user")
        sys.exit(0)
    except Exception as e:
        rospy.logerr(f"Failed to start telemetry GUI: {e}")
        sys.exit(1)
