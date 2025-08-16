#!/usr/bin/env python3

import rospy
import tkinter as tk
from tkinter import ttk, messagebox, simpledialog
import json
import threading
import time
import sys
import os
from std_msgs.msg import String

# Try to import robotica_msgs, if it fails, provide helpful error message
try:
    from robotica_msgs.msg import MotorNames, MotorInversion, MotorControlModes, IndividualMotorLimits, RobotStatus, IndividualMotorTest
except ImportError as e:
    print("Error: Cannot import robotica_msgs. Make sure you have:")
    print("1. Compiled the workspace: cd /home/robotica/robocup_ws && catkin_make")
    print("2. Sourced the workspace: source /home/robotica/robocup_ws/devel/setup.bash")
    print("3. Or run from ROS environment with: rosrun configuration configuration_gui.py")
    print(f"Import error details: {e}")
    sys.exit(1)

class ConfigurationGUI:
    def __init__(self):
        self.root = tk.Tk()
        self.root.title("Robot Configuration - Remote Control")
        self.root.geometry("1200x800")
        
        # Initialize ROS
        rospy.init_node('configuration_gui', anonymous=True)
        
        # Configuration data
        self.config_data = {
            "global_settings": {
                "mobility_max_rpm": 5000.0,
                "flipper_max_rpm": 5000.0,
                "control_mode": 0,
                "selected_flipper": 0
            },
            "motors": []
        }
        
        # Motor data from robot
        self.motor_names = []
        self.motor_inversions = []
        self.motor_control_modes = []
        self.motor_limits = []
        self.robot_status = None
        
        # Data received flags
        self.data_received = {
            'names': False,
            'inversions': False,
            'control_modes': False,
            'limits': False,
            'status': False
        }
        
        # Timestamp tracking for data updates
        self.data_timestamps = {
            'names': "Never",
            'inversions': "Never", 
            'control_modes': "Never",
            'limits': "Never",
            'status': "Never"
        }
        
        # Flag to prevent auto-refresh when user is editing
        self.user_editing = False
        self.data_loaded_once = False
        
        # Publishers
        self.config_update_publisher = rospy.Publisher('config_update', String, queue_size=1)
        self.restart_motors_publisher = rospy.Publisher('restart_motors', String, queue_size=1)
        self.motor_test_publisher = rospy.Publisher('individual_motor_test', IndividualMotorTest, queue_size=1)
        
        # Subscribers
        rospy.Subscriber('motor_names', MotorNames, self.motor_names_callback)
        rospy.Subscriber('motor_inversion', MotorInversion, self.motor_inversion_callback)
        rospy.Subscriber('motor_control_modes', MotorControlModes, self.motor_control_modes_callback)
        rospy.Subscriber('individual_motor_limits', IndividualMotorLimits, self.motor_limits_callback)
        rospy.Subscriber('robot_status', RobotStatus, self.robot_status_callback)
        
        self.setup_gui()
        self.start_ros_spinner()
        
    def setup_gui(self):
        """Setup the main GUI layout"""
        # Main frame
        main_frame = ttk.Frame(self.root, padding="10")
        main_frame.grid(row=0, column=0, sticky=(tk.W, tk.E, tk.N, tk.S))
        
        # Configure grid weights
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)
        main_frame.columnconfigure(1, weight=1)
        main_frame.rowconfigure(3, weight=1)
        
        # Title
        title_label = ttk.Label(main_frame, text="Robot Motor Configuration", 
                               font=('Arial', 16, 'bold'))
        title_label.grid(row=0, column=0, columnspan=3, pady=(0, 20))
        
        # Connection status
        self.connection_frame = ttk.LabelFrame(main_frame, text="Connection Status", padding="5")
        self.connection_frame.grid(row=1, column=0, columnspan=3, sticky=(tk.W, tk.E), pady=(0, 10))
        
        self.status_label = ttk.Label(self.connection_frame, text="Connecting to robot...", 
                                     foreground="orange")
        self.status_label.grid(row=0, column=0, sticky=tk.W)
        
        self.refresh_button = ttk.Button(self.connection_frame, text="Refresh Data", 
                                        command=self.refresh_data)
        self.refresh_button.grid(row=0, column=1, padx=(20, 0))
        
        # Data timestamps frame
        self.timestamps_frame = ttk.LabelFrame(main_frame, text="Data Update Timestamps", padding="5")
        self.timestamps_frame.grid(row=1, column=0, columnspan=3, sticky=(tk.W, tk.E), pady=(10, 10))
        
        # Create timestamp labels
        self.timestamp_labels = {}
        timestamp_items = [
            ('Motor Names:', 'names'),
            ('Motor Inversions:', 'inversions'), 
            ('Control Modes:', 'control_modes'),
            ('Motor Limits:', 'limits'),
            ('Robot Status:', 'status')
        ]
        
        for i, (label_text, key) in enumerate(timestamp_items):
            row = i // 3
            col = (i % 3) * 2
            
            ttk.Label(self.timestamps_frame, text=label_text).grid(row=row, column=col, sticky=tk.W, padx=(0, 5))
            self.timestamp_labels[key] = ttk.Label(self.timestamps_frame, text="Never", foreground="gray")
            self.timestamp_labels[key].grid(row=row, column=col+1, sticky=tk.W, padx=(0, 20))
        
        # Global settings frame
        self.setup_global_settings_frame(main_frame)
        
        # Motors configuration frame
        self.setup_motors_frame(main_frame)
        
        # Motor testing frame
        self.setup_motor_testing_frame(main_frame)
        
        # Control buttons
        self.setup_control_buttons(main_frame)
        
        # Start periodic update check
        self.check_connection_status()
        
    def setup_global_settings_frame(self, parent):
        """Setup global settings configuration"""
        global_frame = ttk.LabelFrame(parent, text="Global Settings", padding="10")
        global_frame.grid(row=3, column=0, sticky=(tk.W, tk.E, tk.N, tk.S), padx=(0, 10))
        
        # Mobility Max RPM
        ttk.Label(global_frame, text="Mobility Max RPM:").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.mobility_max_rpm = tk.StringVar(value="5000.0")
        ttk.Entry(global_frame, textvariable=self.mobility_max_rpm, width=10).grid(row=0, column=1, sticky=tk.W, padx=(10, 0))
        
        # Flipper Max RPM
        ttk.Label(global_frame, text="Flipper Max RPM:").grid(row=1, column=0, sticky=tk.W, pady=2)
        self.flipper_max_rpm = tk.StringVar(value="5000.0")
        ttk.Entry(global_frame, textvariable=self.flipper_max_rpm, width=10).grid(row=1, column=1, sticky=tk.W, padx=(10, 0))
        
        # Control Mode
        ttk.Label(global_frame, text="Control Mode:").grid(row=2, column=0, sticky=tk.W, pady=2)
        self.control_mode = tk.StringVar(value="0")
        control_mode_combo = ttk.Combobox(global_frame, textvariable=self.control_mode, 
                                         values=["0 - RPM", "1 - Duty Cycle"], state="readonly", width=15)
        control_mode_combo.grid(row=2, column=1, sticky=tk.W, padx=(10, 0))
        
        # Selected Flipper
        ttk.Label(global_frame, text="Selected Flipper:").grid(row=3, column=0, sticky=tk.W, pady=2)
        self.selected_flipper = tk.StringVar(value="0")
        flipper_combo = ttk.Combobox(global_frame, textvariable=self.selected_flipper,
                                    values=["0 - Front", "1 - Rear"], state="readonly", width=15)
        flipper_combo.grid(row=3, column=1, sticky=tk.W, padx=(10, 0))
        
    def setup_motors_frame(self, parent):
        """Setup motors configuration table"""
        motors_frame = ttk.LabelFrame(parent, text="Motor Configuration", padding="10")
        motors_frame.grid(row=3, column=1, columnspan=2, sticky=(tk.W, tk.E, tk.N, tk.S))
        motors_frame.columnconfigure(0, weight=1)
        motors_frame.rowconfigure(0, weight=1)
        
        # Create treeview for motors table
        columns = ('Motor', 'Name', 'Serial Port', 'Inverted', 'Control Mode', 'RPM Limit', 'Duty Limit')
        self.motors_tree = ttk.Treeview(motors_frame, columns=columns, show='headings', height=12)
        
        # Configure column headings and widths
        for col in columns:
            self.motors_tree.heading(col, text=col)
            if col == 'Motor':
                self.motors_tree.column(col, width=60, anchor=tk.CENTER)
            elif col == 'Name':
                self.motors_tree.column(col, width=120)
            elif col == 'Serial Port':
                self.motors_tree.column(col, width=100)
            elif col == 'Inverted':
                self.motors_tree.column(col, width=80, anchor=tk.CENTER)
            elif col == 'Control Mode':
                self.motors_tree.column(col, width=100, anchor=tk.CENTER)
            elif col in ['RPM Limit', 'Duty Limit']:
                self.motors_tree.column(col, width=90, anchor=tk.CENTER)
        
        # Add scrollbar
        scrollbar = ttk.Scrollbar(motors_frame, orient=tk.VERTICAL, command=self.motors_tree.yview)
        self.motors_tree.configure(yscrollcommand=scrollbar.set)
        
        # Grid treeview and scrollbar
        self.motors_tree.grid(row=0, column=0, sticky=(tk.W, tk.E, tk.N, tk.S))
        scrollbar.grid(row=0, column=1, sticky=(tk.N, tk.S))
        
        # Bind double-click to edit motor
        self.motors_tree.bind('<Double-1>', self.edit_motor)
        
    def setup_control_buttons(self, parent):
        """Setup control buttons"""
        button_frame = ttk.Frame(parent)
        button_frame.grid(row=5, column=0, columnspan=3, pady=(20, 0))
        
        ttk.Button(button_frame, text="Add Motor", command=self.add_motor).pack(side=tk.LEFT, padx=(0, 10))
        ttk.Button(button_frame, text="Edit Motor", command=self.edit_selected_motor).pack(side=tk.LEFT, padx=(0, 10))
        ttk.Button(button_frame, text="Delete Motor", command=self.delete_motor).pack(side=tk.LEFT, padx=(0, 10))
        self.save_button = ttk.Button(button_frame, text="Save Configuration", command=self.save_configuration)
        self.save_button.pack(side=tk.LEFT, padx=(20, 10))
        ttk.Button(button_frame, text="Load from Robot", command=self.load_from_robot).pack(side=tk.LEFT, padx=(0, 10))
        
    def setup_motor_testing_frame(self, parent):
        """Setup motor testing controls"""
        testing_frame = ttk.LabelFrame(parent, text="Motor Testing", padding="10")
        testing_frame.grid(row=4, column=0, columnspan=3, sticky=(tk.W, tk.E), pady=(20, 0))
        
        # Selected motor
        ttk.Label(testing_frame, text="Test Motor:").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.test_motor_var = tk.StringVar(value="0")
        self.test_motor_combo = ttk.Combobox(testing_frame, textvariable=self.test_motor_var, 
                                            values=[f"{i} - Motor {i+1}" for i in range(10)], 
                                            state="readonly", width=15)
        self.test_motor_combo.grid(row=0, column=1, sticky=tk.W, padx=(10, 20))
        
        # Control mode
        ttk.Label(testing_frame, text="Control Mode:").grid(row=0, column=2, sticky=tk.W, pady=2)
        self.test_mode_var = tk.StringVar(value="0")
        test_mode_combo = ttk.Combobox(testing_frame, textvariable=self.test_mode_var,
                                      values=["0 - RPM", "1 - Duty Cycle"], state="readonly", width=15)
        test_mode_combo.grid(row=0, column=3, sticky=tk.W, padx=(10, 20))
        
        # Value input
        ttk.Label(testing_frame, text="Value:").grid(row=1, column=0, sticky=tk.W, pady=2)
        self.test_value_var = tk.StringVar(value="0.0")
        self.test_value_entry = ttk.Entry(testing_frame, textvariable=self.test_value_var, width=15)
        self.test_value_entry.grid(row=1, column=1, sticky=tk.W, padx=(10, 20))
        
        # Start/Stop button
        self.test_active = False
        self.test_button = ttk.Button(testing_frame, text="Start Test", command=self.toggle_motor_test)
        self.test_button.grid(row=1, column=2, padx=(10, 0))
        
        # Stop all button
        ttk.Button(testing_frame, text="Stop All Tests", command=self.stop_all_motor_tests).grid(row=1, column=3, padx=(10, 0))
        
    def start_ros_spinner(self):
        """Start ROS message processing in a separate thread"""
        def ros_spin():
            while not rospy.is_shutdown():
                try:
                    rospy.sleep(0.1)
                except:
                    break
        
        self.ros_thread = threading.Thread(target=ros_spin, daemon=True)
        self.ros_thread.start()
        
    def check_connection_status(self):
        """Periodically check connection status"""
        connected_count = sum(self.data_received.values())
        total_expected = len(self.data_received)
        
        if connected_count == total_expected and connected_count > 0:
            self.status_label.config(text="Connected to robot ✓", foreground="green")
            # Only load data once initially, not continuously
            if not self.data_loaded_once:
                self.load_robot_data_to_gui()
                self.data_loaded_once = True
        elif connected_count > 0:
            self.status_label.config(text=f"Partial connection ({connected_count}/{total_expected})", 
                                   foreground="orange")
        else:
            self.status_label.config(text="Not connected to robot ✗", foreground="red")
            # Update timestamp labels to show disconnected state (only if GUI is initialized)
            if hasattr(self, 'timestamp_labels'):
                for key in self.timestamp_labels:
                    if not self.data_received.get(key, False) and self.data_timestamps[key] != "Never":
                        self.timestamp_labels[key].config(foreground="red")
        
        # Schedule next check
        self.root.after(2000, self.check_connection_status)
        
    def motor_names_callback(self, msg):
        """Handle motor names message"""
        self.motor_names = msg.motor_names
        self.data_received['names'] = True
        self.data_timestamps['names'] = time.strftime("%H:%M:%S", time.localtime())
        self.update_timestamp_display('names')
        
    def motor_inversion_callback(self, msg):
        """Handle motor inversion message"""
        self.motor_inversions = msg.motor_inversions
        self.data_received['inversions'] = True
        self.data_timestamps['inversions'] = time.strftime("%H:%M:%S", time.localtime())
        self.update_timestamp_display('inversions')
        
    def motor_control_modes_callback(self, msg):
        """Handle motor control modes message"""
        self.motor_control_modes = msg.motor_control_modes
        self.data_received['control_modes'] = True
        self.data_timestamps['control_modes'] = time.strftime("%H:%M:%S", time.localtime())
        self.update_timestamp_display('control_modes')
        
    def motor_limits_callback(self, msg):
        """Handle motor limits message"""
        self.motor_limits = list(zip(msg.rpm_limits, msg.duty_cycle_limits))
        self.data_received['limits'] = True
        self.data_timestamps['limits'] = time.strftime("%H:%M:%S", time.localtime())
        self.update_timestamp_display('limits')
        
    def robot_status_callback(self, msg):
        """Handle robot status message"""
        self.robot_status = msg
        self.data_received['status'] = True
        self.data_timestamps['status'] = time.strftime("%H:%M:%S", time.localtime())
        self.update_timestamp_display('status')
        
        # Update global settings from robot status if GUI is initialized
        # Note: mobility_max_rpm and flipper_max_rpm are not in RobotStatus message
        # Only update the fields that exist
        if hasattr(self, 'control_mode') and hasattr(self, 'selected_flipper'):
            self.control_mode.set(str(msg.control_mode))
            self.selected_flipper.set(str(msg.selected_flipper))
        
    def load_robot_data_to_gui(self):
        """Load robot data into the GUI table"""
        if not all(self.data_received.values()):
            return
            
        # Clear existing items
        for item in self.motors_tree.get_children():
            self.motors_tree.delete(item)
            
        # Add motor data
        for i in range(len(self.motor_names)):
            motor_num = i + 1
            name = self.motor_names[i] if i < len(self.motor_names) else f"Motor {motor_num}"
            inverted = "Yes" if (i < len(self.motor_inversions) and self.motor_inversions[i]) else "No"
            control_mode = "Duty" if (i < len(self.motor_control_modes) and self.motor_control_modes[i] == 1) else "RPM"
            
            if i < len(self.motor_limits):
                rpm_limit = f"{self.motor_limits[i][0]:.1f}"
                duty_limit = f"{self.motor_limits[i][1]:.3f}"
            else:
                rpm_limit = "5000.0"
                duty_limit = "0.8"
                
            # For now, we'll use placeholder serial ports since they're not published
            serial_port = f"/dev/ttyACM{i}"
            
            self.motors_tree.insert('', 'end', values=(
                motor_num, name, serial_port, inverted, control_mode, rpm_limit, duty_limit
            ))
            
        # Mark data as clean since it was just loaded from robot
        self.mark_data_saved()
    
    def update_timestamp_display(self, data_type):
        """Update timestamp display for specific data type"""
        # Safety check - only update if GUI is fully initialized
        if hasattr(self, 'timestamp_labels') and data_type in self.timestamp_labels:
            timestamp = self.data_timestamps[data_type]
            self.timestamp_labels[data_type].config(text=timestamp, foreground="green")
            
    def refresh_data(self):
        """Request fresh data from robot"""
        self.data_received = {key: False for key in self.data_received}
        self.data_loaded_once = False  # Allow reloading
        self.status_label.config(text="Refreshing data...", foreground="orange")
        
        # Reset timestamps to "Refreshing..." (only if GUI is initialized)
        for key in self.data_timestamps:
            self.data_timestamps[key] = "Refreshing..."
            if hasattr(self, 'timestamp_labels') and key in self.timestamp_labels:
                self.timestamp_labels[key].config(text="Refreshing...", foreground="orange")
        
        # Trigger robot to republish configuration data
        try:
            refresh_msg = String()
            refresh_msg.data = "refresh"
            self.config_update_publisher.publish(refresh_msg)
            rospy.loginfo("Sent refresh request to robot")
        except Exception as e:
            rospy.logwarn(f"Failed to send refresh request: {e}")
        
    def add_motor(self):
        """Add a new motor configuration"""
        self.edit_motor_dialog()
        
    def edit_selected_motor(self):
        """Edit the selected motor"""
        selection = self.motors_tree.selection()
        if not selection:
            messagebox.showwarning("No Selection", "Please select a motor to edit.")
            return
        self.edit_motor()
        
    def edit_motor(self, event=None):
        """Edit motor configuration dialog"""
        selection = self.motors_tree.selection()
        if selection:
            item = selection[0]
            values = self.motors_tree.item(item, 'values')
            # Store the motor number instead of the item ID
            motor_number = values[0] if values else None
            self.edit_motor_dialog(values, motor_number)
        else:
            self.edit_motor_dialog()
            
    def edit_motor_dialog(self, current_values=None, motor_number=None):
        """Show motor edit dialog"""
        dialog = tk.Toplevel(self.root)
        dialog.title("Motor Configuration")
        dialog.geometry("400x300")
        dialog.transient(self.root)
        
        # Center the dialog
        dialog.geometry("+%d+%d" % (
            self.root.winfo_rootx() + 50,
            self.root.winfo_rooty() + 50
        ))
        
        # Make sure the dialog is updated and visible before grabbing focus
        dialog.update_idletasks()
        dialog.deiconify()
        try:
            dialog.grab_set()
        except tk.TclError:
            # If grab_set fails, continue without modal behavior
            pass
        
        # Variables
        motor_num = tk.StringVar(value=current_values[0] if current_values else "")
        name = tk.StringVar(value=current_values[1] if current_values else "")
        serial_port = tk.StringVar(value=current_values[2] if current_values else "/dev/ttyACM0")
        inverted = tk.BooleanVar(value=current_values[3] == "Yes" if current_values else False)
        control_mode = tk.StringVar(value="1" if current_values and current_values[4] == "Duty" else "0")
        rpm_limit = tk.StringVar(value=current_values[5] if current_values else "5000.0")
        duty_limit = tk.StringVar(value=current_values[6] if current_values else "0.8")
        
        # Create form
        ttk.Label(dialog, text="Motor Number:").grid(row=0, column=0, sticky=tk.W, padx=10, pady=5)
        ttk.Entry(dialog, textvariable=motor_num, width=20).grid(row=0, column=1, padx=10, pady=5)
        
        ttk.Label(dialog, text="Name:").grid(row=1, column=0, sticky=tk.W, padx=10, pady=5)
        ttk.Entry(dialog, textvariable=name, width=20).grid(row=1, column=1, padx=10, pady=5)
        
        ttk.Label(dialog, text="Serial Port:").grid(row=2, column=0, sticky=tk.W, padx=10, pady=5)
        ttk.Entry(dialog, textvariable=serial_port, width=20).grid(row=2, column=1, padx=10, pady=5)
        
        ttk.Label(dialog, text="Inverted:").grid(row=3, column=0, sticky=tk.W, padx=10, pady=5)
        ttk.Checkbutton(dialog, variable=inverted).grid(row=3, column=1, sticky=tk.W, padx=10, pady=5)
        
        ttk.Label(dialog, text="Control Mode:").grid(row=4, column=0, sticky=tk.W, padx=10, pady=5)
        control_combo = ttk.Combobox(dialog, textvariable=control_mode, 
                                   values=["0", "1"], state="readonly", width=18)
        control_combo.grid(row=4, column=1, padx=10, pady=5)
        
        ttk.Label(dialog, text="RPM Limit:").grid(row=5, column=0, sticky=tk.W, padx=10, pady=5)
        ttk.Entry(dialog, textvariable=rpm_limit, width=20).grid(row=5, column=1, padx=10, pady=5)
        
        ttk.Label(dialog, text="Duty Cycle Limit:").grid(row=6, column=0, sticky=tk.W, padx=10, pady=5)
        ttk.Entry(dialog, textvariable=duty_limit, width=20).grid(row=6, column=1, padx=10, pady=5)
        
        # Buttons
        button_frame = ttk.Frame(dialog)
        button_frame.grid(row=7, column=0, columnspan=2, pady=20)
        
        def save_motor():
            try:
                motor_values = (
                    motor_num.get(),
                    name.get(),
                    serial_port.get(),
                    "Yes" if inverted.get() else "No",
                    "Duty" if control_mode.get() == "1" else "RPM",
                    f"{float(rpm_limit.get()):.1f}",
                    f"{float(duty_limit.get()):.3f}"
                )
                
                if current_values and motor_number:
                    # Update existing motor - find the item by motor number
                    for item in self.motors_tree.get_children():
                        item_values = self.motors_tree.item(item, 'values')
                        if item_values and item_values[0] == motor_number:
                            self.motors_tree.item(item, values=motor_values)
                            break
                else:
                    # Add new motor
                    self.motors_tree.insert('', 'end', values=motor_values)
                
                # Mark that changes have been made
                self.mark_data_changed()
                
                dialog.destroy()
            except ValueError as e:
                messagebox.showerror("Invalid Input", f"Please check your input values: {e}")
        
        ttk.Button(button_frame, text="Save", command=save_motor).pack(side=tk.LEFT, padx=5)
        ttk.Button(button_frame, text="Cancel", command=dialog.destroy).pack(side=tk.LEFT, padx=5)
        
    def delete_motor(self):
        """Delete selected motor"""
        selection = self.motors_tree.selection()
        if not selection:
            messagebox.showwarning("No Selection", "Please select a motor to delete.")
            return
        
        if messagebox.askyesno("Confirm Delete", "Are you sure you want to delete this motor?"):
            self.motors_tree.delete(selection[0])
            self.mark_data_changed()
            
    def save_configuration(self):
        """Save configuration and send to robot"""
        try:
            # Build configuration data
            config_data = {
                "global_settings": {
                    "mobility_max_rpm": float(self.mobility_max_rpm.get()),
                    "flipper_max_rpm": float(self.flipper_max_rpm.get()),
                    "control_mode": int(self.control_mode.get().split()[0]),
                    "selected_flipper": int(self.selected_flipper.get().split()[0])
                },
                "motors": []
            }
            
            # Get motor data from tree
            for item in self.motors_tree.get_children():
                values = self.motors_tree.item(item, 'values')
                motor_config = {
                    "name": values[1],
                    "serial_port": values[2],
                    "inverted": values[3] == "Yes",
                    "control_mode": 1 if values[4] == "Duty" else 0,
                    "rpm_limit": float(values[5]),
                    "duty_cycle_limit": float(values[6])
                }
                config_data["motors"].append(motor_config)
            
            # Send configuration to robot
            config_json = json.dumps(config_data, indent=2)
            self.config_update_publisher.publish(String(data=config_json))
            
            # Ask if motors should be restarted
            if messagebox.askyesno("Restart Motors", 
                                 "Configuration sent successfully!\n\n"
                                 "Do you want to restart the motors to apply the new configuration?\n"
                                 "(Required if serial ports changed)"):
                self.restart_motors_publisher.publish(String(data="restart"))
            
            messagebox.showinfo("Success", "Configuration saved and sent to robot!")
            self.mark_data_saved()
            self.mark_data_saved()  # Mark data as saved
            
        except ValueError as e:
            messagebox.showerror("Invalid Input", f"Please check your input values: {e}")
        except Exception as e:
            messagebox.showerror("Error", f"Failed to save configuration: {e}")
            
    def load_from_robot(self):
        """Load current configuration from robot"""
        self.data_loaded_once = False  # Allow reloading
        self.refresh_data()
        messagebox.showinfo("Loading", "Requesting current configuration from robot...")
        
    def mark_data_changed(self):
        """Mark that the user has made changes"""
        self.user_editing = True
        self.save_button.config(text="Save Configuration *")
        
    def mark_data_saved(self):
        """Mark that the data has been saved"""
        self.user_editing = False
        self.save_button.config(text="Save Configuration")
        
    def toggle_motor_test(self):
        """Toggle motor testing on/off for selected motor"""
        try:
            motor_index = int(self.test_motor_var.get().split()[0])
            control_mode = int(self.test_mode_var.get().split()[0])
            test_value = float(self.test_value_var.get())
            
            self.test_active = not self.test_active
            
            # Create and send motor test message
            msg = IndividualMotorTest()
            msg.motor_index = motor_index
            msg.control_mode = control_mode
            # Send test_value when starting, 0.0 when stopping
            msg.target_value = test_value if self.test_active else 0.0
            msg.enable = self.test_active
            
            self.motor_test_publisher.publish(msg)
            
            # Update button text
            if self.test_active:
                self.test_button.config(text="Stop Test")
                mode_name = "RPM" if control_mode == 0 else "Duty Cycle"
                rospy.loginfo(f"Started testing Motor {motor_index + 1} - {mode_name}: {test_value}")
            else:
                self.test_button.config(text="Start Test")
                rospy.loginfo(f"Stopped testing Motor {motor_index + 1} - sending 0.0 to stop motor")
                
        except ValueError as e:
            messagebox.showerror("Invalid Input", f"Please check your input values: {e}")
        except Exception as e:
            messagebox.showerror("Error", f"Failed to send motor test command: {e}")
    
    def stop_all_motor_tests(self):
        """Stop all motor tests"""
        try:
            for motor_index in range(10):
                msg = IndividualMotorTest()
                msg.motor_index = motor_index
                msg.control_mode = 0  # Doesn't matter when disabling
                msg.target_value = 0.0
                msg.enable = False
                self.motor_test_publisher.publish(msg)
            
            # Reset GUI state
            self.test_active = False
            self.test_button.config(text="Start Test")
            rospy.loginfo("Stopped all motor tests")
            
        except Exception as e:
            messagebox.showerror("Error", f"Failed to stop motor tests: {e}")
        
    def run(self):
        """Start the GUI"""
        try:
            self.root.mainloop()
        except KeyboardInterrupt:
            pass
        finally:
            rospy.signal_shutdown("GUI closed")

def main():
    try:
        gui = ConfigurationGUI()
        gui.run()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        print(f"Error starting configuration GUI: {e}")

if __name__ == "__main__":
    main()
