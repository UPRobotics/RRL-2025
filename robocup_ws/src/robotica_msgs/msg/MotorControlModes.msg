# Motor Control Modes Message
# Contains the control mode (RPM or duty cycle) for each motor

# Control mode constants
uint8 RPM_MODE = 0
uint8 DUTY_CYCLE_MODE = 1

# Array of control modes for each motor (0 = RPM, 1 = duty cycle)
uint8[] motor_control_modes

# Timestamp
time stamp
