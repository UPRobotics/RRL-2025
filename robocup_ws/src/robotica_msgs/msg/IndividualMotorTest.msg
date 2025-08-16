# Individual motor test command
# Used to test individual motors with specific RPM or duty cycle values

# Motor index (0-9 for 10 motors)
int32 motor_index

# Control mode: 0 = RPM, 1 = Duty Cycle
int32 control_mode

# Target value (RPM if control_mode=0, duty cycle -1.0 to 1.0 if control_mode=1)
float32 target_value

# Enable/disable the motor (true = start sending commands, false = stop)
bool enable
