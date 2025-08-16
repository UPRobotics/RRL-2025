# Motor target values for all motors
# This message contains the target RPM and duty cycle values for each motor
# as calculated from controller input and applied limits

# Target RPM values for each motor (10 motors)
float32[] target_rpm

# Target duty cycle values for each motor (10 motors, range -1.0 to 1.0)
float32[] target_duty_cycle

# Controller input descriptions that generated these targets (for reference)
string[] controller_inputs

# Timestamp
std_msgs/Header header
