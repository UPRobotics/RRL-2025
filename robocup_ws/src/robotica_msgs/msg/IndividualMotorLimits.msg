# Individual Motor Limits Message
# Contains RPM and duty cycle limits for each motor individually

# Arrays of limits for each motor (indexed by motor number - 1)
# For example, index 0 = Motor 1, index 1 = Motor 2, etc.

# RPM limits for each motor
float32[] rpm_limits

# Duty cycle limits for each motor (range 0.0 to 1.0)
float32[] duty_cycle_limits

# Timestamp
time stamp
