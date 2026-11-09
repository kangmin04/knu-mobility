# Timestamp of image acquisition START, not the time inference finished.
std_msgs/Header header
# SunFounder API power units, NOT m/s. Zero means stop.
float32 motor_power
# Degrees passed to set_dir_servo_angle, NOT radians or measured wheel angle.
float32 steering_angle_deg
bool lane_valid
