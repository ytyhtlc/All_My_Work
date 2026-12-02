# Ground truth inside virtual_c620_node (never fed into RobotHW; for comparison only).
uint8 motor_id
bool feedback_enabled
int16 command_raw_rx         # last command decoded from 0x200 by the virtual side
float64 command_age_ms
float64 current_a
float64 rotor_rpm
float64 output_rad_s         # output shaft speed, C620 positive = positive current direction
float64 wheel_forward_rad_s  # output_rad_s * mount_sign: speed in the wheel's physical "forward" sense
float64 temperature
uint16 angle_raw
string[] faults
