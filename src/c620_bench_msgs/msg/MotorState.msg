# One motor as seen by chassis_can_hw_node (decoded CAN feedback + last command sent).
string joint_name
uint8 motor_id
bool online                 # fresh feedback within feedback_timeout_ms
float64 feedback_age_ms     # monotonic age of last valid feedback frame; -1 if never received
uint32 feedback_frames      # valid feedback frames received for this motor

# raw feedback fields (C620 default layout)
uint16 angle_raw            # 0..8191 rotor encoder counts
int16 rotor_rpm
int16 current_raw           # -16384..16384 <-> -20..20 A (default scale)
uint8 temperature           # degC

# converted joint state (output shaft, after direction sign and gear ratio)
float64 position            # rad, multi-turn
float64 velocity            # rad/s
float64 current_a           # A

# command path
float64 effort_command      # N*m requested by controller
int16 command_raw           # value actually written into the 0x200 frame (after safety gate)
bool command_saturated

# motion-plausibility monitor (safety profile), durations the condition has held continuously
string policy_state         # "", REVERSE_SUSPECT, NO_RESPONSE, STALL
float32 reverse_ms
float32 no_response_ms
float32 stall_ms
