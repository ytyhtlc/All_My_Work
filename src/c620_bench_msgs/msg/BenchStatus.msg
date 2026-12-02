# Published by chassis_can_hw_node at status_publish_rate_hz.
Header header

string mode                  # SIMULATION or REAL
string can_interface
string state                 # BOOT, WAIT_FEEDBACK, READY, ENABLED, FAULT_LATCHED, ESTOP_LATCHED

uint32 fault_flags           # bitmask, see FAULT_* below (latched faults)
string[] active_faults       # names of latched faults
string[] warnings            # non-latching conditions (COMMAND_TIMEOUT, CONTROLLER_INACTIVE, TRACKING_ERROR, ...)
string last_fault_reason

# CLOCK_MONOTONIC seconds (same clock as std::chrono::steady_clock / time.monotonic()).
float64 now_mono
float64 fault_detect_mono    # when the current latch was detected; 0 if none
float64 zero_cmd_sent_mono   # first all-zero 0x200 frame written after that detection; 0 if none
float64 reset_confirm_remaining_ms

bool interface_up
bool controller_active
bool cmd_fresh
float64 cmd_age_ms

uint64 tx_frames
uint64 tx_errors
uint64 rx_frames
uint64 bad_frames
uint64 unknown_id_frames
float64 tx_rate_hz
float64 rx_rate_hz
string last_tx_frame
string last_rx_frame

float64 loop_rate_hz
float64 loop_jitter_max_ms
uint64 loop_overruns

# safety profile (simulation | commissioning | operational) and the action of each policy
string safety_profile
string policy_actions        # e.g. "reverse=latch no_response=latch stall=latch limit=10000"
bool policy_inhibit          # a kZero policy stop is holding the output at zero
string policy_inhibit_reason
float64 last_cmd_rx_mono     # last /cmd_vel callback in chassis_can_hw_node (any value)

uint32 FAULT_MOTOR_OFFLINE = 1
uint32 FAULT_FEEDBACK_STALE = 2
uint32 FAULT_BUS_OFFLINE = 4
uint32 FAULT_BAD_FRAME = 8
uint32 FAULT_OVERCURRENT = 16
uint32 FAULT_OVERTEMP = 32
uint32 FAULT_ESTOP = 64
uint32 FAULT_TEST = 128
uint32 FAULT_REVERSE_FEEDBACK = 256
uint32 FAULT_NO_RESPONSE = 512
uint32 FAULT_STALL = 1024
