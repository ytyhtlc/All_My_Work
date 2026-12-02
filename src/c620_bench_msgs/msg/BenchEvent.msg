# Discrete operator/safety events (/bench/events from chassis_can_hw_node,
# /bench/dashboard_events from bench_dashboard). Consumed by the incident recorder.
float64 mono       # CLOCK_MONOTONIC seconds
float64 wall       # seconds since epoch (display only)
string source      # chassis_can_hw | dashboard | acceptance | ...
string kind        # reset_request, estop, test_fault, set_profile, ui_action, ...
bool success
string detail
