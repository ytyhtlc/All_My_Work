# Published by chassis_can_hw_node at 1 Hz from a non-realtime thread.
Header header
float64 now_mono
float64 window_s
MetricStat[] stats
string[] alerts          # names of metrics whose threshold statistic exceeds the threshold
uint64 samples_dropped   # samples lost because the reader held a ring (control thread never waits)
uint64 loop_overruns
