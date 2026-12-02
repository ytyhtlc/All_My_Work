# /bench/incident_recorder/status at 1 Hz.
Header header
float64 now_mono
bool buffering
float64 pre_window_s
float64 post_window_s
float64 sample_rate_hz
uint32 can_frames_buffered
uint32 ros_samples_buffered
float64 buffer_mb_estimate
float64 max_memory_mb
float64 rss_mb
bool memory_capped        # oldest samples were dropped to stay under max_memory_mb
bool capturing            # an incident is collecting its post-trigger window
string open_incident
uint32 incidents_written
uint32 incidents_dropped  # not written because max_incidents/max_disk_mb was reached
uint32 triggers_merged
string last_incident_dir
string output_root
string last_error
