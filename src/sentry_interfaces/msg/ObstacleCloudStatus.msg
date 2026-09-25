# Header is the complete raw measurement watermark, not publication time.
std_msgs/Header header
bool healthy
bool degraded
bool complete
uint32 reset_generation
uint32 input_points
uint32 output_points
uint32 missing_trajectory_points
uint32 pending_frames
uint64 dropped_frames
builtin_interfaces/Time interval_start
builtin_interfaces/Time interval_end
builtin_interfaces/Time oldest_measurement
float64 processing_ms
string diagnostic
