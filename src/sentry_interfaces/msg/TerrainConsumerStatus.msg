# Consumer's measurement identity; header.stamp stays the source watermark.
std_msgs/Header header
string consumer
uint32 reset_generation
# Actual ROS-clock consumption time, separate from the measurement timestamp.
builtin_interfaces/Time consumed_at
builtin_interfaces/Time valid_until
bool usable
uint32 accepted_points
uint32 rejected_points
string diagnostic
