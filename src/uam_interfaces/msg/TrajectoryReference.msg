# header.stamp is the desired evaluation time; frame_id is odom.
std_msgs/Header header
uint64 sequence_id
uint32 frame_epoch
float64 trajectory_time_s
builtin_interfaces/Time valid_until
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
geometry_msgs/Vector3 acceleration
float64 yaw
float64 yaw_rate
# identity and completion refer to the reference, not measured aircraft settling
string segment_id
string trajectory_type
float64 duration_s
bool segment_complete

# identifies the feedback owner; px4_tracking does not run external PD
string tracking_mode
