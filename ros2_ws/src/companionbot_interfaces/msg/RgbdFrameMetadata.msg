# Version 1: sidecar for standard images; headers preserve acquisition ROS times.
std_msgs/Header header
std_msgs/Header depth_header
uint32 contract_version
SourceStamp color_source
SourceStamp depth_source
string ros_time_mapping_id
float64 mapping_uncertainty_s
float64 synchronization_bound_s
bool depth_aligned_to_color
bool valid
string reason
# Ideal rendering is a virtual sensor, never a hardware accuracy claim.
string sensor_model
