# Spatial anchor is visible torso surface, not a reconstructed body centre.
int64 track_id
float64 confidence
bool position_valid
string reason
geometry_msgs/Point position
float64[9] position_covariance
bool velocity_valid
# Velocity expressed in odom axes, not relative ego-motion-contaminated speed.
geometry_msgs/Vector3 velocity_odom
float64[4] velocity_covariance_xy
uint32 history_samples
float64 depth_m
float64 depth_mad_m
float64 valid_depth_fraction
float64 foreground_fraction
string anchor
