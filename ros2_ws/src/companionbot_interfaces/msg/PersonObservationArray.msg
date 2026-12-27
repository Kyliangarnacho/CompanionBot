# Acquisition observations only. V1 social layer is a shadow consumer until
# separately qualified; no motion authority is granted by this message.
std_msgs/Header header
SourceStamp source
uint32 contract_version
bool available
string reason
string velocity_frame_id
float64 source_age_s
float64 synchronization_bound_s
float64 mapping_uncertainty_s
PersonObservation[] observations
