# Exposure timestamp and ROS optical frame for all observations in this frame.
std_msgs/Header header
hyper2_legged_estimator_interfaces/FeatureObservation[] observations
# Source generations that ended permanently at or before this frame stamp.
# A temporarily absent observation is dropout and must not be inferred as loss.
uint64[] ended_track_ids
