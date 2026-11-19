# Cartesian target in base_frame (meters and quaternion). Empty frame_id uses base_frame.
std_msgs/Header header
geometry_msgs/Pose pose
# Positive finite fields override their matching servol_* default independently.
float64 dt
float64 lookahead_time
float64 gain
