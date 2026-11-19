# Target joint position in radians, in arm joint order, unwrapped.
float64[] position
# Execution time of this target, seconds. <= 0 uses the servoj_dt parameter.
# Each positive finite field overrides its driver default independently.
float64 dt
# Smoothing horizon, seconds. <= 0 uses the servoj_lookahead_time parameter.
float64 lookahead_time
# Tracking gain. 300 makes the filter time constant equal lookahead_time.
# <= 0 uses the servoj_gain parameter.
float64 gain
