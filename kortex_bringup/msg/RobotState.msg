string control_mode
bool torque_receiver_enabled
uint32[] fault_bank_a
uint32[] fault_bank_b
uint32[] warning_bank_a
uint32[] warning_bank_b
# Actuator position read from the arm, degrees in [0, 360).
# This is the sensor value. /joint_states is the unwrapped URDF angle in radians.
float64[] position
# Joint velocity in rad/s and torque in N·m.
float64[] velocity
float64[] torque
float64[] temperature_motor
float64[] temperature_core
# Kortex base feedback. Translation is meters. Theta is degrees, as reported by the arm.
float64 tool_pose_x
float64 tool_pose_y
float64 tool_pose_z
float64 tool_pose_theta_x
float64 tool_pose_theta_y
float64 tool_pose_theta_z
uint32 frame_id
float64 cycle_period_ms
float64 cycle_jitter_ms
bool[] at_virtual_limit
