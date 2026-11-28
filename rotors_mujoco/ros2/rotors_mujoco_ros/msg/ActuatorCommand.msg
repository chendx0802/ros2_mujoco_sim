std_msgs/Header header

# Arrays follow the corresponding YAML list order. Empty arrays keep their previous targets.
float64[] rotor_speed_rad_s    # rotors
float64[] joint_position_rad  # P_pid
float64[] joint_torque_nm     # T_ctrl
