# header.frame_id identifies the world frame. header.stamp is ROS time.
std_msgs/Header header
string child_frame_id

# Pose of the configured body site in the ENU world frame.
geometry_msgs/Pose pose_world
# ZYX Euler angles of pose_world.orientation, in radians. x=roll, y=pitch, z=yaw.
geometry_msgs/Vector3 rpy_world_rad
# Linear velocity of the site origin, expressed along the site axes.
geometry_msgs/Vector3 linear_velocity_body_m_s
float64 sim_time_s  # MuJoCo time at which these values were sampled.
