# One MuJoCo step, used by the SITL bridge at the IMU publication rate.
# header.frame_id is the ENU world frame. imu.header.frame_id is the body site frame.
std_msgs/Header header
geometry_msgs/Pose pose_world
geometry_msgs/Vector3 linear_velocity_body_m_s
sensor_msgs/Imu imu
float64 sim_time_s
