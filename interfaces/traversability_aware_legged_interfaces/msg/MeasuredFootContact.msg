# Thresholded force sample, indexed FL, FR, RL, RR. Header belongs to the force sensor.
std_msgs/Header header
uint8 foot_index
bool in_contact
float64 touchdown_time  # ROS seconds; zero until a continuous swing-to-stance edge has been observed
