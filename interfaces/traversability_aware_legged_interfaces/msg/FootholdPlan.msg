# Planned touchdown of every foot, published by foothold_planner

std_msgs/Header header      # stamp: when the plan was computed; frame_id: the odom frame of every position and normal
Foothold[4] footholds       # One per leg, in the order FL, FR, RL, RR
string gait_session
uint64 gait_revision
std_msgs/Header terrain_header
