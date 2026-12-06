# Planned footholds of the four legs, from locomotion_reference's foothold_planner

std_msgs/Header header     # stamp: when the plan was computed; frame_id: the odometry frame (odom, the world frame W)
Foothold[4]     footholds  # next touchdown of each leg, order FL, FR, RL, RR (one per leg: no touchdown time or phase index yet)
