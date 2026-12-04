# Rigid-body state of a 12-joint quadruped (Unitree Go2), packed as one vector.
#
# Placeholder layout, which follows legged_control's rbdState
# (legged_estimation/StateEstimateBase): 2 * (6 + 12) = 36 entries.
#   [0:3]    base orientation, ZYX Euler angles (yaw, pitch, roll) [rad]
#   [3:6]    base position in the world frame [m]
#   [6:18]   joint positions [rad]
#   [18:21]  base angular velocity in the world frame [rad/s]
#   [21:24]  base linear velocity in the world frame [m/s]
#   [24:36]  joint velocities [rad/s]

float64[36] state
