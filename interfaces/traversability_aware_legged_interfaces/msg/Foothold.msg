# Planned touchdown of one foot, published by foothold_planner inside FootholdPlan

geometry_msgs/Point position    # Touchdown point (m), odom frame; z is the foot frame's height: ground height + foot_height_offset
geometry_msgs/Vector3 normal    # Unit terrain surface normal at the touchdown point, odom frame, +z up
bool is_valid                   # True when the position came from the elevation map; false when the flat-ground
                                # fallback was used (no map data near the foothold, or a stale map), and then normal = (0, 0, 1)
bool is_unknown                 # True when is_valid is false because the map had no data near the foothold (nothing known to
                                # choose from); false when known terrain was rejected. The position then holds the nominal x, y
bool normal_valid
uint8 NORMAL_UNKNOWN=0
uint8 NORMAL_ELEVATION_GRADIENT=1
uint8 normal_source
bool has_touchdown
float64 touchdown_time
uint64 touchdown_phase_id
float64 swing_apex_height      # m, apex h of the swing to this foothold above the straight line from the planted (lift-off) foothold, at
                              # mid-swing (08.03 alg:locomotion-select-swing-apex-height); 0: not computed (older publisher)
geometry_msgs/Point[] support_region  # Convex support region (Grandia et al., Sec. IV-C), odom frame, m: vertices counter-clockwise about
                                      # normal, on the landing plane. Empty: no region (the MPC's foothold_mode convex_region then has
                                      # no placement constraint for this foot). The foothold planner does not fill it yet.
