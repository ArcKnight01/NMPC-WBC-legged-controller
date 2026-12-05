# Planned touchdown of one foot, published by foothold_planner inside FootholdPlan

geometry_msgs/Point position    # Touchdown point (m), odom frame; z is the foot frame's height: ground height + foot_height_offset
geometry_msgs/Vector3 normal    # Unit terrain surface normal at the touchdown point, odom frame, +z up
bool is_valid                   # True when position and normal came from the elevation map; false when the flat-ground
                                # fallback was used (no map data near the foothold, or a stale map), and then normal = (0, 0, 1)
