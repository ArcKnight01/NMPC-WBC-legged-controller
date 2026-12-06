# One planned foothold of one leg, from locomotion_reference's foothold_planner

geometry_msgs/Point   position    # m, touchdown target of the foot frame (the centre of the 0.02 m foot sphere), in header.frame_id of the plan
geometry_msgs/Vector3 normal      # unit terrain surface normal at the foothold, same frame; ( 0, 0, 1 ) when is_valid is false
bool                  is_valid    # true when the foothold came from the terrain map; false when the flat-ground fallback was used
