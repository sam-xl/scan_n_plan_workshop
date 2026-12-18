uint8 REACHABLE_NO_COLLISION=0
uint8 REACHABLE_IN_COLLISION=1
uint8 UNREACHABLE=2
uint8 status
uint32 ik_solutions                # within the joint limits
uint32 collision_free_solutions    # of ik_solutions
string[] colliding_link_pairs      # for the reported solution
float64 closest_contact_distance   # Closest distance to an obstacle in a solution. Below 0 is penetration
float64[] best_joint_solution      # order follows CheckReachability/joint_names. Best is implementation specific
