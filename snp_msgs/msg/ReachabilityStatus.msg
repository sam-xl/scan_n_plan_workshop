# ReachabilityStatus.msg
uint8 REACHABLE_NO_COLLISION=0
uint8 REACHABLE_IN_COLLISION=1
uint8 UNREACHABLE=2
uint8 status
uint32 ik_solutions                # total found across all tool-axis samples
uint32 collision_free_solutions    # across all tool-axis samples" to match ik_solutions
string[] colliding_link_pairs      # for the reported solution
float64 min_contact_distance       # below 0 is penetration
float64[] best_joint_solution      # order follows CheckReachability/joint_names
