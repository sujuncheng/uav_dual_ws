# Readiness is a revocable condition, never a latched arrival event.
std_msgs/Header header
# The last Step seen by this pilot, in the leader's clock.
time leader_stamp
string run_id
uint32 step
string stage
string vehicle
string phase
bool ready
string error
time goal_stamp
# Echo the offered arming time while checking local ground readiness in SYNC_OUT/BACK.
time arm_at
geometry_msgs/Point local_position
bool pose_valid
# Compensated local XY. Nominal at CHECK / physical PREPARE, vision-corrected at ACQUIRE_TARGET.
float64[] delivery_xy_m
