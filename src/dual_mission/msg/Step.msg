# The leader broadcasts the current stage. No stage survives its run.
std_msgs/Header header
string run_id
uint32 step
string stage
# SYNC proposes this arming time. Only ARM authorizes acting at the same time.
time execute_at
string abort_reason
