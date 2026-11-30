# Goal progress from the onboard goal_relay to the off-board planner,
# published at 1 Hz and on every state change. docs/3dgs_design.md §4.2.

uint8 IDLE=0
uint8 NAVIGATING=1
uint8 ARRIVED=2
uint8 FAILED=3
uint8 TIMED_OUT=4
uint8 ENDED=5

std_msgs/Header header
uint32 goal_id
uint8 state                       # IDLE=0, NAVIGATING=1, ARRIVED=2, FAILED=3, TIMED_OUT=4, ENDED=5
float32 distance_travelled_m      # odometry, for live monitoring only (reported path length is offline)
