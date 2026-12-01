# Goal progress, designed for a goal_relay between an off-board planner and Nav2.
# NOT USED since 2026-11-30: the planner (gs_explore explorer_node) runs onboard and
# calls Nav2 itself (docs/3dgs_design.md §4.2). Kept for a possible later split.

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
