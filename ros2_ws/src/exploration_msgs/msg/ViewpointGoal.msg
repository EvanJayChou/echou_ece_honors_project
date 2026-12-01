# Next-best-view goal, designed for an off-board planner -> onboard goal_relay -> Nav2.
# NOT USED since 2026-11-30: the planner (gs_explore explorer_node) runs onboard, sends
# NavigateToPose itself and logs decisions as JSON on /gs_explore/cycle
# (docs/3dgs_design.md §4.2). Kept for a possible later split.

std_msgs/Header header            # stamp = publish time; frame_id = "map" (slam_toolbox frame Nav2 uses)
uint32 goal_id                    # increments per goal
uint32 cycle                      # planning cycle index
geometry_msgs/Pose pose           # planar goal; z, roll, pitch ignored by Nav2
float32 score                     # MI of the chosen view
float32 runner_up_score
uint32 num_candidates
builtin_interfaces/Time newest_keyframe_stamp   # freshness of the map behind this decision
float32 plan_time_s               # train + score wall time this cycle
