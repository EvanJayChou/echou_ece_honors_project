# Next-best-view goal from the off-board planner (gs_explore mapper_node) to the
# onboard goal_relay, which sends it to Nav2 as a NavigateToPose goal.
# docs/3dgs_design.md §4.2.

std_msgs/Header header            # stamp = publish time; frame_id = "map" (slam_toolbox frame Nav2 uses)
uint32 goal_id                    # increments per goal
uint32 cycle                      # planning cycle index
geometry_msgs/Pose pose           # planar goal; z, roll, pitch ignored by Nav2
float32 score                     # MI of the chosen view
float32 runner_up_score
uint32 num_candidates
builtin_interfaces/Time newest_keyframe_stamp   # freshness of the map behind this decision
float32 plan_time_s               # train + score wall time this cycle
