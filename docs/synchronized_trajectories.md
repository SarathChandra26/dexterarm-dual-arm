# Synchronized Trajectories & Grasp Mechanism

## How Both Arms Stay Synchronized
1. **Approach (`APPROACHING`)**: Each arm (`left_arm`, `right_arm`) independently calls MoveIt 2 `/plan_kinematic_path` (`OMPL RRTConnectkConfigDefault`) against the `work_table` and `shared_box_obstacle` scene, then both planned joint trajectories are dispatched simultaneously.
2. **Gripping & Releasing (`GRIPPING`, `RELEASING`)**: The combined `dual_gripper` MoveIt 2 group commands all 4 prismatic finger joints (`left_gripper_*` and `right_gripper_*`) together in one synchronized action.
3. **Lifting, Transporting & Placing (`LIFTING`, `TRANSPORTING`, `PLACING`)**: Single-segment joint-space interpolation curves the two grippers apart during long arcs. Instead, `_move_dual_cartesian()` generates N intermediate Cartesian waypoints along the straight-line path (`left_tool0` at `y_box - 0.135 m`, `right_tool0` at `y_box + 0.135 m`), validates every waypoint with MoveIt `/check_state_validity` on the `dual_arm` group (checking inter-arm, `work_table`, and attached `carried_box` collisions), and executes both 4-DOF `JointTrajectory` messages with identical `time_from_start` timestamps across `left_arm_controller` and `right_arm_controller`.

## Physical Contact Verification (No Attachment Plugin)
`shared_box` is held purely through **real Gazebo Harmonic contact physics** (`mu = 6.0`, `kp = 100000`, `kd = 100`) using stepped parallel fingers gripping opposite flanged cylindrical grasp posts (`radius = 0.014 m` shaft, `0.022 m` top retention cap). Cylindrical shafts allow both 4-DOF arms to pivot smoothly in yaw around the grasp axes during transport without twisting the box out of the grippers.
