# DexterArm Dual-Arm — Portfolio & Interview Summary

## Project Pitch (30 Seconds)
Built a cooperative dual-arm robotic manipulation system in **ROS 2 Jazzy**, **Gazebo Harmonic**, and **MoveIt 2** where two 4-DOF manipulators coordinate through a central ROS 2 state machine to grasp, lift, transport, and place a shared box into user-selected regions using **real contact physics** and **inter-arm collision avoidance**.

## Key Engineering Highlights
- **Modular Dual-Arm URDF/Xacro**: Single parameterized macro (`dexterarm_macro.urdf.xacro`) instantiated for `left_` and `right_` arms under one `DualArmSystem` (`gz_ros2_control`) hardware interface.
- **Central Coordinator + Per-Arm Agents**: `left_arm_agent` and `right_arm_agent` monitor controller health at 10 Hz (`ArmStatus.msg`); `dual_arm_coordinator` runs a deterministic state machine (`IDLE → TARGET_RECEIVED → APPROACHING → GRIPPING → LIFTING → TRANSPORTING → PLACING → RELEASING → COMPLETED`) with automatic `SAFE_STOP` on single-arm failure.
- **Synchronized Cooperative Transport**: Uses MoveIt 2 `/plan_kinematic_path` for independent collision-free approach, `dual_gripper` for synchronized gripping, and MoveIt `/check_state_validity`-validated Cartesian waypoints executed synchronously across both arm controllers.
- **Real Physics Grasp & Gazebo Reset Recovery**: Designed stepped parallel fingers + flanged cylindrical grasp posts (`mu = 6.0`) so both 4-DOF arms pivot cleanly during yaw changes without attachment hacks; built an embedded runtime SDF launcher + `controller_watchdog.py` to survive Gazebo world resets.

## Verified Metrics
- **Test Suite**: `11 / 11` `pytest` tests passing (`test_dual_urdf.py`, `test_dual_kinematics.py`, `test_dual_arm_integration.py`).
- **Delivery Accuracy**:
  - `region_a` `(0.0600, 0.0000)` → `(0.0588, 0.0004, 0.7500)` (`1.3 mm` XY error)
  - `region_b` `(0.2600, -0.1000)` → `(0.2603, -0.0995, 0.7500)` (`0.6 mm` XY error)
  - `region_c` `(0.2600, +0.1000)` → `(0.2571, 0.0999, 0.7500)` (`2.9 mm` XY error)
