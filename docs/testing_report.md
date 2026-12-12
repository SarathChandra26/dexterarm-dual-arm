# Dual-Arm Verification & Test Results

## Automated Test Suite (`pytest -v tests/`)
**Result: `11 passed in 91.51s`**

1. **`test_dual_urdf.py::test_dual_arm_loads_both_arms`**: Verified Xacro expands `dexterarm_dual` with 4 revolute + 2 prismatic joints per arm, valid limits, inertial masses, and collisions.
2. **`test_dual_kinematics.py`** (`6 tests`): Verified home FK mounts `(0.0, ±0.34, 1.57)`, round-trip `FK(IK)` accuracy `< 1e-6 m` for `start`, `region_a`, `region_b`, `region_c`, and unreachable target rejection.
3. **`test_dual_arm_integration.py`**:
   - **`test_2_3_4_5_controllers_comms_grasp_and_grippers`**: Verified `left_arm_controller`, `left_gripper_controller`, `right_arm_controller`, `right_gripper_controller` active; `/left_arm/status` and `/right_arm/status` reporting `READY`; independent arm and gripper motion.
   - **`test_9_inter_arm_and_table_collision_checking`**: Verified MoveIt `/check_state_validity` returns `True` for valid dual hover, `False` for inter-arm collision, and `False` for table collision.
   - **`test_6_7_8_cooperative_lift_transport_and_place`**: Verified state sequence (`TARGET_RECEIVED` → `COMPLETED`), physical lift `max_z > 0.84 m`, and placement at `region_a`.
   - **`test_10_single_arm_failure_triggers_safe_stop`**: Injected fault via `/left_arm/inject_fault` mid-transport and verified `SAFE_STOP` aborted both arms safely.

## Multi-Region Demo Accuracy (Observed in `dual_arm_full_demo.mp4`)
- **Region A** target `(0.0600, 0.0000)` → delivered `(0.0588, 0.0004, 0.7500)` (`1.3 mm` XY error)
- **Region B** target `(0.2600, -0.1000)` → delivered `(0.2603, -0.0995, 0.7500)` (`0.6 mm` XY error)
- **Region C** target `(0.2600, +0.1000)` → delivered `(0.2571, 0.0999, 0.7500)` (`2.9 mm` XY error)
- **Recorded Videos**: `results/videos/dual_arm_full_demo.mp4` (`611 frames`, `15.0 fps`, `40.73 s`), `results/videos/dual_arm_region_a.mp4` (`182 frames`, `15.0 fps`).
