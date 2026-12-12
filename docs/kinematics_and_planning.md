# Dual-Arm Kinematics & MoveIt 2 Planning

## Mounting & Coordinate Frame
- `left_arm` base: `(0.0, -0.34, 0.75)` m in `world`
- `right_arm` base: `(0.0, +0.34, 0.75)` m in `world`
- Shared link lengths: `D12 = 0.16 m`, `L2 = 0.28 m`, `L3 = 0.24 m`, `L4 = 0.14 m`
- Predefined grasp offset on `shared_box`: `y_box ± 0.135 m` at `grasp_wz = 0.800 m`

## Predefined Target Regions
| Region | Box Center `(x, y)` (m) | Left `tool0` `(x, y)` (m) | Right `tool0` `(x, y)` (m) |
|---|---|---|---|
| `start` | `(-0.22, 0.00)` | `(-0.22, -0.135)` | `(-0.22, +0.135)` |
| `region_a` | `(0.06, 0.00)` | `(0.06, -0.135)` | `(0.06, +0.135)` |
| `region_b` | `(0.26, -0.10)` | `(0.26, -0.235)` | `(0.26, +0.035)` |
| `region_c` | `(0.26, +0.10)` | `(0.26, -0.035)` | `(0.26, +0.235)` |

## MoveIt 2 Groups & Collision Checking
- `dexterarm_dual.srdf` defines `left_arm`, `right_arm`, `left_gripper`, `right_gripper`, `dual_arm`, and `dual_gripper`.
- `kinematics.yaml` enables `KDLKinematicsPlugin` with `position_only_ik: true` for 4-DOF arms.
- Intra-arm adjacent links are disabled in SRDF while **inter-arm link pairs remain active**, so MoveIt `/check_state_validity` rejects configurations where the left and right arms collide with each other or with `work_table`.
