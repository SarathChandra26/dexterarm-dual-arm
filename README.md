# DexterArm – Cooperative Dual-Arm Robotic Manipulation System

A ROS 2 Jazzy + Gazebo Harmonic + MoveIt 2 project where two 4-DOF robotic arms (`left_arm` and `right_arm`) communicate via a central coordinator to cooperatively pick up, lift, transport, and place a shared rectangular box into user-selected regions (`region_a`, `region_b`, `region_c`).


## Visual Showcase

| Gazebo Harmonic (Cooperative Carry) | RViz2 + MoveIt 2 (`dual_arm` Planning) |
|---|---|
| ![Gazebo Dual-Arm Carry](results/screenshots/gazebo_dual_arm_live.png) | ![RViz2 Dual-Arm MotionPlanning](results/screenshots/rviz_dual_arm_live.png) |

- Full multi-region demo video: [dual_arm_full_demo.mp4](results/videos/dual_arm_full_demo.mp4)
- Portfolio & interview talking points: [docs/portfolio_summary.md](docs/portfolio_summary.md)

## Workspace Structure
- `src/dexterarm_description`: Parameterized dual-arm URDF/Xacro macro (`left_*`, `right_*`), `ros2_control` tags, RViz2 config
- `src/dexterarm_control`: `controllers.yaml` (`joint_state_broadcaster`, `left_arm_controller`, `left_gripper_controller`, `right_arm_controller`, `right_gripper_controller`)
- `src/dexterarm_gazebo`: Gazebo Harmonic `dual_arm_world.sdf`, reset-safe embedded launcher, `controller_watchdog.py`, `ros_gz_bridge.yaml`
- `src/dual_arm_kinematics`: 4-DOF analytical FK/IK for both arms & predefined regions
- `src/dexterarm_moveit_config`: MoveIt 2 SRDF (`left_arm`, `right_arm`, `dual_arm`, `left_gripper`, `right_gripper`, `dual_gripper`), KDL IK, OMPL, inter-arm collision checking
- `src/dual_arm_interfaces`: Custom `ArmStatus.msg` and `TransportBox.srv`
- `src/dual_arm_coordinator`: `arm_agent` monitors, central `coordinator` state machine, `transport_cli`, `record_demo`
- `launch/dual_arm_full.launch.py`: Launches Gazebo Harmonic + MoveIt 2 + RViz2 + both arm agents + coordinator
- `tests/`: Automated 10-point `pytest` suite (`11 passed`)
- `docs/` & `results/`: Architecture, coordination, kinematics, test reports, screenshots, and demo videos

## Build
```bash
cd ~/dexterarm_project
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source ~/dexterarm_project/install/setup.bash
```

## Run Simulation & Cooperative Pick-and-Place
1. **Launch Full System (Gazebo Harmonic + MoveIt 2 + RViz2 + Coordinator)**:
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/dexterarm_project/install/setup.bash
   ros2 launch ~/dexterarm_project/launch/dual_arm_full.launch.py
   ```
2. **Select Target Region (`region_a`, `region_b`, or `region_c`) in a Second Terminal**:
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/dexterarm_project/install/setup.bash
   ros2 run dual_arm_coordinator transport_cli region_a
   ```
   *(You can also trigger Gazebo Reset anytime; both arms remain visible and all 5 controllers auto-recover.)*

## Run Automated Tests
```bash
cd ~/dexterarm_project
source /opt/ros/jazzy/setup.bash
source ~/dexterarm_project/install/setup.bash
pytest -v tests/
```
