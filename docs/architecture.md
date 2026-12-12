# DexterArm Dual-Arm System Architecture

```mermaid
flowchart TB
    USER["User / CLI (transport_cli)"] -->|"/dual_arm/transport_box (TransportBox.srv)"| COORD["Dual-Arm Coordinator (dual_arm_coordinator)"]
    COORD -->|"/dual_arm/state (std_msgs/String)"| MON["State Machine Monitor"]

    LEFT_AG["left_arm_agent"] -->|"/left_arm/status (ArmStatus)"| COORD
    RIGHT_AG["right_arm_agent"] -->|"/right_arm/status (ArmStatus)"| COORD

    KIN["dual_arm_kinematics (4-DOF Analytical FK/IK)"] --> COORD

    COORD -->|"/plan_kinematic_path, /check_state_validity, /move_action, /planning_scene"| MG["MoveIt 2 move_group (OMPL + KDL IK)"]
    MG -->|"left_arm_controller & left_gripper_controller"| CTRL["ros2_control ControllerManager"]
    MG -->|"right_arm_controller & right_gripper_controller"| CTRL
    COORD -->|"Synchronized Cartesian FollowJointTrajectory"| CTRL

    CTRL -->|"gz_ros2_control (GazeboSimSystem)"| GZ["Gazebo Harmonic (dual_arm_world.sdf)"]
    GZ -->|"ros_gz_bridge (/clock, /sim_camera/image, /shared_box/pose)"| COORD
    CTRL -->|"/joint_states"| RSP["robot_state_publisher & RViz2"]
```
