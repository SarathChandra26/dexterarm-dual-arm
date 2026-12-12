# Inter-Arm Communication & Central Coordination

## ROS 2 Interfaces
- **Service `/dual_arm/transport_box` (`dual_arm_interfaces/srv/TransportBox`)**: Accepts `target_region` (`region_a`, `region_b`, `region_c` or `A`, `B`, `C`) and executes the full cooperative transport sequence, returning `success`, `message`, and final box `(x, y, z)`.
- **Status Topics `/left_arm/status` and `/right_arm/status` (`dual_arm_interfaces/msg/ArmStatus`)**: Published at 10 Hz by `left_arm_agent` and `right_arm_agent` reporting `arm_name`, `state` (`READY`, `OFFLINE`, `FAULT`), `controller_ready`, and `fault`.
- **Fault Injection Services `/left_arm/inject_fault`, `/right_arm/inject_fault` (`std_srvs/SetBool`)**: Simulates single-arm failure to verify coordinated `SAFE_STOP`.
- **Coordinator State Topic `/dual_arm/state` (`std_msgs/String`)**: Broadcasts live transitions:
  `IDLE -> TARGET_RECEIVED -> APPROACHING -> GRIPPING -> LIFTING -> TRANSPORTING -> PLACING -> RELEASING -> COMPLETED -> IDLE` (or `SAFE_STOP`).

## Failure & Safety Handling
During any active state (`TARGET_RECEIVED` through `RELEASING`), a 10 Hz safety timer checks both `/left_arm/status` and `/right_arm/status`. If either arm faults or loses its controller (`controller_ready == False`), the coordinator immediately:
1. Cancels all active MoveIt 2 / `FollowJointTrajectory` goals.
2. Commands both `left_arm_controller` and `right_arm_controller` to hold their current joint positions (`0.15 s` stop trajectory).
3. Transitions to `SAFE_STOP` and aborts so one arm never carries the shared box alone.
