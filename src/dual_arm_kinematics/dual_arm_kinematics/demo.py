"""Demonstrate dual-arm FK/IK for Start Zone and Regions A, B, C."""

from dual_arm_kinematics.kinematics import REGIONS, dual_world_ik, forward_kinematics


def main() -> None:
    print('=== Dual-Arm DexterArm Kinematics Check ===')
    for name, (bx, by) in REGIONS.items():
        ql, qr = dual_world_ik(bx, by, grasp_wz=0.810)
        wl = forward_kinematics(ql, arm='left')
        wr = forward_kinematics(qr, arm='right')
        print(
            f'{name:10s} box=({bx:+.2f}, {by:+.2f}) -> '
            f'left_q={[round(v, 3) for v in ql]} tool0=({wl[0]:+.3f},{wl[1]:+.3f},{wl[2]:.3f}) | '
            f'right_q={[round(v, 3) for v in qr]} tool0=({wr[0]:+.3f},{wr[1]:+.3f},{wr[2]:.3f})'
        )


if __name__ == '__main__':
    main()
