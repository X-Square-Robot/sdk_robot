"""Read joint angles, set an explicit pose, or run the TwinDEX 3F fist/open demo on quanta_x1."""
import sys
from pathlib import Path

import x2robot_sdk
from x2robot.sdk import v2

# Shared helpers in examples/python/v2, also available when running this file by path.
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from twindex_3f import (
    FIST,
    OPEN_POSE,
    joint_args,
    move_to,
    position_control,
    print_angles,
    read_angles,
    require,
    select_hand,
    wait_for_pose,
)


def main():
    args = joint_args(__doc__)
    with require(x2robot_sdk.connect(args.server, control_authorized=args.action != "state")) as robot:
        hand = select_hand(robot, args.side, "quanta_x1")
        measured = read_angles(hand, args.side)
        print_angles(f"{args.side} hand", measured)
        if args.action == "state":
            return
        with position_control(robot):
            if args.action == "set":
                require(hand.set_joint_positions(v2.JointPositions(positions=args.radians), timeout=3))
                print_angles("Measured", wait_for_pose(hand, args.side, args.radians))
            else:
                for label, target in (("Fist", FIST), ("Open", OPEN_POSE)):
                    move_to(hand, read_angles(hand, args.side), target)
                    print_angles(label, wait_for_pose(hand, args.side, target))


if __name__ == "__main__":
    main()
