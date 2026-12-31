"""Capture TwinDEX 3F purlicue or palm camera data on quanta_x1."""
import sys
from pathlib import Path

import x2robot_sdk

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from twindex_3f import camera_args, capture_camera, require, select_hand


def main():
    args = camera_args(__doc__)
    with require(x2robot_sdk.connect(args.server)) as robot:
        hand = select_hand(robot, args.side, "quanta_x1")
        reader = hand.get_purlicue_camera_stream if args.position == "purlicue" else hand.get_palm_camera_stream
        capture_camera(reader, output=args.output, snapshot=args.snapshot, packets=args.packets or 30, timeout=args.timeout)


if __name__ == "__main__":
    main()
