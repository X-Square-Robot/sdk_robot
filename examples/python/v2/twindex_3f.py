"""Read TwinDEX 3F joint feedback or camera packets, or send seven explicit joint targets."""
import argparse
import math
import sys
import time
from contextlib import contextmanager
from pathlib import Path

import x2robot_sdk
from x2robot.sdk import RobotModeParam, RobotWorkMode, v2


def require(result):
    if not result.is_success:
        raise RuntimeError(f"{result.error} (request_id={result.request_id})")
    return result.data


# Adapted from the hand SDK hello_hand demo to the common EVT1/EVT2/DVT1 travel range.
FIST = (0.70, 0.75, 0.90, 0.38, 1.30, 1.45, 1.30)
OPEN_POSE = (0.22, -0.10, 0.10, 0.10, 0.15, 0.20, 0.15)
JOINT_ORDER = ("1_1", "1_2", "1_3", "2_1", "2_2", "2_3", "3_1")
STEP_S = 0.05
MOVE_S = 2.0


def select_hand(robot, side, expected_model=None):
    if expected_model is not None and robot.model_name != expected_model:
        raise RuntimeError(f"Expected {expected_model}, connected to {robot.model_name}")
    service = f"{side.title()}TwinDEX3F"
    if not require(robot.supports_service(service)):
        raise RuntimeError(f"{robot.model_name} does not support {service}")
    return robot.left_twindex_3f if side == "left" else robot.right_twindex_3f


_sdk_mode_entered = False


def restore_idle_mode(robot):
    global _sdk_mode_entered
    if not _sdk_mode_entered:
        return
    _sdk_mode_entered = False
    require(robot.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.IDLE), timeout=60))


@contextmanager
def position_control(robot):
    global _sdk_mode_entered
    require(robot.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK), timeout=60))
    _sdk_mode_entered = True
    try:
        joint_mode = v2.ManipulatorControlModeParam(mode=v2.ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS)
        # The server may need two sequential ROS calls (stop WBC, then switch the realtime controller).
        require(robot.robot_control.set_manipulator_control_mode(joint_mode, timeout=30.0))
        yield
    finally:
        original_error = sys.exc_info()[1]
        try:
            restore_idle_mode(robot)
        except Exception as error:
            if original_error is None:
                raise
            print(f"Could not return to IDLE: {error}", file=sys.stderr)


def read_angles(hand, side, timeout=3.0):
    state = require(hand.get_joint_states(timeout=timeout))
    expected = [f"{side}_{joint}_joint" for joint in JOINT_ORDER]
    if list(state.name) != expected or len(state.position) != len(expected):
        raise RuntimeError(f"Unexpected {side} hand feedback layout: {list(state.name)}")
    angles = tuple(state.position)
    if not all(math.isfinite(angle) for angle in angles):
        raise RuntimeError("Non-finite joint feedback")
    return angles


def print_angles(label, angles):
    print(f"{label} (rad): " + "  ".join(f"{name}={value:.3f}" for name, value in zip(JOINT_ORDER, angles)))


def move_to(hand, start, target):
    """Send 40 interpolated positions over two seconds, starting from measured feedback."""
    steps = round(MOVE_S / STEP_S)
    for step in range(1, steps + 1):
        before = time.monotonic()
        angles = [a + (b - a) * step / steps for a, b in zip(start, target)]
        require(hand.set_joint_positions(v2.JointPositions(positions=angles), timeout=3))
        time.sleep(max(0.0, STEP_S - (time.monotonic() - before)))


def wait_for_pose(hand, side, target):
    deadline = time.monotonic() + 3.0
    angles = None
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise RuntimeError(f"{side} hand did not reach target {target}; last measured {angles}")
        angles = read_angles(hand, side, timeout=remaining)
        if all(abs(a - b) <= 0.05 for a, b in zip(angles, target)):
            return angles
        time.sleep(STEP_S)


def joint_args(description):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("--server", default="127.0.0.1:55051")
    parser.add_argument("--side", choices=("left", "right"), required=True)
    actions = parser.add_subparsers(dest="action", required=True)
    actions.add_parser("state", help="read the seven joint angles")
    actions.add_parser("demo", help="move to the fist and open poses")
    write = actions.add_parser("set", help="send seven joint angles in radians")
    write.add_argument("radians", type=float, nargs=7, metavar="RAD")
    args = parser.parse_args()
    if args.action == "set" and not all(math.isfinite(a) for a in args.radians):
        parser.error("all seven angles must be finite")
    return args


def camera_args(description):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("--server", default="127.0.0.1:55051")
    parser.add_argument("--side", choices=("left", "right"), required=True)
    parser.add_argument("--position", choices=("purlicue", "palm"), required=True)
    output = parser.add_mutually_exclusive_group(required=True)
    output.add_argument("--output", type=Path, help="save the original H26x stream to a new file")
    output.add_argument("--snapshot", type=Path, metavar="PNG", help="decode one image and save it as PNG")
    parser.add_argument("--packets", type=int, help="number of packets for --output (default 30)")
    parser.add_argument("--timeout", type=float, default=10.0, help="total stream deadline in seconds")
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be finite and positive")
    if args.packets is not None and (args.snapshot is not None or args.packets < 1):
        parser.error("--packets requires --output and a positive count")
    return args


def capture_camera(reader, *, output=None, snapshot=None, packets=30, timeout=10.0):
    if snapshot is not None:
        from PIL import Image
        from x2robot.utils import H26xStreamDecoder

        decoder = H26xStreamDecoder()
    path = snapshot if snapshot is not None else output
    with path.open("xb") as file:
        try:
            stream = reader(timeout=timeout)
            try:
                for index, result in enumerate(stream, 1):
                    packet = require(result)
                    if not packet.data:
                        raise RuntimeError("Camera returned an empty packet")
                    if snapshot is not None:
                        frame = decoder.feed(packet.data, codec_hint=packet.format)
                        if frame is None:
                            continue
                        Image.fromarray(frame[:, :, ::-1]).save(file, format="PNG")
                    else:
                        file.write(packet.data)
                        if index < packets:
                            continue
                    stamp = packet.header.stamp
                    print(f"{path}: {index} packets, {packet.format}, {packet.header.frame_id}, {stamp.sec}.{stamp.nanosec:09d}")
                    return
                raise RuntimeError("Camera stream ended before capture completed")
            finally:
                stream.cancel()
        except BaseException:
            path.unlink(missing_ok=True)
            raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("address", help="robot host:port")
    parser.add_argument("--side", choices=("left", "right"), required=True)
    action = parser.add_subparsers(dest="action", required=True)
    action.add_parser("state")
    write = action.add_parser("set")
    write.add_argument("radians", nargs=7, type=float, metavar="RAD")
    camera = action.add_parser("camera")
    camera.add_argument("position", choices=("purlicue", "palm"))
    camera.add_argument("output", type=Path, help="new file for original encoded H26x bytes")
    camera.add_argument("--packets", type=int, default=30)
    args = parser.parse_args()
    if args.action == "set" and not all(math.isfinite(angle) for angle in args.radians):
        parser.error("all seven angles must be finite")
    if args.action == "camera" and args.packets < 1:
        parser.error("--packets must be positive")
    with require(x2robot_sdk.connect(args.address, control_authorized=args.action == "set")) as robot:
        hand = select_hand(robot, args.side)
        if args.action == "state":
            state = require(hand.get_joint_states(timeout=3))
            for name, angle in zip(state.name, state.position):
                print(f"{name}: {angle:.6f} rad")
        elif args.action == "set":
            with position_control(robot):
                command = v2.JointPositions(positions=args.radians)
                require(hand.set_joint_positions(command, timeout=3))
        else:
            reader = getattr(hand, f"get_{args.position}_camera_stream")
            capture_camera(reader, output=args.output, packets=args.packets)


if __name__ == "__main__":
    main()
