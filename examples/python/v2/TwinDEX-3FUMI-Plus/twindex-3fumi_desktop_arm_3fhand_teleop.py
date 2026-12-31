"""Drive Desktop slave arms from MiniPC VR and the attached RM003 hands from ExoHand.

Default: preview targets only, using an already active related stream. See README.md
for wiring, reference frames, VR ownership and the explicit motion confirmation.
"""
import argparse
import math
import re
import select
import sys
import termios
import threading
import time
from contextlib import ExitStack
from dataclasses import dataclass

import numpy as np
import x2robot_sdk
from scipy.spatial.transform import Rotation
from x2robot.sdk import ManipulatorControlMode, ManipulatorControlModeParam, RobotModeParam, RobotWorkMode

PERIOD = 0.02  # 50 Hz, independent of the two input rates
MAX_AGE = 0.15
HAND_WATCHDOG_MS = 500
STABLE_FOR = 0.5
RECOVERY_TIMEOUT = 5.0
CONFIRM_TIMEOUT = 30.0
JOINTS = tuple(f"joint_{i}" for i in range(1, 8))


def require(result, operation):
    if not result.is_success:
        raise RuntimeError(f"{operation}: {result.error}, request_id={result.request_id}")
    return result.data


@dataclass
class Transform:
    p: np.ndarray
    r: Rotation

    @classmethod
    def from_xyz_xyzw(cls, xyz, xyzw):
        if not np.isfinite(xyz).all() or not math.isclose(np.linalg.norm(xyzw), 1.0, abs_tol=0.01):
            raise ValueError(f"Invalid position or quaternion: {xyz}, {xyzw}")
        return cls(np.array(xyz), Rotation.from_quat(xyzw))

    def pose(self):
        x, y, z = self.p
        qx, qy, qz, qw = self.r.as_quat()
        return x2robot_sdk.Pose(x=x, y=y, z=z, qx=qx, qy=qy, qz=qz, qw=qw)


def vr_pose(msg):
    p, q = msg.pose.position, msg.pose.orientation
    return Transform.from_xyz_xyzw([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])


def arm_pose(arm):
    p = require(arm.get_end_pose(deadline_ms=1000), "GetEndPose")
    return Transform.from_xyz_xyzw([p.x, p.y, p.z], [p.qx, p.qy, p.qz, p.qw])


def arm_target(start, reference, current, position_scale):
    # The driver already integrates related poses. Use the SAME reference every tick.
    # Scale only displacement from the VR reference, never the arm origin or rotation.
    axes = start.r * reference.r.inv()
    return Transform(start.p + position_scale * axes.apply(current.p - reference.p), axes * current.r)


def hand_target(msg, limits):
    # RM003 MiniPC publishes joint_1..joint_7 in radians. Bus order is M1..M7.
    if len(msg.position) != 7 or len(msg.name) != 7 or set(msg.name) != set(JOINTS):
        raise ValueError(f"Expected seven named RM003 joints, got {list(msg.name)}, {len(msg.position)} positions")
    by_name = dict(zip(msg.name, msg.position))
    return bounded_angles([by_name[name] for name in JOINTS], limits)


def bounded_angles(values, limits):
    angles = np.asarray(values)
    if angles.shape != (7,) or not np.isfinite(angles).all():
        raise ValueError(f"Invalid hand angles: {angles}")
    # Encoders can go slightly past the hand's travel, especially M4 at rest.
    bounded = np.clip(angles, limits.joint_lower_limit, limits.joint_upper_limit)
    if np.max(np.abs(angles - bounded)) > 0.1:
        raise ValueError(f"Out-of-range hand angles (rad): {angles}")
    return bounded


class StaleInput(RuntimeError):
    """Only a temporary loss of fresh input is recoverable."""


class Latest:
    """Drain one cancellable SDK stream without queueing old movement for playback."""

    def __init__(self, stack, name, stream, convert, on_new_frame=False):
        self.name = name
        self.sample = None
        self.consumed = None
        self.on_new_frame = on_new_frame
        self.pause_after = HAND_WATCHDOG_MS / 1000 if on_new_frame else MAX_AGE
        self.error = None
        self.gap = threading.Event()
        worker = threading.Thread(target=self.read, args=(stream, convert), name=name, daemon=True)
        worker.start()
        stack.callback(worker.join, 1)
        stack.callback(stream.cancel)

    def read(self, stream, convert):
        last, offset = None, math.inf
        try:
            for result in stream:
                msg = require(result, self.name)
                now = time.monotonic()
                stamp = msg.header.stamp
                ns = stamp.sec * 10**9 + stamp.nanosec if stamp else 0
                if ns == 0 and last is None:  # VR reference initialization
                    continue
                if ns <= 0 or not 0 <= stamp.nanosec < 10**9 or (last is not None and ns < last):
                    raise ValueError("Invalid or regressing source timestamp")
                if ns == last:
                    continue  # a replayed sample must not refresh the watchdog
                value = convert(msg)
                # VR and ExoHand need not have a common clock. Detect a growing
                # delivery backlog separately for each stream.
                offset = min(offset, now - ns * 1e-9)
                if last is not None:  # require two advancing stamps before arming
                    # Latch outages even if a burst arrives just before the next control tick.
                    if self.sample is not None and now - self.sample[0] > self.pause_after:
                        self.gap.set()
                    self.sample = (ns * 1e-9 + offset, value)
                last = ns
            raise RuntimeError("stream ended")
        except Exception as error:  # noqa: BLE001 - propagate worker errors through get()
            self.error = error

    def check_error(self):
        if self.error is not None:
            raise RuntimeError(f"{self.name}: {self.error}") from self.error

    def snapshot(self, max_age=MAX_AGE):
        self.check_error()
        sample = self.sample
        if sample is None:
            raise RuntimeError(f"{self.name}: no advancing timestamps")
        age = time.monotonic() - sample[0]
        if age > max_age:
            raise StaleInput(f"{self.name}: stale data ({age * 1000:.0f} ms)")
        if self.gap.is_set():
            raise StaleInput(f"{self.name}: stale input gap between control ticks")
        return sample

    def take(self):
        sample = self.snapshot(self.pause_after)
        if self.on_new_frame:
            # The reader replaces the tuple only for an advancing source timestamp.
            if sample is self.consumed or time.monotonic() - sample[0] > MAX_AGE:
                return None
            self.consumed = sample
        return sample


def start_inputs(stack, mini, sides, limits, on_new_frame):
    inputs = {}
    for side in sides:
        # No RPC lifetime deadline. The main loop enforces startup and freshness
        # deadlines and cancels even a reader blocked waiting for its first frame.
        vr = getattr(mini.vr, f"get_{side}_arm_pose_related_stream")()
        inputs[side, "vr"] = Latest(stack, f"{side} related", vr, vr_pose, on_new_frame)
        exo = getattr(mini.exo_hand, f"get_{side}_joint_state_stream")()
        inputs[side, "exo"] = Latest(stack, f"{side} exo", exo, lambda msg: hand_target(msg, limits), on_new_frame)

    deadline = time.monotonic() + 5
    while time.monotonic() < deadline and any(source.sample is None for source in inputs.values()):
        for source in inputs.values():
            source.check_error()
        time.sleep(PERIOD)
    for source in inputs.values():
        source.check_error()
        if source.sample is None:
            raise RuntimeError(f"{source.name}: no advancing timestamps within 5 s")
    return inputs


def check_hand(hand, ok, operation):
    if not ok:
        raise RuntimeError(f"{operation}: {hand.last_error()}")


def open_hand(stack, sdk, side, bus, config):
    expected = sdk.Side.LEFT if side == "left" else sdk.Side.RIGHT
    if bus.startswith("ec:"):
        _, master, position = bus.split(":")
        config.ec_master_index = int(master)
        hand = sdk.DexterousHand.open_ethercat(int(position), expected, config)
    else:
        hand = sdk.DexterousHand.open_canfd(bus, expected, config)
    stack.callback(hand.close)
    if hand.info().side != expected:
        raise RuntimeError(f"Wrong hand on {bus}, expected {side}")
    return hand


def check_feedback(hand, side, read_position=None):
    state = hand.state()
    if not state.enabled or state.any_fault or state.watchdog_tripped:
        raise RuntimeError(f"{side} hand disabled, faulted or watchdog tripped")
    if not state.received_at_ms or state.snapshot_at_ms - state.received_at_ms > MAX_AGE * 1000:
        if read_position is not None:
            # CAN feedback is request/response. A read does not feed the command watchdog.
            read_position(side)
            return check_feedback(hand, side)
        raise RuntimeError(f"{side} hand feedback stale")


def measured_position(sdk, side, hand, limits):
    measured = hand.refresh_observations(sdk.ObservationGroup.DETAILED, 100)
    if measured.status != "ok":
        raise RuntimeError(f"{side} hand measurement: {measured.error}")
    return bounded_angles(measured.value["position_rad"], limits)


def enable_hand(stack, sdk, side, hand, bus):
    # Even a failed enable can have partially taken effect.
    stack.callback(lambda: check_hand(hand, hand.disable(), f"{side} disable"))
    mode = sdk.ControlMode.POSITION
    check_hand(hand, hand.enable(mode), f"{side} enable")
    check_hand(hand, hand.wait_enabled(500), f"{side} wait_enabled")
    control = hand.read_control_state(100)
    bits = control.enable_bits
    enabled = bits["error"] == sdk.Error.NOT_SUPPORTED if bus.startswith("ec:") else bits["value"] == [1] * 7
    if control.mode["value"] != int(mode) or not enabled:
        raise RuntimeError(f"{side} position mode/enable not confirmed: {control}")


def enter_sdk_mode(stack, desktop):
    def restore_idle_mode():
        require(desktop.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.IDLE), timeout=5), "Restore IDLE")

    _sdk_mode_entered = desktop.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK), timeout=5)
    require(_sdk_mode_entered, "Enter SDK mode")
    stack.callback(restore_idle_mode)
    mode = ManipulatorControlModeParam(mode=ManipulatorControlMode.MANIPULATOR_END_POSE)
    require(desktop.robot_control.set_manipulator_control_mode(mode, timeout=5), "Select END_POSE")


def check_batch(inputs, expires=math.inf, *, tracking=False):
    for source in inputs.values():
        source.check_error()
    for source in inputs.values():
        source.snapshot(source.pause_after if tracking else MAX_AGE)
    if time.monotonic() > expires:
        raise StaleInput("stale control cycle")


def prompt_resume():
    if not sys.stdin.isatty():
        raise RuntimeError("Resume requires an interactive terminal")
    termios.tcflush(sys.stdin, termios.TCIFLUSH)  # Ignore input typed before recovery.
    print("Inputs stable. Clear the workspace, hold controllers still. Fingers may move. "
          "Type RESUME to continue, anything else to stop:", flush=True)


def wait_for_recovery(inputs, execute):
    """Wait with no hand enabled and no Desktop SDK mode held. Keep draining the streams."""
    recover_by = time.monotonic() + RECOVERY_TIMEOUT
    confirm_by = math.inf
    stable_since = None
    prompted = False
    while True:
        now = time.monotonic()
        if now >= confirm_by:
            raise RuntimeError("Resume confirmation timed out")
        if not prompted and now >= recover_by:
            raise RuntimeError("Inputs still stale or unstable at recovery timeout")
        try:
            check_batch(inputs)
        except StaleInput:
            for source in inputs.values():
                source.gap.clear()
            if prompted:
                print("Input lost again. Previous confirmation invalidated.", flush=True)
                recover_by = now + RECOVERY_TIMEOUT
                prompted = False
            stable_since = None
            time.sleep(PERIOD)
            continue
        if stable_since is None:
            stable_since = now
        if now - stable_since < STABLE_FOR:
            time.sleep(PERIOD)
            continue
        if not execute:
            print("Inputs stable. Restarting preview with new references.")
            return
        if not prompted:
            prompt_resume()
            confirm_by = min(confirm_by, now + CONFIRM_TIMEOUT)
            prompted = True
        # A blocking input() here would miss a second dropout or a disconnected SDK.
        if select.select([sys.stdin], [], [], PERIOD)[0]:
            if sys.stdin.readline().strip() != "RESUME" or time.monotonic() >= confirm_by:
                raise RuntimeError("Resume cancelled or timed out")
            return  # Recheck all streams before acquiring control.


@dataclass
class Progress:
    remaining: float
    cycles: int = 0
    poses: int = 0
    fingers: int = 0


def follow(arms, hands, inputs, start, positions, progress, args, read_position):
    refs = {}
    deadline = time.monotonic() + progress.remaining
    while time.monotonic() < deadline:
        tick = time.monotonic()
        for side, hand in hands.items():
            check_feedback(hand, side, read_position if args.on_new_frame else None)

        # Take one snapshot per stream. A missing update never advances that actuator's target.
        samples = {key: source.take() for key, source in inputs.items()}
        expires = math.inf if args.on_new_frame else min(s[0] for s in samples.values()) + MAX_AGE
        targets = {}
        for side in arms:
            vr, exo = samples[side, "vr"], samples[side, "exo"]
            if vr is not None:
                reference = refs.setdefault(side, vr[1])
                targets[side, "vr"] = arm_target(start[side], reference, vr[1], args.position_scale)
            if exo is not None:
                angles = exo[1]
                if hands:
                    angles = positions[side] + np.clip(angles - positions[side], -0.03, 0.03)
                targets[side, "exo"] = angles

        # Validate all targets before the first write. Recheck age after a blocking RPC.
        for (side, kind), target in targets.items():
            if hands:
                check_batch(inputs, expires, tracking=True)
                if args.on_new_frame and time.monotonic() - samples[side, kind][0] > MAX_AGE:
                    continue
            if kind == "vr":
                if hands:
                    require(arms[side].set_end_pose(target.pose(), deadline_ms=80), f"{side} SetEndPose")
                elif progress.cycles % 10 == 0:
                    print(f"{side} xyz={target.p.round(4)} xyzw={target.r.as_quat().round(4)}")
                progress.poses += 1
            else:
                if hands:
                    check_hand(hands[side], hands[side].set_positions(target.tolist()), f"{side} set_positions")
                elif progress.cycles % 10 == 0:
                    print(f"{side} M1..M7={target.round(4)}")
                positions[side] = target
                progress.fingers += 1
        progress.cycles += 1
        time.sleep(max(0, tick + PERIOD - time.monotonic()))


def verify_disabled(hands, buses):
    for side, hand in hands.items():
        state = hand.state()
        if state.any_fault or state.watchdog_tripped:
            raise RuntimeError(f"{side} hand faulted or watchdog tripped")
        if buses[side].startswith("ec:"):
            if state.enabled:
                raise RuntimeError(f"{side} EtherCAT hand still enabled")
        elif hand.read_control_state(100).enable_bits["value"] != [0] * 7:
            raise RuntimeError(f"Cannot confirm {side} CAN FD hand is disabled")


def control_session(args, sdk, desktop, arms, hands, buses, limits, inputs):
    def read_position(side):
        return measured_position(sdk, side, hands[side], limits)

    progress = Progress(args.seconds)
    while progress.remaining > 0:
        try:
            # Each attempt owns its own mode and enables. Cleanup must succeed before waiting.
            with ExitStack() as active:
                check_batch(inputs)
                for side in hands:
                    read_position(side)
                check_batch(inputs)
                if hands:
                    enter_sdk_mode(active, desktop)
                start = {side: arm_pose(arm) for side, arm in arms.items()}
                positions = {}
                for side, hand in hands.items():
                    check_batch(inputs)
                    enable_hand(active, sdk, side, hand, buses[side])
                    positions[side] = read_position(side)
                check_batch(inputs, tracking=True)
                began = time.monotonic()
                try:
                    follow(arms, hands, inputs, start, positions, progress, args, read_position)
                finally:
                    progress.remaining -= time.monotonic() - began
        except StaleInput as error:
            if progress.remaining <= 0:
                raise
            print(f"PAUSED: {error}. Waiting for stable inputs ({RECOVERY_TIMEOUT:g} s timeout).", flush=True)
            verify_disabled(hands, buses)
            wait_for_recovery(inputs, args.execute)
            verify_disabled(hands, buses)
    if args.on_new_frame:
        print(f"New targets: arm={progress.poses}, hand={progress.fingers}")
    return progress.cycles


def run(args, sdk):
    buses = {s: bus for s, bus in (("left", args.left_hand), ("right", args.right_hand)) if bus}
    limits = sdk.HandConfig()
    limits.watchdog_timeout_ms = HAND_WATCHDOG_MS
    with ExitStack() as stack:
        mini = stack.enter_context(require(x2robot_sdk.connect(args.minipc, force_grpc=True), "MiniPC"))
        desktop = stack.enter_context(require(x2robot_sdk.connect(args.desktop, force_grpc=True), "Desktop"))
        if desktop.model_name != "desktop" or not hasattr(mini, "vr") or not hasattr(mini, "exo_hand"):
            raise RuntimeError("Check MiniPC VR/ExoHand services and Desktop device identity")
        arms = {s: getattr(desktop, f"{s}_arm_controller") for s in buses}
        hands = {}
        if args.execute:
            print(f"MiniPC {args.minipc} -> Desktop {args.desktop}, slave arm(s) and hand(s) {buses}")
            print(f"Arm position scale: {args.position_scale:g} (XYZ only). Rotation follows 1:1.")
            print("Fingers will move toward the current exoskeleton angles as soon as control starts.")
            print("A pause releases the hands and returns Desktop to IDLE. Do not hold a load.")
            if input("Clear the workspace and type YES to continue: ") != "YES":
                raise RuntimeError("Motion cancelled")
            # All slaves on the same EtherCAT master must open before the first bus command.
            hands = {s: open_hand(stack, sdk, s, bus, limits) for s, bus in buses.items()}
            for side, hand in hands.items():
                if buses[side].startswith("ec:"):
                    check_hand(hand, hand.disable(), f"{side} start EtherCAT disabled")
            verify_disabled(hands, buses)

        if args.execute or args.enable_vr:
            require(mini.vr.set_control_enabled(True, timeout=3), "VR enable (check switch on timeout, do not retry)")
            stack.callback(lambda: require(mini.vr.set_control_enabled(False, timeout=3), "VR disable"))
        inputs = start_inputs(stack, mini, buses, limits, args.on_new_frame)
        return control_session(args, sdk, desktop, arms, hands, buses, limits, inputs)


def bus_address(value):
    if value.startswith("ec:"):
        if re.fullmatch(r"ec:[0-9]+:[0-9]+", value):
            _, master, position = value.split(":")
            if int(master) <= 255 and int(position) <= 65535:
                return f"ec:{int(master)}:{int(position)}"
    elif re.fullmatch(r"[A-Za-z0-9_.-]{1,15}", value):
        return value
    raise argparse.ArgumentTypeError("expected a CAN FD interface or ec:MASTER:POSITION")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--minipc", required=True, help="MiniPC host:port")
    parser.add_argument("--desktop", required=True, help="Desktop host:port")
    parser.add_argument("--left-hand", type=bus_address, help="follow left side, e.g. can0 or ec:0:0")
    parser.add_argument("--right-hand", type=bus_address, help="follow right side, e.g. can1 or ec:0:1")
    parser.add_argument("--seconds", type=float, default=10, help="active tracking time, excluding pauses")
    parser.add_argument("--position-scale", type=float, default=0.25,
                        help="multiply arm XYZ displacement by this factor (0 < factor <= 1, default: 0.25). "
                             "Rotation and finger targets are unchanged.")
    parser.add_argument("--on-new-frame", action="store_true",
                        help="send each arm/hand target only for a new, fresh VR/exoskeleton frame (up to 50 Hz)")
    actions = parser.add_mutually_exclusive_group()
    actions.add_argument("--enable-vr", action="store_true", help="preview only, turn VR control on then off")
    actions.add_argument("--execute", action="store_true", help="enable VR and move selected arm(s) and hand(s)")
    args = parser.parse_args(argv)
    if not args.left_hand and not args.right_hand:
        parser.error("select --left-hand and/or --right-hand")
    if args.left_hand == args.right_hand and args.left_hand.startswith("ec:"):
        parser.error("two hands cannot occupy the same EtherCAT slave position")
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("expected positive finite seconds")
    if not 0 < args.position_scale <= 1:
        parser.error("--position-scale must be greater than 0 and at most 1")
    try:
        import dexhand

        count = run(args, dexhand)
        print(f"{'Control' if args.execute else 'Preview'} completed: {count} cycles")
    except KeyboardInterrupt:
        print("Interrupted")
        return 130
    except Exception as error:  # noqa: BLE001 - report SDK and bus failures at the CLI boundary
        print(f"FAIL: {error}")
        while error.__context__ is not None and error.__cause__ is None:
            error = error.__context__
            print(f"Previous error: {error}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
