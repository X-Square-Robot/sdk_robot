"""Replay an episode exported from an SDK Recording rosbag.

The replay order and timing follow the v1 example: chassis is controlled by a
small 100 Hz proportional loop, then arm/waist(or lift)/gripper/head commands
are sent for each recorded frame.  All v2 calls return ``SdkResult`` and are
checked at this boundary.
"""

from __future__ import annotations

import argparse
import configparser
from contextlib import contextmanager
import json
import math
import sys
import threading
import time
from pathlib import Path

import x2robot_sdk
from x2robot.geometry_msgs import Point, Pose, Quaternion
from x2robot.sdk import (
    ChassisControlMode,
    ChassisControlModeParam,
    ChassisVelocity,
    GripperPosition,
    HeadPose,
    JointPositions,
    LiftPosition,
    ManipulatorControlMode,
    ManipulatorControlModeParam,
    RobotModeParam,
    RobotWorkMode,
)

try:
    from ..data_collection.pose_timeline import PoseTimeline
    from ..replay_joint_limits import DEFAULT_CONFIG, JointLimits, prepare_joint_commands
except ImportError:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from data_collection.pose_timeline import PoseTimeline
    from replay_joint_limits import DEFAULT_CONFIG, JointLimits, prepare_joint_commands


def require(result, operation):
    if not result.is_success:
        error = result.error or {}
        raise RuntimeError(
            f"{operation} failed: {error.get('error_name', 'UNKNOWN')}: "
            f"{error.get('error_message', 'SDK call failed')} "
            f"(request_id={result.request_id or '-'})"
        )
    return result.data


class ReplayCommandWarnings:
    """Warn and count rejected motion commands without aborting later frames."""

    def __init__(self):
        self.counts = {}
        self.last_warning = {}
        self.lock = threading.Lock()

    def warn(self, operation, message):
        with self.lock:
            self.counts[operation] = self.counts.get(operation, 0) + 1
            now = time.monotonic()
            if operation not in self.last_warning or now - self.last_warning[operation] >= 5.0:
                self.last_warning[operation] = now
                print(f"WARN: {operation}: {message}; continuing replay "
                      f"(failures={self.counts[operation]})", flush=True)

    def check(self, result, operation):
        if result.is_success:
            return result.data
        error = result.error or {}
        self.warn(operation, f"{error.get('error_name', 'UNKNOWN')}: "
                  f"{error.get('error_message', 'SDK call failed')} "
                  f"(request_id={result.request_id or '-'})")
        return None

    def summary(self):
        with self.lock:
            total = sum(self.counts.values())
            print("Replay command summary: " + json.dumps(
                {'rejected': total, 'operations': self.counts}, sort_keys=True), flush=True)
            return total


def load_episode_data(path):
    episode = Path(path) / "episode.json"
    if not episode.exists():
        raise FileNotFoundError(episode)
    data = json.loads(episode.read_text(encoding="utf-8"))
    print(f"Loaded {episode}: {data.get('num_frames', len(data.get('frames', [])))} frames, "
          f"duration={float(data.get('duration', 0.0)):.2f}s")
    return data


def has_odometry(data):
    return any(frame.get('observation', {}).get('odometry') for frame in data.get('frames', []))


def wait_until_frame(frame, first_stamp, started, speed):
    remaining = started + (float(frame.get('timestamp', first_stamp))-first_stamp)/speed - time.monotonic()
    if remaining > 0:
        time.sleep(remaining)


def replay_stream_applies(name, mode):
    return (name in {'odometry', 'head_joint_states', 'lift_joint_states',
               'left_gripper_joint_states', 'right_gripper_joint_states',
               'left_gripper_position', 'right_gripper_position'} or
               (mode == 'joint_pos' and name in {'left_arm_joint_states', 'right_arm_joint_states', 'waist_joint_states'}) or
               (mode == 'end_pose' and name in {'left_arm_end_pose', 'right_arm_end_pose', 'waist_end_pose'}))


def replay_plan(data, mode):
    counts = {}
    for frame in data.get('frames', []):
        for name in frame.get('observation', {}):
            applies = replay_stream_applies(name, mode)
            row = counts.setdefault(name, {'records': 0, 'planned': 0, 'ignored': 0})
            row['records'] += 1
            row['planned' if applies else 'ignored'] += 1
    return counts


def finite(values):
    return [float(value) for value in values if value is not None and not (isinstance(value, float) and math.isnan(value))]


def model_name(robot):
    identity = getattr(robot, "model_name", None)
    if isinstance(identity, str) and identity.lower() in {"quanta_x1", "quanta_x2", "quanta_x3", "desktop"}:
        return identity.lower()
    value = require(robot.system.get_model_type(timeout=3.0), "System.GetModelType")
    text = str(getattr(value, "model_type", value)).upper()
    if "X1" in text:
        return "quanta_x1"
    if "X2" in text:
        return "quanta_x2"
    if "X3" in text:
        return "quanta_x3"
    return text.lower()


def _yaw(orientation):
    return math.atan2(
        2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
        1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
    )


class ChassisController(threading.Thread):
    """100 Hz proportional chassis tracker, matching the v1 replay helper."""

    def __init__(self, robot, rate=100.0, warnings=None):
        super().__init__(daemon=True)
        self.robot = robot
        self.warnings = warnings or ReplayCommandWarnings()
        self.period = 1.0 / rate
        self.target = None
        self.lock = threading.Lock()
        self.command_lock = threading.Lock()
        self.running = True

    def set_target(self, target):
        with self.lock:
            self.target = target

    def stop(self):
        self.running = False
        try:
            # Serialize the final zero with any in-flight tracking command.
            with self.command_lock:
                self.warnings.check(self.robot.chassis.set_velocity(ChassisVelocity(vel_x=0, vel_y=0, vel_yaw=0), timeout=1.0), "Chassis.SetVelocity(stop)")
        except Exception as error:
            self.warnings.warn("Chassis.SetVelocity(stop)", str(error))

    def run(self):
        while self.running:
            started = time.monotonic()
            try:
                with self.lock:
                    target = self.target
                if target is None:
                    command = ChassisVelocity(vel_x=0, vel_y=0, vel_yaw=0)
                else:
                    odom = require(self.robot.chassis.get_odometry(timeout=1.0), "Chassis.GetOdometry")
                    current = odom.pose.pose
                    desired = target.get("pose", target)
                    position = desired.get("position", {})
                    orientation = desired.get("orientation", {})
                    dx = float(position.get("x", 0.0)) - float(current.position.x)
                    dy = float(position.get("y", 0.0)) - float(current.position.y)
                    dyaw = float(orientation.get("z", 0.0))  # replaced below when w is present
                    target_yaw = math.atan2(2 * (float(orientation.get("w", 1.0)) * float(orientation.get("z", 0.0)) + float(orientation.get("x", 0.0)) * float(orientation.get("y", 0.0))), 1 - 2 * (float(orientation.get("y", 0.0)) ** 2 + float(orientation.get("z", 0.0)) ** 2))
                    dyaw = target_yaw - _yaw(current.orientation)
                    while dyaw > math.pi:
                        dyaw -= 2 * math.pi
                    while dyaw < -math.pi:
                        dyaw += 2 * math.pi
                    distance = math.hypot(dx, dy)
                    if distance < 0.01 and abs(dyaw) < 0.05:
                        command = ChassisVelocity(vel_x=0, vel_y=0, vel_yaw=0)
                    else:
                        heading = math.atan2(dy, dx) - _yaw(current.orientation)
                        command = ChassisVelocity(
                            vel_x=max(-0.3, min(0.3, 2.0 * distance * math.cos(heading))),
                            vel_y=max(-0.3, min(0.3, 2.0 * distance * math.sin(heading))),
                            vel_yaw=max(-0.5, min(0.5, 2.0 * dyaw)),
                        )
                with self.command_lock:
                    if not self.running:
                        break
                    self.warnings.check(self.robot.chassis.set_velocity(command, timeout=1.0), "Chassis.SetVelocity")
            except Exception as error:
                self.warnings.warn("Chassis.Update", str(error))
            remaining = self.period - (time.monotonic() - started)
            if remaining > 0:
                time.sleep(remaining)


def _arm(robot, side):
    return robot.left_arm_controller if side == "left" else robot.right_arm_controller


def control_grippers(robot, observation, command_limits, warnings=None):
    check = warnings.check if warnings is not None else require
    for side in ("left", "right"):
        state = observation.get(f"{side}_gripper_joint_states")
        values = finite((state or {}).get("positions", [])) if isinstance(state, dict) else []
        if not values:
            position = observation.get(f"{side}_gripper_position")
            if isinstance(position, dict):
                values = finite([position.get("position")])
        if values:
            check(
                (robot.left_gripper if side == "left" else robot.right_gripper).set_position(
                    GripperPosition(position=command_limits.clamp(side + "_gripper_position", [values[0]])[0]), timeout=1.0
                ),
                f"{side.title()}Gripper.SetPosition",
            )


START_LIMITS = {
    'joint_rad': 0.1, 'position_m': 0.03, 'orientation_rad': 0.1,
    'lift_m': 0.02, 'gripper': 0.1, 'chassis_position_m': 0.05,
    'chassis_yaw_rad': 0.1, 'read_timeout_s': 3.0,
}


def load_start_limits(path):
    config = configparser.ConfigParser()
    with Path(path).open(encoding='utf-8') as source:
        config.read_file(source)
    if config.defaults() or config.sections() != ['start_check'] or set(config['start_check']) != set(START_LIMITS):
        raise ValueError('start-check config must contain exactly the documented [start_check] keys')
    values = {key: float(config['start_check'][key]) for key in START_LIMITS}
    if any(not math.isfinite(value) or value <= 0 for value in values.values()):
        raise ValueError('start-check limits must be finite and positive')
    if not 0.001 <= values["read_timeout_s"] <= 60:
        raise ValueError("read_timeout_s must be between 0.001 and 60")
    return values


def first_replay_commands(data, mode):
    first = {}
    for frame in data.get('frames', []):
        for name, value in frame.get('observation', {}).items():
            if replay_stream_applies(name, mode):
                first.setdefault(name, value)
    return first


ARM_START_STREAMS = {
    'left_arm_joint_states', 'right_arm_joint_states', 'left_arm_end_pose', 'right_arm_end_pose',
}


# SDK command order for EX001, including legacy recordings without joint names.
X1_START_JOINTS = {
    'left_arm_joint_states': [f'left_arm_joint{i}' for i in range(1, 7)],
    'right_arm_joint_states': [f'right_arm_joint{i}' for i in range(1, 7)],
    'head_joint_states': ['head_pitch_joint', 'head_yaw_joint'],
    'lift_joint_states': ['lift_joint'],
}


def read_x1_start_positions(robot, first, timeout):
    selected = first.keys() & X1_START_JOINTS.keys()
    if not selected:
        return {}
    state = require(robot.state.get_all_joint_states(timeout=timeout), 'Replay start check failed: State.GetAllJointStates')
    if len(state.name) != len(state.position) or len(set(state.name)) != len(state.name) or not all(state.name):
        raise ValueError('invalid names or position count in /joint_states')
    positions = dict(zip(state.name, state.position))
    snapshot = {}
    for stream in selected:
        expected = X1_START_JOINTS[stream]
        recorded = first[stream].get('names')
        if recorded and recorded != expected:
            raise ValueError(f'{stream}: recorded joint names/order differ from the SDK command order')
        missing = [joint for joint in expected if joint not in positions]
        if missing:
            raise ValueError(f'{stream}: missing from /joint_states: {", ".join(missing)}')
        snapshot[stream] = [positions[joint] for joint in expected]
    return snapshot


def show_arm_start_targets(first):
    """Display only planned arm targets used by the selected mode."""
    arms = ARM_START_STREAMS.intersection(first)
    for name in sorted(arms):
        target = first[name]
        if name.endswith('joint_states'):
            print(f"{name} start (rad): {target['positions']}", flush=True)
        else:
            p, q = _start_pose(target)
            print(f"{name} start: XYZ (m)={p} quaternion (xyzw)={q} frame={target.get('frame_id') or 'unspecified'}", flush=True)
    return bool(arms)


def needs_manipulator(first):
    return any(name in first for name in (
        'left_arm_joint_states', 'right_arm_joint_states', 'waist_joint_states',
        'left_arm_end_pose', 'right_arm_end_pose', 'waist_end_pose'))


def _checked_vector(values):
    values = [float(value) for value in values]
    if not values or not all(math.isfinite(value) for value in values):
        raise ValueError('expected nonempty finite values')
    return values


def _start_pose(value):
    if isinstance(value, dict):
        position, orientation = value['position'], value['orientation']
        return (_checked_vector([position[k] for k in ('x', 'y', 'z')]),
                _checked_vector([orientation[k] for k in ('x', 'y', 'z', 'w')]))
    if hasattr(value, 'qx'):  # Native arm PoseStamped binding.
        return (_checked_vector([value.x, value.y, value.z]),
                _checked_vector([value.qx, value.qy, value.qz, value.qw]))
    pose = getattr(value, 'pose', value)
    return (_checked_vector([pose.position.x, pose.position.y, pose.position.z]),
            _checked_vector([pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]))


def _rotation_error(left, right):
    a, b = math.hypot(*left), math.hypot(*right)
    if not math.isfinite(a+b) or abs(a-1) > .01 or abs(b-1) > .01:
        raise ValueError("orientation quaternion must be finite and approximately unit length")
    return 2 * math.acos(min(1.0, abs(sum((x/a)*(y/b) for x, y in zip(left, right)))))


def read_start_state(robot, first, limits=None, verbose=False, *, command_limits):
    """Read only recorded components. Any failed read/check blocks all writes."""
    limits = dict(START_LIMITS if limits is None else limits)
    errors, checks, samples = [], [], {}
    timeout = limits['read_timeout_s']

    def compare(name, metric, error, limit):
        if not math.isfinite(error):
            raise ValueError(f'non-finite start error for {name}')
        passed = error <= limit + max(1e-9, limit*1e-6)
        row = dict(component=name, metric=metric, error=error, limit=limit, passed=passed)
        checks.append(row)
        if name in ARM_START_STREAMS and not passed:
            errors.append(f'{name} {metric}: {error:.6g} exceeds {limit:.6g}; manually position the arm and retry')
        if verbose:
            print('Start check: ' + json.dumps(row), flush=True)

    def vector(name, current, target, limit):
        current, target = _checked_vector(current), _checked_vector(target)
        if len(current) != len(target):
            raise ValueError(f'position count mismatch: current={len(current)}, recorded={len(target)}')
        if name not in ARM_START_STREAMS:
            origin = command_limits.clamp(name, current)
            rates = alignment_rates(command_limits.model, name, len(current))
            if any(abs(a-c) > rate * ALIGN_PERIOD for a,c,rate in zip(origin, current, rates)):
                raise ValueError(f'{name}: feedback={current} nearest legal={origin}; no legal first step within slew limit')
        samples[name] = (current, target)
        compare(name, 'max_position_error', max(abs(x-y) for x, y in zip(current, target)), limit)

    def pose(name, current, target):
        cp, cq = _start_pose(current)
        tp, tq = _start_pose(target)
        validate_alignment_pose(command_limits, name, tp + tq)
        if name not in ARM_START_STREAMS:
            origin = project_pose(command_limits, name, cp + cq)
            if math.dist(cp, origin[:3]) > .05 * ALIGN_PERIOD:
                raise ValueError(f'{name}: feedback position outside reachable first step')
        samples[name] = (cp + cq, tp + tq)
        compare(name, 'translation_m', math.dist(cp, tp), limits['position_m'])
        compare(name, 'rotation_rad', _rotation_error(cq, tq), limits['orientation_rad'])

    x1_positions = read_x1_start_positions(robot, first, timeout) if command_limits.model == 'quanta_x1' else {}
    for name, target in first.items():
        try:
            if name in x1_positions:
                limit = limits['lift_m'] if name == 'lift_joint_states' else limits['joint_rad']
                vector(name, x1_positions[name], target['positions'], limit)
            elif name in ('left_arm_joint_states', 'right_arm_joint_states', 'waist_joint_states'):
                controller = robot.waist if name.startswith('waist') else _arm(robot, name.split('_')[0])
                args = {'timeout': timeout} if name.startswith('waist') else {'deadline_ms': int(timeout*1000)}
                state = require(controller.get_joint_states(**args), name + '.GetJointStates')
                names, recorded_names = list(state.name), target.get('names', [])
                for labels, values in ((names, state.position), (recorded_names, target["positions"])):
                    if labels and (len(labels) != len(values) or len(set(labels)) != len(labels)):
                        raise ValueError("joint names must be unique and match the position count")
                if names and recorded_names and names != recorded_names:
                    raise ValueError('joint names/order differ from the SDK command order')
                vector(name, state.position, target['positions'], limits['joint_rad'])
            elif name in ('left_arm_end_pose', 'right_arm_end_pose', 'waist_end_pose'):
                controller = robot.waist if name.startswith('waist') else _arm(robot, name.split('_')[0])
                args = {'timeout': timeout} if name.startswith('waist') else {'deadline_ms': int(timeout*1000)}
                current = require(controller.get_end_pose(**args), name + '.GetEndPose')
                current_frame = getattr(current, 'frame_id', None) or getattr(getattr(current, 'header', None), 'frame_id', None)
                if target.get('frame_id') and current_frame and target['frame_id'] != current_frame:
                    raise ValueError('recorded/current end-pose frames differ')
                pose(name, current, target)
            elif name == 'head_joint_states':
                state = require(robot.head.get_pose(timeout=timeout), 'Head.GetPose')
                vector(name, [state.pitch, state.yaw], target['positions'], limits['joint_rad'])
            elif name == 'lift_joint_states':
                state = require(robot.lift.get_lift_position(timeout=timeout), 'Lift.GetLiftPosition')
                vector(name, [state.position], target['positions'], limits['lift_m'])
            elif name in ('left_gripper_joint_states', 'right_gripper_joint_states',
                          'left_gripper_position', 'right_gripper_position'):
                positions = target['positions'] if name.endswith('joint_states') else [target['position']]
                values = _checked_vector(positions)
                goal = command_limits.clamp(name.split('_gripper')[0] + '_gripper_position', [values[0]])
                if verbose:
                    print(f"{name}: first playback position={goal[0]:.6g} (direct)", flush=True)
            elif name == 'odometry':
                state = require(robot.chassis.get_odometry(timeout=timeout), 'Chassis.GetOdometry')
                cp, cq = _start_pose(state.pose.pose)
                tp, tq = _start_pose(target['pose'])
                # Validate both quaternions before computing the planar heading.
                _rotation_error(cq, tq)
                yaw = lambda q: math.atan2(2*(q[3]*q[2]+q[0]*q[1]), 1-2*(q[1]*q[1]+q[2]*q[2]))
                recorded_frame = target.get('frame_id')
                current_frame = getattr(getattr(state, 'header', None), 'frame_id', None)
                if recorded_frame and current_frame and recorded_frame != current_frame:
                    raise ValueError('recorded/current odometry frames differ')
                samples[name] = ([*cp[:2], yaw(cq)], [*tp[:2], yaw(tq)])
                if verbose:
                    current_xyyaw, target_xyyaw = samples[name]
                    print(f"Odometry (x m, y m, yaw rad): current={current_xyyaw}, recorded={target_xyyaw}", flush=True)
                compare(name, 'translation_m', math.dist(cp[:2], tp[:2]), limits['chassis_position_m'])
                compare(name, 'yaw_rad', abs(math.remainder(yaw(cq)-yaw(tq), 2*math.pi)), limits['chassis_yaw_rad'])
            if verbose and name == 'head_joint_states':
                print(f"Head start pitch/yaw (rad): feedback={samples[name][0]} "
                      f"planned={target['positions']} bounds={command_limits.bounds[command_limits.model + '.' + name]}", flush=True)
        except Exception as error:
            errors.append(f'{name}: {error}')
            print(f'Start check BLOCKED: {name}: {error}', flush=True)
    if errors:
        raise RuntimeError('Replay start check failed: ' + '; '.join(errors))
    return samples, checks


def check_start_state(robot, first, limits=None, command_limits=None):
    if command_limits is None:
        command_limits = JointLimits(model_name(robot))
    samples, checks = read_start_state(robot, first, limits, verbose=True, command_limits=command_limits)
    failed = [f"{c['component']} {c['metric']}: {c['error']:.6g} > {c['limit']:.6g}"
              for c in checks if not c['passed']]
    if failed:
        raise RuntimeError('Replay start check failed: ' + '; '.join(failed))
    print(f'Start check passed: {len(samples)} feedback streams', flush=True)
    return checks


# Alignment has its own clock and never scales its approach speed by replay speed.
ALIGN_PERIOD = 0.05
ALIGN_TIMEOUT = 90.0


class DifferentialStartApproach:
    """Align a Quanta X1 in its odometry frame using only forward and yaw velocity."""

    def __init__(self, current, target):
        dx, dy = target[0] - current[0], target[1] - current[1]
        # Latch the shorter of the forward and reverse approaches.
        self.direction = -1 if dx * math.cos(current[2]) + dy * math.sin(current[2]) < 0 else 1
        self.phase = 'turn'
        self.velocity = ChassisVelocity()

    def update(self, current, target, limits):
        dx, dy = target[0] - current[0], target[1] - current[1]
        yaw = current[2]
        distance = math.hypot(dx, dy)
        final_yaw = math.remainder(target[2] - yaw, 2 * math.pi)
        pos_limit = limits['chassis_position_m']
        yaw_limit = limits['chassis_yaw_rad']
        speed = 0.0
        if distance <= pos_limit:
            self.phase = 'final-yaw'
            steering = final_yaw
            error = abs(steering) / yaw_limit
        else:
            bearing = math.atan2(self.direction * dy, self.direction * dx)
            steering = math.remainder(bearing - yaw, 2 * math.pi)
            # Hysteresis avoids switching repeatedly between turning and driving.
            if abs(steering) > (.25 if self.phase == 'drive' else .10):
                self.phase = 'turn'
                error = abs(steering) / yaw_limit
            else:
                self.phase = 'drive'
                error = distance / pos_limit
                speed = self.direction * min(.10, distance) * math.cos(steering)
        turn = max(-.25, min(.25, 2 * steering))
        def slew(previous, requested, rate):
            return previous + max(-rate * ALIGN_PERIOD, min(rate * ALIGN_PERIOD, requested - previous))
        self.velocity = ChassisVelocity(vel_x=slew(self.velocity.vel_x, speed, .10) if speed else 0.0,
                                        vel_yaw=slew(self.velocity.vel_yaw, turn, .25))
        return self.phase, error


def project_pose(limits, name, values):
    position = _checked_vector(values[:3])
    q = _checked_vector(values[3:])
    scale = max(map(abs, q))
    if not scale:
        raise ValueError(f'{name}: zero quaternion has no recorded orientation')
    unit = [x / scale for x in q]
    norm = math.hypot(*unit)
    bounded = limits.clamp('waist_end_pose' if name == 'waist_end_pose' else 'arm_end_pose',
                           position + [x / norm for x in unit])
    validate_alignment_pose(limits, name, bounded)
    return bounded


def plan_recording(data, model, mode, command_limits):
    data, stats = prepare_joint_commands(data, model, mode, limits=command_limits)
    if mode == 'end_pose':
        frames = []
        changed = 0
        for frame in data['frames']:
            obs = frame.get('observation', {})
            updates = {}
            for name in ('left_arm_end_pose', 'right_arm_end_pose', 'waist_end_pose'):
                if name not in obs:
                    continue
                p, q = _start_pose(obs[name])
                bounded = project_pose(command_limits, name, p + q)
                if bounded != p + q:
                    updates[name] = {**obs[name], 'position': dict(zip('xyz', bounded[:3])),
                                     'orientation': dict(zip('xyzw', bounded[3:]))}
                    changed += 1
            frames.append({**frame, 'observation': {**obs, **updates}} if updates else frame)
        data = {**data, 'frames': frames}
        stats['adjusted_poses'] = changed
    return data, stats


def alignment_rates(model, name, size):
    rates = [.25] * size
    if name == 'lift_joint_states' or (name == 'waist_joint_states' and model == 'quanta_x3'):
        rates[0] = .04
    return rates


def validate_alignment_pose(limits, name, values):
    key = 'waist_end_pose' if name == 'waist_end_pose' else 'arm_end_pose'
    if limits.clamp(key, values) != values or abs(math.hypot(*values[3:])-1.0) > .001:
        raise ValueError(f'{name}: invalid quaternion or pose outside SDK command limits')


def send_alignment_velocity(robot, velocity):
    vx, vy, wz = _checked_vector([velocity.vel_x, velocity.vel_y, velocity.vel_yaw])
    speed = math.hypot(vx, vy)
    if speed > .10:
        scale = math.nextafter(.10, 0.) / speed
        vx, vy = vx * scale, vy * scale
    command = ChassisVelocity(vel_x=vx, vel_y=vy, vel_yaw=max(-.25, min(.25, wz)))
    require(robot.chassis.set_velocity(command, timeout=.5), 'chassis alignment')


def _align_step(robot, name, current, target, model, ramp, joint_limits):
    dt = ALIGN_PERIOD * ramp
    delta = [b - a for a, b in zip(current, target)]
    if name == 'odometry':
        dx, dy = delta[:2]
        scale = min(1.0, 0.10 * ramp / max(math.hypot(dx, dy), 1e-12))
        yaw = current[2]
        omega = math.remainder(delta[2], 2 * math.pi)
        command = ChassisVelocity(vel_x=scale * (dx * math.cos(yaw) + dy * math.sin(yaw)),
                                  vel_y=scale * (dy * math.cos(yaw) - dx * math.sin(yaw)),
                                  vel_yaw=max(-.25 * ramp, min(.25 * ramp, omega)))
        send_alignment_velocity(robot, command)
        return
    if name == 'waist_end_pose':
        origin = project_pose(joint_limits, name, current)
        distance = math.dist(origin[:3], target[:3])
        remaining = .05 * dt - math.dist(origin[:3], current[:3])
        if remaining < 0:
            return  # Wait for the ramp to admit the first legal point.
        angle = _rotation_error(current[3:], target[3:])
        ratio = min(.25, remaining / distance if distance else .25, .25 * dt / angle if angle else .25)
        def pose(values):
            return {'position': dict(zip('xyz', values[:3])), 'orientation': dict(zip('xyzw', values[3:]))}
        interpolated = PoseTimeline([(0, pose(origin)), (1, pose(target))]).at(ratio)
        position, orientation = _start_pose(interpolated)
        validate_alignment_pose(joint_limits, name, position + orientation)
        goal = _pose_from_dict(interpolated)
        require(robot.waist.set_end_pose(goal, timeout=1.0), name)
        return

    rates = alignment_rates(model, name, len(current))
    origin = joint_limits.clamp(name, current)
    # Start the plan at the closest legal point. Reserve the displacement
    # from feedback to that point before spending this tick's movement budget.
    ratio = .25
    for a, c, goal, rate in zip(origin, current, target, rates):
        remaining = rate * dt - abs(a - c)
        if remaining < 0:
            return
        if goal != a:
            ratio = min(ratio, remaining / abs(goal - a))
    step = joint_limits.clamp(name, [a + ratio * (goal-a) for a, goal in zip(origin, target)])
    if name == 'head_joint_states':
        require(robot.head.set_pose(HeadPose(pitch=step[0], yaw=step[1]), timeout=1.0),
                f"{name}.SetPose(pitch={step[0]:.9g}, yaw={step[1]:.9g})")
    elif name == 'lift_joint_states':
        require(robot.lift.set_lift_position(LiftPosition(position=step[0]), timeout=1.0), name)
    elif name == 'waist_joint_states':
        require(robot.waist.set_joint_positions(JointPositions(positions=step), timeout=1.0), name)


def align_components(robot, first, model, limits, joint_limits):
    deadline = time.monotonic() + ALIGN_TIMEOUT
    # Move the mobile base and torso before checking their downstream arms.
    def order(name):
        return (0 if name == 'odometry' else 1 if name.startswith(('lift_', 'waist_')) else 2, name)
    for name in sorted(first.keys() - ARM_START_STREAMS, key=order):
        settle_limit = .25
        initial_samples, initial = read_start_state(robot, {name: first[name]}, limits, command_limits=joint_limits)
        differential = None
        if name == 'odometry' and model == 'quanta_x1':
            differential = DifferentialStartApproach(*initial_samples[name])
            settle_limit = 1.0
        if all(c['error'] <= c['limit'] * settle_limit for c in initial):
            continue
        started = last_progress = time.monotonic()
        best_by_phase = {}
        phase = name
        last_report = -math.inf
        settled = 0
        print(f"Aligning {name} to its recorded start", flush=True)
        try:
            while settled < 3:
                samples, checks = read_start_state(robot, {name: first[name]}, limits, command_limits=joint_limits)
                now = time.monotonic()
                error = max(c['error'] / c['limit'] for c in checks)
                progress_error = error
                detail = f"{name}: error/tolerance={error:.3f}"
                if differential:
                    current, target = samples[name]
                    previous_phase = phase
                    phase, progress_error = differential.update(current, target, limits)
                    if error <= settle_limit:
                        differential.velocity = ChassisVelocity()
                    detail = (f"{name} phase={phase} distance_m={math.dist(current[:2], target[:2]):.4f} "
                              f"yaw_error_rad={math.remainder(target[2]-current[2], 2*math.pi):.4f} "
                              f"cmd_vx={differential.velocity.vel_x:.3f} cmd_wz={differential.velocity.vel_yaw:.3f}")
                    if phase != previous_phase or now-last_report >= 1.0:
                        print(f"Aligning {detail}", flush=True)
                        last_report = now
                if progress_error < best_by_phase.get(phase, math.inf) - .02:
                    best_by_phase[phase], last_progress = progress_error, now
                if now >= deadline:
                    raise RuntimeError(f"{detail}: start alignment exceeded 90 s")
                if now - last_progress > 5:
                    raise RuntimeError(f"{detail}: stopped making progress for 5 s")
                if error <= settle_limit:
                    settled += 1
                    if name == 'odometry':
                        require(robot.chassis.set_velocity(ChassisVelocity(), timeout=.5), name)
                else:
                    settled = 0
                    if differential:
                        send_alignment_velocity(robot, differential.velocity)
                    else:
                        _align_step(robot, name, *samples[name], model, min(1.0, now-started+ALIGN_PERIOD), joint_limits)
                time.sleep(ALIGN_PERIOD)
        finally:
            if name == 'odometry':
                require(robot.chassis.set_velocity(ChassisVelocity(), timeout=.5), 'stop chassis after alignment')
    check_start_state(robot, first, limits, joint_limits)


def prepare_start(robot, first, model, mode, limits, joint_limits):
    samples, _ = read_start_state(robot, first, limits, command_limits=joint_limits)
    require(enter_sdk_mode(robot), "System.SetWorkMode")
    if needs_manipulator(first):
        control = (ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS if mode == 'joint_pos'
                   else ManipulatorControlMode.MANIPULATOR_END_POSE)
        require(robot.robot_control.set_manipulator_control_mode(
            ManipulatorControlModeParam(mode=control), timeout=3.0), "RobotControl.SetManipulatorControlMode")
    if model != 'desktop' and 'odometry' in first:
        require(robot.chassis.set_control_mode(ChassisControlModeParam(mode=ChassisControlMode.VELOCITY),
                                               timeout=3.0), "Chassis.SetControlMode")
    # Grippers use the first bounded SetPosition on the recorded timeline.
    align_components(robot, {name: first[name] for name in samples}, model, limits, joint_limits)


def control_head(robot, observation, warnings=None):
    check = warnings.check if warnings is not None else require
    state = observation.get("head_joint_states")
    values = finite((state or {}).get("positions", [])) if isinstance(state, dict) else []
    if values:
        check(robot.head.set_pose(HeadPose(pitch=values[0] if len(values) > 1 else 0.0, yaw=values[1] if len(values) > 1 else values[0]), timeout=1.0), "Head.SetPose")


def control_aux(robot, observation, model, end_pose=False, warnings=None):
    check = warnings.check if warnings is not None else require
    if model == "quanta_x1":
        state = observation.get("lift_joint_states")
        values = finite((state or {}).get("positions", [])) if isinstance(state, dict) else []
        if values:
            check(robot.lift.set_lift_position(LiftPosition(position=values[0]), timeout=1.0), "Lift.SetLiftPosition")
    elif model in ("quanta_x2", "quanta_x3"):
        state = observation.get("waist_joint_states")
        values = finite((state or {}).get("positions", [])) if isinstance(state, dict) else []
        if values and not end_pose:
            check(robot.waist.set_joint_positions(JointPositions(positions=values), timeout=1.0), "Waist.SetJointPositions")
        if end_pose:
            pose = observation.get("waist_end_pose")
            if isinstance(pose, dict) and pose.get("position") and pose.get("orientation"):
                check(robot.waist.set_end_pose(_pose_from_dict(pose), timeout=1.0), "Waist.SetEndPose")


def _pose_from_dict(value):
    position = value["position"]
    orientation = value["orientation"]
    return Pose(
        position=Point(x=float(position.get("x", 0.0)), y=float(position.get("y", 0.0)), z=float(position.get("z", 0.0))),
        orientation=Quaternion(x=float(orientation.get("x", 0.0)), y=float(orientation.get("y", 0.0)), z=float(orientation.get("z", 0.0)), w=float(orientation.get("w", 1.0))),
    )


def _send_chassis_target(controller, frame):
    if controller is not None:
        target = frame.get("observation", {}).get("odometry")
        if target:
            controller.set_target(target)


def replay_by_joint_positions(robot, data, speed=1.0, model=None, start_limits=None, command_limits=None):
    model = model or model_name(robot)
    if data.get("model") and data["model"] != model:
        raise ValueError("recorded model differs from the connected robot")
    command_limits = command_limits or JointLimits(model)
    data, joint_stats = plan_recording(data, model, "joint_pos", command_limits)
    print("Joint clamp plan: " + json.dumps(joint_stats), flush=True)
    first = first_replay_commands(data, 'joint_pos')
    if not first:
        print("Nothing to replay for the selected mode; no commands sent")
        return 0
    prepare_start(robot, first, model, "joint_pos", start_limits, command_limits)
    warnings = ReplayCommandWarnings()
    chassis = None
    if model != "desktop" and "odometry" in first:
        chassis = ChassisController(robot, warnings=warnings)
        chassis.start()
    frames = data.get("frames", [])
    started = time.monotonic()
    first_stamp = float(frames[0].get('timestamp', 0)) if frames else 0
    try:
        for index, frame in enumerate(frames):
            wait_until_frame(frame, first_stamp, started, speed)
            observation = frame.get("observation", {})
            _send_chassis_target(chassis, frame)
            for side in ("left", "right"):
                state = observation.get(f"{side}_arm_joint_states")
                values = finite((state or {}).get("positions", [])) if isinstance(state, dict) else []
                if values:
                    warnings.check(_arm(robot, side).set_joint_positions(values, deadline_ms=1000), f"{side.title()}Arm.SetJointPositions")
            control_aux(robot, observation, model, warnings=warnings)
            control_grippers(robot, observation, command_limits, warnings)
            control_head(robot, observation, warnings)
            if index % 10 == 0:
                print(f"Progress: {index + 1}/{len(frames)}", end="\r")
    finally:
        if chassis is not None:
            chassis.stop()
            chassis.join(timeout=1.0)
        rejected = warnings.summary()
    print(f"\nReplay completed in {time.monotonic() - started:.2f}s ({len(frames)} frames)")
    return rejected


def replay_by_end_pose(robot, data, speed=1.0, model=None, start_limits=None, command_limits=None):
    model = model or model_name(robot)
    if data.get("model") and data["model"] != model:
        raise ValueError("recorded model differs from the connected robot")
    command_limits = command_limits or JointLimits(model)
    data, joint_stats = plan_recording(data, model, "end_pose", command_limits)
    print("Joint clamp plan: " + json.dumps(joint_stats), flush=True)
    first = first_replay_commands(data, 'end_pose')
    if not first:
        print("Nothing to replay for the selected mode; no commands sent")
        return 0
    prepare_start(robot, first, model, "end_pose", start_limits, command_limits)
    warnings = ReplayCommandWarnings()
    chassis = None
    if model != "desktop" and "odometry" in first:
        chassis = ChassisController(robot, warnings=warnings)
        chassis.start()
    frames = data.get("frames", [])
    started = time.monotonic()
    first_stamp = float(frames[0].get('timestamp', 0)) if frames else 0
    try:
        for index, frame in enumerate(frames):
            wait_until_frame(frame, first_stamp, started, speed)
            observation = frame.get("observation", {})
            _send_chassis_target(chassis, frame)
            control_aux(robot, observation, model, end_pose=True, warnings=warnings)
            for side in ("left", "right"):
                value = observation.get(f"{side}_arm_end_pose")
                if isinstance(value, dict) and value.get("position") and value.get("orientation"):
                    warnings.check(_arm(robot, side).set_end_pose(_pose_from_dict(value), deadline_ms=1000), f"{side.title()}Arm.SetEndPose")
            control_grippers(robot, observation, command_limits, warnings)
            control_head(robot, observation, warnings)
            if index % 10 == 0:
                print(f"Progress: {index + 1}/{len(frames)}", end="\r")
    finally:
        if chassis is not None:
            chassis.stop()
            chassis.join(timeout=1.0)
        rejected = warnings.summary()
    print(f"\nReplay completed ({len(frames)} frames)")
    return rejected


def verify(robot, model="auto"):
    """Validate the replay dependencies without sending motion commands.

    Replay is deliberately an explicit, user-confirmed operation.  The
    aggregate example smoke test therefore checks the read-only model query
    and the generated command/message surface, while :func:`main` exercises
    the complete timestamped replay loop after the user supplies an episode
    and confirms motion.
    """
    detected = model_name(robot)
    if model not in ("auto", detected,
                     "ex001" if detected == "quanta_x1" else None,
                     "cx002" if detected == "quanta_x2" else None,
                     "desktop" if detected == "desktop" else None):
        raise RuntimeError(f"replay model mismatch: requested={model!r}, detected={detected!r}")
    # Construct representative messages to catch stale/generated API drift;
    # no command is sent to the robot by this check.
    ChassisVelocity(vel_x=0.0, vel_y=0.0, vel_yaw=0.0)
    JointPositions(positions=[])
    GripperPosition(position=0.0)
    HeadPose(pitch=0.0, yaw=0.0)
    print(f"Replay contract ready: model={detected}")


_sdk_mode_entered = False


def enter_sdk_mode(robot):
    """切到 SDK 模式并记录占用，退出时由 restore_idle_mode 交还应用。"""
    global _sdk_mode_entered
    result = robot.system.set_work_mode(
        RobotModeParam(mode=RobotWorkMode.SDK), timeout=5.0
    )
    _sdk_mode_entered = bool(getattr(result, "is_success", False))
    return result


def restore_idle_mode(robot):
    """只交还本示例占用的 SDK 模式：/application/task_info.type 回到 0。"""
    global _sdk_mode_entered
    if not _sdk_mode_entered:
        return
    _sdk_mode_entered = False
    try:
        robot.system.set_work_mode(
            RobotModeParam(mode=RobotWorkMode.IDLE), timeout=5.0
        )
    except Exception as error:  # 清理失败不能掩盖示例本身的错误
        print(f"WARN: failed to leave SDK mode: {error}")

@contextmanager
def replay_sdk_mode(robot):
    require(enter_sdk_mode(robot), "System.SetWorkMode")
    try:
        yield
    finally:
        restore_idle_mode(robot)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode_dir")
    parser.add_argument("--stationary-only", action="store_true", help="require constant joint targets matching live state and skip alignment")
    parser.add_argument("--executor", choices=("robot", "client"), default="robot", help="execute on the robot (default) or use legacy local replay")
    parser.add_argument("--alignment-timeout-s", type=int,
                        help="total alignment timeout in whole seconds (default: 120 s)")
    parser.add_argument("--alignment-speed", type=float,
                        help="alignment only, 0.1 to 1 (default: 1, use 0.5 for half speed). "
                             "Quanta X1 Pro at 1x: head 0.75 rad/s, lift 120 mm/s, base 0.30 m/s and 0.75 rad/s. "
                             "Example: --alignment-speed 0.5 --speed 1")
    parser.add_argument("--stream", action="append", help="select a recorded stream for server replay; repeat for multiple streams")
    parser.add_argument("--server", default="127.0.0.1:55051")
    parser.add_argument("--mode", choices=("joint_pos", "end_pose"), default="joint_pos")
    parser.add_argument("--speed", type=float, default=1.0, help="timed playback only (default: 1)")
    parser.add_argument("--no-confirm", action="store_true", help="skip general prompt; recorded arms require explicit confirmation")
    parser.add_argument("--dry-run", action="store_true", help="print per-stream replay counts without connecting to a robot")
    parser.add_argument("--start-check-config", type=Path, help="start tolerances for client execution or local checks")
    parser.add_argument("--check-only", action="store_true", help="read current state and check the recorded start without sending commands")
    parser.add_argument("--command-limits", type=Path, default=DEFAULT_CONFIG,
                        help="command bounds matching the connected device (default: bundled limits)")
    args = parser.parse_args(argv)
    if args.dry_run and args.check_only:
        parser.error("--dry-run and --check-only are mutually exclusive")
    if not math.isfinite(args.speed) or args.speed <= 0:
        parser.error("--speed must be finite and > 0")
    if args.alignment_timeout_s is not None:
        if not 1 <= args.alignment_timeout_s <= 0xFFFFFFFF:
            parser.error("--alignment-timeout-s must be an integer from 1 to 4294967295")
    if args.alignment_speed is not None and not 0.1 <= args.alignment_speed <= 1:
        parser.error("--alignment-speed must be a number from 0.1 to 1")
    if args.alignment_timeout_s is not None or args.alignment_speed is not None:
        if args.executor != "robot" or args.dry_run or args.check_only or args.stationary_only:
            parser.error("--alignment-timeout-s and --alignment-speed require robot replay with alignment enabled")
    if args.executor == "robot" and not (args.dry_run or args.check_only):
        if args.start_check_config is not None:
            parser.error("--start-check-config requires --executor client or a local check; sdk_server applies its own start tolerances")
        try:
            from . import robot_replay
        except ImportError:
            import robot_replay
        timings = robot_replay.ReplayTimings()
        robot = require(x2robot_sdk.connect(args.server, force_grpc=True), "connect")
        try:
            timings.finish('Connect to robot')
            exit_code = robot_replay.run(robot, args, timings)
        finally:
            require(robot.close(), "Robot.close")
        timings.finish('Close connection')
        timings.report()
        return exit_code
    if args.stationary_only:
        parser.error("--stationary-only requires robot execution")
    if args.stream:
        parser.error("--stream selects inputs for robot execution")
    start_limits = load_start_limits(args.start_check_config or Path(__file__).with_name("replay.conf"))
    data = load_episode_data(args.episode_dir)
    if args.dry_run:
        model = str(data.get('model', ''))
        data, joint_stats = plan_recording(data, model, args.mode, JointLimits(model, args.command_limits))
        print(json.dumps({'mode': args.mode, 'streams': replay_plan(data, args.mode),
                          'joint_clamp': joint_stats}, ensure_ascii=False, indent=2))
        return 0
    if not first_replay_commands(data, args.mode):
        print("Nothing to replay for the selected mode; no connection or commands needed")
        return 0
    robot = require(x2robot_sdk.connect(args.server, force_grpc=True), "connect")
    try:
        model = model_name(robot)
        recorded = str(data.get("model", model))
        print(f"Replay configuration: mode={args.mode}, speed={args.speed}x, model={model}, recorded={recorded}")
        if recorded != model:
            raise ValueError("recorded model differs from the connected robot")
        command_limits = JointLimits(model, args.command_limits)
        prepared, _ = plan_recording(data, model, args.mode, command_limits)
        first = first_replay_commands(prepared, args.mode)
        has_arms = show_arm_start_targets(first)
        if args.check_only:
            check_start_state(robot, first, start_limits, command_limits=command_limits)
            print("PASS: start check only; no motion commands sent")
            return 0
        if not args.no_confirm or has_arms:
            read_start_state(robot, first, start_limits, verbose=True, command_limits=command_limits)
            if has_arms:
                try:
                    answer = input("Are the recorded arms at the displayed start poses? "
                                   "Type yes to confirm and begin replay: ")
                except EOFError:
                    answer = ''
                if answer.strip() != 'yes':
                    print("Replay cancelled before motion.")
                    return 1
            else:
                input("Press Enter to align to the recorded start and replay (check clear travel and odometry origin; Ctrl+C to cancel)...")
        del prepared, first
        if args.mode == "joint_pos":
            rejected = replay_by_joint_positions(robot, data, args.speed, model, start_limits, command_limits)
        else:
            rejected = replay_by_end_pose(robot, data, args.speed, model, start_limits, command_limits)
        print(f"WARN: replay completed with {rejected} rejected commands" if rejected else "PASS: data replay")
        return 0
    except KeyboardInterrupt:
        print("\nReplay interrupted")
        return 0
    except Exception as error:
        print(f"FAIL: {error}")
        return 1
    finally:
        restore_idle_mode(robot)
        require(robot.close(), "Robot.close")


if __name__ == "__main__":
    raise SystemExit(main())
