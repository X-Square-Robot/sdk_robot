"""Package a Recording export and execute it in sdk_server."""
import argparse
from contextlib import ExitStack
import io
import json
import os
from pathlib import Path
import struct
import sys
import tarfile
import tempfile
import time
import uuid

from x2robot.geometry_msgs import PoseStamped
from x2robot.nav_msgs import Odometry
from x2robot.sensor_msgs import JointState
from x2robot.sdk import v2

try:
    from . import data_replay_example as example
except ImportError:
    # Both v1 and v2 examples ship a module named data_replay_example.
    import importlib.util
    spec = importlib.util.spec_from_file_location("recording_v2_replay", Path(__file__).with_name("data_replay_example.py"))
    example = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(example)


def _payload(name, observation):
    if name.endswith('joint_states'):
        return bytes(JointState(name=observation.get('names', []), position=observation['positions']))
    if name.endswith('_position'):
        return bytes(v2.GripperPosition(position=observation['position']))
    if name == 'odometry':
        return bytes(Odometry.from_dict({'header': {'frame_id': observation.get('frame_id', '')},
                                         'pose': {'pose': observation['pose']}}))
    return bytes(PoseStamped.from_dict({'header': {'frame_id': observation.get('frame_id', '')},
                                        'pose': {key: observation[key] for key in ('position', 'orientation')}}))


def _pose_dict(pose):
    return {'position': {k: getattr(pose.position, k) for k in ('x', 'y', 'z')},
            'orientation': {k: getattr(pose.orientation, k) for k in ('x', 'y', 'z', 'w')}}


def binary_frames(directory, mode, selected):
    """Read older C++ exports which have a model manifest and only stream files."""
    frames = []
    for path in sorted(directory.glob('stream_*.pb')):
        name = path.stem[len('stream_'):]
        if not example.replay_stream_applies(name, mode) or (selected and name not in selected):
            continue
        previous = -1
        with path.open('rb') as source:
            file_size = os.fstat(source.fileno()).st_size
            while header := source.read(12):
                if len(header) != 12:
                    raise ValueError(f'truncated frame header in {path.name}')
                stamp, size = struct.unpack('<QI', header)
                if stamp < previous:
                    raise ValueError(f'{path.name}: timestamp {stamp} precedes {previous}')
                if size > file_size - source.tell():
                    raise ValueError(f'{path.name}: record at byte {source.tell() - 12} declares {size} payload bytes past EOF')
                raw = source.read(size)
                if len(raw) != size:
                    raise ValueError(f'truncated frame in {path.name}')
                if name.endswith('joint_states'):
                    state = JointState.FromString(raw)
                    value = {'names': list(state.name), 'positions': list(state.position)}
                elif name.endswith('_position'):
                    value = {'position': v2.GripperPosition.FromString(raw).position}
                elif name == 'odometry':
                    odom = Odometry.FromString(raw)
                    value = {'pose': _pose_dict(odom.pose.pose), 'frame_id': odom.header.frame_id}
                else:
                    pose = PoseStamped.FromString(raw)
                    value = {**_pose_dict(pose.pose), 'frame_id': pose.header.frame_id}
                frames.append({'timestamp_ns': stamp, 'observation': {name: value}})
                previous = stamp
    return sorted(frames, key=lambda frame: frame['timestamp_ns'])


def make_package(source, destination, mode, streams=None, command_limits=example.DEFAULT_CONFIG):
    """Write a deterministic, uncompressed tar with integer-nanosecond SDK records."""
    source = Path(source)
    if source.is_file() and source.name == 'episode.json':
        source = source.parent
    with tempfile.TemporaryDirectory() as temp, ExitStack() as handles:
        scratch = Path(temp)
        if source.is_file() or (source.is_dir() and (source / 'metadata.yaml').exists()):
            sys.path.insert(0, str(Path(__file__).resolve().parents[4] / 'tools/rosbag_to_json_mp4'))
            try:
                from convert_rosbag import convert
                convert(source, scratch / 'export', replay_format='json', replay_only=True)
            finally:
                sys.path.pop(0)
            source = scratch / 'export/replay'
        if (source / 'replay/episode.json').exists():
            source = source / 'replay'
        episode = example.load_episode_data(source)
        model = episode['model']
        if not episode.get('frames'):
            episode['frames'] = binary_frames(source, mode, streams)
        if streams:
            selected = set(streams)
            episode['frames'] = [{**f, 'observation': {k: v for k, v in f['observation'].items() if k in selected}}
                                 for f in episode['frames']]
        limits = example.JointLimits(model, command_limits)
        data, _ = example.plan_recording(episode, model, mode, limits)
        first = example.first_replay_commands(data, mode)
        # Some models record both the scalar and the joint-state view of one gripper.
        for side in ('left', 'right'):
            if side + '_gripper_position' in first:
                first.pop(side + '_gripper_joint_states', None)
        if not first or (streams and set(streams) != first.keys()):
            raise ValueError('requested streams are missing or incompatible with replay mode')
        files, stats = {}, {}
        for frame in data['frames']:
            for name, observation in frame['observation'].items():
                if name not in first:
                    continue
                stamp = frame.get('timestamp_ns')
                if type(stamp) is not int or not 0 <= stamp < 2**64:
                    raise ValueError('recording needs a valid integer timestamp_ns on every motion frame')
                if name.endswith('_gripper_joint_states'):
                    limit_key = name.removesuffix('_joint_states') + '_position'
                    # Keep named joints in order for the server's profile-based selection.
                    positions = [limits.clamp(limit_key, [value])[0] for value in observation['positions']]
                    observation = {**observation, 'positions': positions}
                elif name.endswith('_gripper_position'):
                    position = limits.clamp(name, [observation['position']])[0]
                    observation = {**observation, 'position': position}
                if name not in files:
                    first[name] = observation
                    files[name] = handles.enter_context((scratch / ('stream_' + name + '.pb')).open('xb'))
                    stats[name] = dict(name=name, records=0, first_timestamp_ns=stamp, last_timestamp_ns=stamp)
                if stamp < stats[name]['last_timestamp_ns']:
                    raise ValueError('backwards timestamp in ' + name)
                payload = _payload(name, observation)
                files[name].write(struct.pack('<QI', stamp, len(payload)) + payload)
                stats[name]['records'] += 1
                stats[name]['last_timestamp_ns'] = stamp
        for writer in files.values():
            writer.flush()
        manifest = json.dumps(dict(version=1, model=model, mode=mode,
                                   odometry_origin_id=data.get('odometry_origin_id', '') if 'odometry' in first else '', streams=[stats[k] for k in sorted(stats)]),
                              separators=(',', ':')).encode()
        with tarfile.open(destination, 'x:', format=tarfile.PAX_FORMAT) as tar:
            entry = tarfile.TarInfo('manifest.json')
            entry.size = len(manifest)
            tar.addfile(entry, io.BytesIO(manifest))
            for name in sorted(files):
                path = Path(files[name].name)
                entry = tarfile.TarInfo(path.name)
                entry.size = path.stat().st_size
                with path.open('rb') as src:
                    tar.addfile(entry, src)
        return model, first


def _progress_text(status):
    message = f'Replay {status.state}'
    if status.state in {'RUNNING', 'COMPLETED', 'FAILED', 'CANCELLED'}:
        planned = sum(part.planned for part in status.parts)
        sent = sum(part.sent for part in status.parts)
        if planned:
            message += f'  {100 * sent // planned}%  ({sent}/{planned} commands sent)'
    return message


def wait_for(robot, task, states, timeout=None, *, show_progress=False):
    deadline = None if timeout is None else time.monotonic() + timeout
    last_state = None
    next_update = 0.0
    interactive = show_progress and sys.stderr.isatty()
    previous_width = 0
    try:
        while deadline is None or time.monotonic() < deadline:
            status = example.require(robot.replay.get_replay_status(task, timeout=5), 'GetReplayStatus')
            if interactive:
                now = time.monotonic()
                if status.state != last_state or (status.state == 'RUNNING' and now >= next_update):
                    line = _progress_text(status)
                    print('\r' + line.ljust(previous_width), end='', file=sys.stderr, flush=True)
                    previous_width = len(line)
                    last_state = status.state
                    next_update = now + 1.0
            elif show_progress and (status.state in states or status.state in {'FAILED', 'CANCELLED'}):
                print(_progress_text(status), file=sys.stderr, flush=True)
            if status.state in states:
                return status
            if status.state in {'FAILED', 'CANCELLED'}:
                raise RuntimeError(f'{status.state}: {status.error_message} ({status.cleanup_state})')
            time.sleep(.05)
        raise TimeoutError(f'replay {task.replay_id} exceeded its wait deadline')
    finally:
        if previous_width:
            print(file=sys.stderr, flush=True)


class ReplayTimings:
    def __init__(self):
        self.started = self.previous = time.perf_counter()
        self.rows = []

    def finish(self, name, detail=''):
        now = time.perf_counter()
        self.rows.append(f'  {name}  {now - self.previous:.3f} s{detail}')
        self.previous = now

    def report(self):
        print('Replay timing summary', *self.rows, f'  Total (including operator wait)  {self.previous - self.started:.3f} s',
              sep='\n', file=sys.stderr, flush=True)


def run(robot, args, timings=None):
    local_timings = timings is None
    if local_timings:
        timings = ReplayTimings()
    with tempfile.TemporaryDirectory() as temp, ExitStack() as session:
        root = Path(temp)
        source = args.episode_dir
        if source.startswith('recordings:'):
            source = root / 'recording.tar'
            example.require(robot.files.download_file(args.episode_dir, source), 'download closed recording')
            timings.finish('Download recording')
        trajectory = root / 'trajectory.tar'
        model, first = make_package(source, trajectory, args.mode, args.stream, args.command_limits)
        timings.finish('Read and package recording')
        caps = example.require(robot.replay.get_replay_capabilities(v2.ReplayCapabilityRequest()), 'GetReplayCapabilities')
        default_timeout = caps.default_alignment_timeout_s
        default_speed = caps.default_alignment_speed
        if args.alignment_timeout_s and not default_timeout:
            raise ValueError('this robot does not support --alignment-timeout-s')
        if args.alignment_speed and not default_speed:
            raise ValueError('this robot does not support --alignment-speed')
        if not args.stationary_only and default_timeout and default_speed:
            print(f'Alignment total timeout {args.alignment_timeout_s or default_timeout} s, '
                  f'alignment speed {args.alignment_speed or default_speed:g}x, playback speed {args.speed:g}x', flush=True)
        if model != caps.model or not first.keys() <= set(caps.streams):
            raise ValueError('robot model or supported streams differ from recording')
        arm = example.show_arm_start_targets(first)
        request_id = uuid.uuid4().hex
        timings.finish('Check capabilities and display start targets')
        receipt = example.require(robot.files.upload_file(trajectory, root_id='replay_uploads',
                                  relative_path=request_id + '.tar', request_id=request_id), 'UploadFile')
        timings.finish('Upload trajectory')
        prepared = example.require(robot.replay.prepare_replay(v2.PrepareReplayRequest(
            request_id=request_id, file_id=receipt.file_id, mode=args.mode, speed=args.speed)), 'PrepareReplay')
        task = v2.ReplayTaskRequest(replay_id=prepared.replay_id)
        print(f'replay_id={task.replay_id} file_id={receipt.file_id}', flush=True)
        try:
            ready = wait_for(robot, task, {'READY'})
            print(ready.to_json(), flush=True)
            timings.finish('Prepare trajectory to READY')
            if 'odometry' in first and not args.stationary_only:
                print('Chassis will align to the first recorded odometry pose, then follow the recorded path. '
                      'Check that the odometry coordinate system has not reset and the path is clear.', flush=True)
            if arm and input('Confirm the displayed arm starts (yes/no): ').strip().lower() != 'yes':
                raise ValueError('arm start declined')
            if not arm and not args.no_confirm:
                input('Press Enter to align and replay (Ctrl+C to cancel)...')
            if arm or not args.no_confirm:
                timings.finish('Wait for operator confirmation')
            if not args.stationary_only:
                session.enter_context(example.replay_sdk_mode(robot))
            if not args.stationary_only and example.needs_manipulator(first):
                control = (example.ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS if args.mode == 'joint_pos'
                           else example.ManipulatorControlMode.MANIPULATOR_END_POSE)
                example.require(robot.robot_control.set_manipulator_control_mode(
                    example.ManipulatorControlModeParam(mode=control), timeout=5), 'SetManipulatorControlMode')
            if not args.stationary_only and 'odometry' in first:
                example.require(robot.chassis.set_control_mode(example.ChassisControlModeParam(
                    mode=example.ChassisControlMode.VELOCITY), timeout=5), 'SetControlMode')
            if not args.stationary_only:
                timings.finish('Switch control modes')
            start = v2.StartReplayRequest(replay_id=task.replay_id, plan_digest=ready.plan_digest,
                                          confirm_start=arm, stationary_only=args.stationary_only)
            if args.alignment_timeout_s:
                start.alignment_timeout_s = args.alignment_timeout_s
            if args.alignment_speed:
                start.alignment_speed = args.alignment_speed
            example.require(robot.replay.start_replay(start), 'StartReplay')
            result = wait_for(robot, task, {'COMPLETED'}, show_progress=True)
            timings.finish('Start replay to COMPLETED',
                           f' (server start alignment {result.alignment_ns / 1e9:.3f} s, '
                           f'first-to-last command dispatch {result.dispatch_duration_ns / 1e9:.3f} s)')
            print(result.to_json(), flush=True)
        except BaseException:
            example.require(robot.replay.cancel_replay(task), 'CancelReplay')
            wait_for(robot, task, {'CANCELLED', 'FAILED', 'COMPLETED'}, 30)
            raise
    timings.finish('Clean up replay session')
    if local_timings:
        timings.report()
    return 0


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Build a server replay upload from a local SDK Recording export or rosbag')
    parser.add_argument('source')
    parser.add_argument('destination')
    parser.add_argument('--mode', choices=('joint_pos', 'end_pose'), default='joint_pos')
    parser.add_argument('--stream', action='append')
    parser.add_argument('--command-limits', type=Path, default=example.DEFAULT_CONFIG)
    args = parser.parse_args()
    make_package(args.source, args.destination, args.mode, args.stream, args.command_limits)
