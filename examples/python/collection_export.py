"""Frame alignment and MP4 export shared by both SDK2 Python example APIs."""

from bisect import bisect_left
from datetime import datetime
import io
from itertools import pairwise
import json
import os
from pathlib import Path
import pickle
import shutil
import subprocess
from tempfile import TemporaryDirectory, TemporaryFile, mkdtemp

import numpy as np
from PIL import Image


def nearest_indices(timestamps, targets):
    """Return original frame indices, even when the camera clock moves backwards."""
    if not timestamps:
        return []
    order = range(len(timestamps))
    if any(a > b for a, b in pairwise(timestamps)):
        order = sorted(order, key=timestamps.__getitem__)
        timestamps = [timestamps[i] for i in order]
    result = []
    for target in targets:
        right = bisect_left(timestamps, target)
        # Exact matches select the first duplicate. A midpoint selects the
        # last frame on its left. This also advances past repeated timestamps.
        if right == len(timestamps) or (right and target - timestamps[right - 1] <= timestamps[right] - target):
            right -= 1
        result.append(order[right])
    return result


def nearest_values(samples, targets):
    if not hasattr(samples, "__getitem__"):
        samples = list(samples)
    indices = nearest_indices([row[0] for row in samples], targets)
    return [tuple(samples[i][1:]) if len(samples[i]) == 4 else samples[i][1] for i in indices]


def timestamp_interval(name, times, *, require_span, master=False):
    """Validate the master clock before computing duration or interpolating."""
    times = np.asarray(times, dtype=float)
    # Downstream converters require strictly increasing master frames.
    # Feedback may repeat a sample, provided the stream spans the episode.
    steps = np.diff(times)
    invalid_order = (steps <= 0).any() if master else (steps < 0).any()
    if (not times.size or not np.isfinite(times).all() or (times <= 0).any()
            or invalid_order or (require_span and times[0] == times[-1])):
        raise ValueError(f"{name}: unusable timestamps for {times.size} samples "
                         f"({times[:1]} .. {times[-1:]}). Check the source stamps.")
    return times[0], times[-1]


def interpolate_linear(samples, targets):
    """Keep measured samples intact. Interpolate only fields present at both ends."""
    if not samples:
        return []
    rows = sorted(samples, key=lambda row: row[0])
    times = [row[0] for row in rows]
    # NumPy would silently broadcast a single axis over a multi-axis vector.
    # Check all samples, including exact matches and missing optional fields.
    for column in range(1, len(rows[0])):
        shapes = {np.shape(row[column]) for row in rows if row[column] is not None}
        if len(shapes) > 1:
            raise ValueError(f"Inconsistent sample dimensions in column {column}: {shapes}")

    def blend(a, b, ratio):
        if a is None or b is None:
            return None
        a, b = np.asarray(a), np.asarray(b)
        return a + ratio * (b - a)

    result = []
    for target in targets:
        right = bisect_left(times, target)
        if right == len(rows) or (right and target == times[-1]):
            values = rows[-1][1:]
        elif not right or times[right] == target:
            values = rows[right][1:]
        else:
            left = right - 1
            ratio = (target - times[left]) / (times[right] - times[left])
            values = tuple(blend(a, b, ratio) for a, b in zip(rows[left][1:], rows[right][1:]))
        result.append(tuple(values) if len(values) == 3 else values[0])
    return result


def preserve_inputs(collector):
    # Detach even if the destination is full: stop_recording's finally block
    # must not unlink the only copy of a failed recording.
    paths = [*collector.image_temp_paths.values(), *collector.sensor_temp_paths.values()]
    collector.image_temp_paths.clear()
    collector.sensor_temp_paths.clear()
    try:
        recovery = mkdtemp(prefix="failed_", dir=collector.output_dir)
    except OSError as error:
        return f"cannot create recovery folder ({error}), original files: {paths}"
    unmoved = []
    for source in paths:
        if not source:
            continue
        try:
            shutil.move(source, recovery)
        except (OSError, shutil.Error):
            unmoved.append(source)
    return f"{recovery}, original paths not moved: {unmoved}" if unmoved else recovery


def export_videos(collector, episode, directory):
    """Every required camera must produce a non-empty video in staging."""
    names = episode.get("camera_name_mapping", {})
    indices = episode.get("image_index_mapping", {})
    videos = {}
    for stream in collector.camera_names:
        camera = names.get(stream, stream)
        output = directory / f"{camera}.mp4"
        try:
            if not collector._create_video_with_ffmpeg(
                collector.image_temp_paths[stream], indices[camera], str(output),
                collector.target_hz, len(episode["timestamps"])
            ) or not output.stat().st_size:
                raise RuntimeError("no valid video produced")
        except Exception as error:
            raise RuntimeError(f"Video export failed for {camera}: {error}") from error
        videos[camera] = output.name
    return videos


def write_json(path, data):
    """Replace the JSON only when all bytes have been written successfully."""
    with TemporaryDirectory(dir=path.parent) as temp:
        candidate = Path(temp) / path.name
        with open(candidate, "w", encoding="utf-8") as file:
            json.dump(data, file, indent=2, ensure_ascii=False)
            file.flush()
            os.fsync(file.fileno())
        candidate.replace(path)


def _save_raw_data(collector, sensor_data, episode_dir):
    """Persist pre-alignment raw streams into episode_xxxx/raw_data/.

    Copies the raw sensor/pose/joint/action temp files (exact, lossless,
    same `(timestamp, value)` pickle stream the collectors wrote) and writes
    a manifest.json describing each file. Camera frames are intentionally
    excluded (large, and already stored as video/images).

    Must run while the temp files still exist, i.e. after read-back and
    before _cleanup_temp_files(). episode_count is the index of the episode
    currently being saved (matches _save_episode).
    """
    try:
        raw_dir = episode_dir / "raw_data"
        raw_dir.mkdir(parents=True, exist_ok=True)

        def describe(records):
            if not records:
                return "empty"
            rec = records[0]
            if isinstance(rec, tuple) and len(rec) == 4:
                return "(timestamp, positions, velocities, efforts)"
            if isinstance(rec, tuple) and len(rec) == 2:
                val = rec[1]
                if isinstance(val, dict):
                    return f"(timestamp, dict[{', '.join(val.keys())}])"
                return f"(timestamp, {type(val).__name__})"
            return f"record_type={type(rec).__name__}"

        manifest = {
            "episode_id": collector.episode_count,
            "created": datetime.now().isoformat(),
            "note": "Pre-alignment raw streams. Each .pkl is a sequence of "
                    "pickled records; read with repeated pickle.load until EOF.",
            "files": {},
        }

        if collector._receipt_time_streams:
            manifest["receipt_time_fallback_streams"] = sorted(collector._receipt_time_streams)

        copied = 0
        complete = True
        for name, temp_path in collector.sensor_temp_paths.items():
            if not temp_path or not os.path.exists(temp_path):
                complete = False
                continue
            try:
                # A failed copy may leave a prefix. Readers open files by
                # name even when they are absent from the manifest.
                with TemporaryDirectory(dir=raw_dir) as temp:
                    pending = Path(temp) / f"{name}.pkl"
                    shutil.copy2(temp_path, pending)
                    pending.replace(raw_dir / pending.name)
                manifest["files"][f"{name}.pkl"] = {
                    "records": len(sensor_data.get(name, [])),
                    "record_format": describe(sensor_data.get(name, [])),
                }
                copied += 1
            except Exception as e:
                complete = False
                print(f"  ⚠️  Failed to copy raw data for {name}: {e}")

        write_json(raw_dir / "manifest.json", manifest)

        print(f"  Saved raw data: {copied} streams")
        return complete
    except Exception as e:
        # Never let raw-data saving break the main save flow
        print(f"  ⚠️  Failed to save raw data: {e}")
        return False


def save_episode(collector, episode_data, task):
    """Stage images, raw data and JSON together. Keep spools until registration."""
    final = collector.output_dir / f"episode_{collector.episode_count:04d}"
    print(f"Saving Episode {collector.episode_count} to {final}...")
    try:
        with TemporaryDirectory(dir=collector.output_dir) as temp:
            candidate = Path(temp) / final.name
            candidate.mkdir()
            episode = collector._write_episode(episode_data, task, candidate)
            raw_complete = True
            if "_raw_sensor_data" in episode_data:
                raw_complete = _save_raw_data(collector, episode_data["_raw_sensor_data"], candidate)
            write_json(candidate / "episode.json", episode)
            summary = {k: episode[k] for k in ("episode_id", "model", "task", "timestamp", "duration", "num_frames")}
            summary["path"] = final.name
            # A directory rename cannot clobber an existing non-empty episode.
            candidate.rename(final)
            episodes = collector.dataset_metadata["episodes"]
            episodes.append(summary)
            try:
                collector._save_metadata()
            except Exception:
                episodes.pop()
                final.rename(candidate)
                raise
    except Exception as error:
        location = preserve_inputs(collector)
        raise RuntimeError(f"Episode save failed: {error}. Recording inputs: {location}") from error

    if not raw_complete:
        print(f"Raw export incomplete. Recording inputs: {preserve_inputs(collector)}")
    print(f"✓ Episode {episode['episode_id']} has been saved ({episode['num_frames']} frames)")
    return {
        "episode_id": episode["episode_id"],
        "episode_dir": str(final),
        "episode_json": str(final / "episode.json"),
        "num_frames": episode["num_frames"],
        "duration": episode["duration"],
    }


def _load_images(source):
    images = []
    while True:
        try:
            _, frame = pickle.load(source)
        except EOFError:
            return images
        if isinstance(frame, bytes):
            frame = Image.open(io.BytesIO(frame))
        if isinstance(frame, Image.Image) and frame.mode != "RGB":
            frame = frame.convert("RGB")
        images.append(frame)


def _jpeg(image):
    if isinstance(image, np.ndarray):
        image = Image.fromarray(image)
    if image.mode != "RGB":
        image = image.convert("RGB")
    buffer = io.BytesIO()
    image.save(buffer, format="JPEG", quality=95)
    return buffer.getvalue()


def _aligned_jpegs(images, indices):
    first = images[0]
    size = (first.shape[1], first.shape[0]) if isinstance(first, np.ndarray) else first.size
    black = _jpeg(Image.new("RGB", size))
    # Normalize Python's negative frame indices before counting last uses.
    count = len(images)
    indices = [i % count if -count <= i < count else None for i in indices]
    last_use = {index: pos for pos, index in enumerate(indices)}
    for i in range(count):
        if i not in last_use:
            images[i] = None
    for pos, index in enumerate(indices):
        if index is None:
            print(f"Warning: frame {pos} index out of range, using black frame")
            yield black
            continue
        frame = images[index]
        if not isinstance(frame, bytes):
            frame = _jpeg(frame)
        images[index] = None if pos == last_use[index] else frame
        yield frame


def _encode_video(images, indices, output_path, fps):
    command = [
        "ffmpeg", "-hide_banner", "-loglevel", "error", "-r", str(fps), "-f", "image2pipe", "-vcodec", "mjpeg",
        "-pix_fmt", "yuvj420p", "-i", "-", "-c:v", "libx264", "-pix_fmt",
        "yuv420p", "-preset", "medium", "-crf", "23", "-y", output_path,
    ]
    # A long encode can fill a stderr pipe before ffmpeg reads the next frame.
    with TemporaryFile() as errors, subprocess.Popen(
        command, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=errors
    ) as process:
        try:
            with process.stdin as pipe:
                for jpeg in _aligned_jpegs(images, indices):
                    pipe.write(jpeg)
            status = process.wait(timeout=60)
        except BrokenPipeError:
            status = process.wait(timeout=60)
            if not status:
                raise OSError("ffmpeg closed its input before all frames were written")
        finally:
            if process.poll() is None:
                process.kill()
        if status:
            errors.seek(max(0, errors.tell() - 2000))
            raise OSError(f"ffmpeg failed ({status}): {errors.read().decode(errors='replace')}")


def create_video_with_ffmpeg(temp_path, indices, output_path, fps, expected_frames):
    """Encode the selected source frames in target order, including repeated frames."""
    if not indices:
        print("Cannot export video without frame indices")
        return False
    if len(indices) != expected_frames:
        print(f"Video frame count mismatch: mapped {len(indices)}, expected {expected_frames}")
        return False
    try:
        with open(temp_path, "rb") as source:
            images = _load_images(source)
        if not images or not isinstance(images[0], (Image.Image, np.ndarray)):
            print("Cannot determine video size from first frame")
            return False
        print(f"    Loaded {len(images)} original images, need to align to {expected_frames} frames")
        output = Path(output_path)
        with TemporaryDirectory(dir=output.parent) as staging:
            candidate = Path(staging) / output.name
            _encode_video(images, indices, candidate, fps)
            candidate.replace(output)
        print(f"    Successfully written {len(indices)}/{expected_frames} frames")
    except Exception as error:
        print(f"Failed to create video: {error}")
        return False
    return True
