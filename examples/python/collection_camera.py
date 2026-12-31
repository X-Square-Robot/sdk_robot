"""Decode all frames accepted by a recording, preserving their source clocks."""
from collections import deque
import io
import pickle
import re

from PIL import Image


class CameraDecoder:
    """One decoder per stream. Preview readers may drop frames, recorders cannot."""

    def __init__(self, *, bgr=False):
        self.bgr = bgr
        self.codec = None
        self.context = None
        self.pending = deque()
        self.probe = bytearray()
        self.started = False

    def feed(self, data, image_format, stamp):
        hint = (image_format or "").lower().replace(".", "")
        if "h265" in hint or "hevc" in hint:
            codec = "hevc"
        elif "h264" in hint or "avc" in hint:
            codec = "h264"
        elif "h26x" in hint:
            codec = self.codec
        else:
            yield from self.flush()
            with Image.open(io.BytesIO(data)) as image:
                yield stamp, image.convert("RGB")
            return

        if self.context is not None and self.codec != codec:
            yield from self.flush()
        self.pending.append((len(data), stamp))
        if self.context is None:
            try:
                import av
            except ImportError as error:
                raise RuntimeError(f"PyAV is required to decode {image_format!r}. Install 'av'.") from error
            if not codec or self.probe:
                # A generic H.26x stream can split even the Annex-B start code.
                self.probe.extend(data)
                if not codec:
                    for nalu in re.findall(b"\x00\x00\x01(.)", self.probe, re.DOTALL):
                        # Require the base-layer HEVC VPS header. 0x41 is
                        # also the common AVC non-IDR slice at mid-GOP join.
                        if nalu[0] == 0x40:
                            codec = "hevc"
                            break
                        if nalu[0] & 31 == 7:  # AVC SPS
                            codec = "h264"
                            break
                if not codec:
                    if len(self.probe) > 16 * 1024 * 1024:
                        raise ValueError("Missing H.26x parameter sets")
                    return
                data = bytes(self.probe)
                self.probe.clear()
            self.codec = codec
            self.context = av.CodecContext.create(codec, "r")
        yield from self._parse(data)

    def _parse(self, data):
        import av

        for packet in self.context.parse(data):
            # The parser can buffer a partial access unit, or emit several per
            # message. Use the first contributing byte's stamp for each unit.
            # PTS then follows the picture through decoder reordering (B frames).
            packet.pts = round(self.pending[0][1] * 1_000_000_000)
            remaining = packet.size
            while remaining:
                size, stamp = self.pending.popleft()
                if size > remaining:
                    self.pending.appendleft((size - remaining, stamp))
                remaining -= min(size, remaining)
            try:
                frames = self.context.decode(packet)
            except av.error.InvalidDataError:
                if self.started:
                    raise
                # Live subscriptions can start mid-GOP, before the first IDR.
                continue
            yield from self._images(frames)

    def _images(self, frames):
        for frame in frames:
            if frame.pts is None:
                raise ValueError("Decoded frame lost its source timestamp")
            self.started = True
            # The v2 spool encodes BGR directly so six camera workers do
            # not serialize RGB/PIL conversions and JPEG writes under the GIL.
            image = frame.to_ndarray(format="bgr24") if self.bgr else frame.to_image()
            yield frame.pts / 1_000_000_000, image

    def flush(self):
        if self.context is not None:
            yield from self._parse(b"")
            yield from self._images(self.context.decode(None))
            self.context = self.codec = None
            self.started = False
        self.pending.clear()
        self.probe.clear()


def write_frame(collector, camera, stamp, image):
    if isinstance(image, Image.Image):
        compressed = io.BytesIO()
        image.save(compressed, "JPEG", quality=collector.image_quality)
        payload = compressed.getvalue()
    else:
        import cv2
        ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, collector.image_quality])
        if not ok:
            raise ValueError(f"{camera}: JPEG encoding failed")
        payload = jpeg.tobytes()
    with collector.image_file_locks[camera]:
        spool = collector.image_temp_files[camera]
        pickle.dump((stamp, payload), spool)
        spool.flush()
