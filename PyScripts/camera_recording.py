"""Bounded camera recording and a disk-backed last-minute replay.

Capture timestamps are host read times, not exposure times. AVI is MJPEG with
an average playback rate; the accompanying CSV is the authoritative timeline.
"""
import csv
from collections import deque
from dataclasses import dataclass
import json
import math
from pathlib import Path
import queue
import shutil
import struct
import threading
import time
import uuid

import cv2


DEFAULT_REPLAY_FPS = 200
DEFAULT_REPLAY_HISTORY_SEC = 60


INDEX_FIELDS = ["frame_id", "host_receive_monotonic_ns", "host_receive_unix_ns",
                "jpeg_offset", "jpeg_bytes"]


@dataclass(frozen=True)
class MjpegFrame:
    """A standalone camera JPEG that can be shared by preview and recorders."""
    jpeg: bytes
    width: int
    height: int

    @classmethod
    def from_capture(cls, frame):
        if (frame is None or frame.ndim not in (1, 2) or frame.dtype != 'uint8'
                or (frame.ndim == 2 and 1 not in frame.shape)):
            raise ValueError('相机没有返回压缩帧')
        data = frame.tobytes()
        if not data.startswith(b'\xff\xd8'):
            raise ValueError('缺少 JPEG 帧头')
        end = data.rfind(b'\xff\xd9')
        offset = 2
        width = height = 0
        huffman = False
        # Camera JPEG headers consist of length-delimited segments up to SOS.
        # Requiring a Huffman table keeps the saved stills standalone.
        while offset+3 < end and offset < 65536 and data[offset] == 255:
            marker = data[offset+1]
            length = int.from_bytes(data[offset+2:offset+4], 'big')
            if length < 2 or offset+2+length > end:
                break
            if marker == 0xC4:
                huffman = True
            if marker in (0xC0,0xC1,0xC2) and length >= 8:
                height = int.from_bytes(data[offset+5:offset+7], 'big')
                width = int.from_bytes(data[offset+7:offset+9], 'big')
            if marker == 0xDA:
                if width and height and huffman and offset+2+length < end:
                    return cls(data if end+2 == len(data) else data[:end+2], width, height)
                break
            offset += 2+length
        raise ValueError('相机帧不是完整的独立 JPEG')


def encode_jpeg(frame, quality):
    if isinstance(frame, MjpegFrame):
        return frame.jpeg
    ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        raise OSError("相机 JPEG 编码失败")
    return encoded.tobytes()


def _chunk(tag, data):
    return tag + struct.pack("<I", len(data)) + data + (b"\0" if len(data) % 2 else b"")


class MjpegAviWriter:
    """Mux already compressed JPEG frames without a second encode or FFmpeg CLI."""
    def __init__(self, path, width, height, fps=60):
        self.path = Path(path)
        self.width, self.height, self.fps = width, height, fps
        self.entries = []
        self.maximum = 0
        self.file = self.path.open("xb")
        try:
            header = self._header(0, 4)
            self.movi_tag_at = len(header) - 4
            self.file.write(header)
        except Exception:
            self.file.close()
            raise

    def _header(self, riff_size, movi_size):
        scale, rate = 1000, max(1, round(self.fps * 1000))
        avih = struct.pack("<14I", round(1e6 / self.fps), 0, 0, 0x10, len(self.entries),
                           0, 1, self.maximum, self.width, self.height, 0, 0, 0, 0)
        strh = struct.pack("<4s4sIHHIIIIIIIIhhhh", b"vids", b"MJPG", 0, 0, 0, 0,
                           scale, rate, 0, len(self.entries), self.maximum, 0xFFFFFFFF, 0,
                           0, 0, self.width, self.height)
        strf = struct.pack("<IiiHH4sIiiII", 40, self.width, self.height, 1, 24, b"MJPG",
                           self.width * self.height * 3, 0, 0, 0, 0)
        stream = _chunk(b"LIST", b"strl" + _chunk(b"strh", strh) + _chunk(b"strf", strf))
        header = _chunk(b"LIST", b"hdrl" + _chunk(b"avih", avih) + stream)
        return b"RIFF" + struct.pack("<I", riff_size) + b"AVI " + header + b"LIST" + struct.pack("<I", movi_size) + b"movi"

    def write(self, jpeg):
        if self.file.tell() + len(jpeg) + (len(self.entries)+1) * 16 > 0xFFFFFF00:
            raise OSError("AVI 达到 4 GiB 限制")
        at = self.file.tell()
        self.file.write(_chunk(b"00dc", jpeg))
        self.entries.append((at - self.movi_tag_at, len(jpeg)))
        self.maximum = max(self.maximum, len(jpeg))
        return at + 8

    def close(self, fps=None):
        if self.file.closed:
            return
        try:
            if fps is not None and math.isfinite(fps) and fps > 0:
                self.fps = fps
            end_movi = self.file.tell()
            index = b"".join(struct.pack("<4sIII", b"00dc", 0x10, at, size) for at, size in self.entries)
            self.file.write(_chunk(b"idx1", index))
            size = self.file.tell()
            self.file.seek(0)
            self.file.write(self._header(size - 8, end_movi - self.movi_tag_at))
            self.file.flush()
        finally:
            self.file.close()


class AsyncImageRecorder:
    """Save JPEGs or a timestamp-indexed MJPEG AVI on a worker with bounded RAM."""
    def __init__(self, directory, done=None, on_done=None, queue_size=16, quality=90, window=None):
        self.directory = Path(directory)
        self.queue = queue.Queue(queue_size)
        self.quality = quality
        self.window = window
        self.done = done if done is not None else threading.Event()
        self.done.clear()
        self.on_done = on_done
        self.lock = threading.Lock()
        self.active = True
        self.frames_saved = self.queue_drops = 0
        self.first_saved_ns = self.last_saved_ns = None
        self.error = None
        self.thread = threading.Thread(target=self._run, name="camera-images", daemon=True)
        self.thread.start()

    def submit(self, frame, wall_ns, mono_ns, frame_id):
        with self.lock:
            if not self.active or (self.window is not None and not self.window.contains(mono_ns)):
                return False
            try:
                self.queue.put_nowait((frame, wall_ns, mono_ns, frame_id))
                return True
            except queue.Full:
                self.queue_drops += 1
                return False

    def finish(self):
        with self.lock:
            self.active = False

    def status(self):
        with self.lock:
            span = (self.last_saved_ns-self.first_saved_ns)/1e9 if self.frames_saved>1 else 0
            return {"active": self.active, "frames_saved": self.frames_saved,
                    "saved_fps": (self.frames_saved-1)/span if span>0 else None,
                    "queue_drops": self.queue_drops, "queue_depth": self.queue.qsize(),
                    "error": self.error, "finalized": self.done.is_set()}

    def _run(self):
        avi = None
        try:
            # Capture/start-record holds only in-memory locks; mkdir may be slow.
            self.directory.mkdir(parents=True, exist_ok=True)
            with (self.directory / "frames.index.csv").open("x", newline="", encoding="utf-8") as file:
                writer = csv.writer(file)
                fields = INDEX_FIELDS + ["elapsed_ms"] if self.window is not None else INDEX_FIELDS[:3] + ["image_path"]
                writer.writerow(fields)
                while True:
                    with self.lock:
                        finished = not self.active and self.queue.empty()
                    if finished:
                        break
                    try:
                        frame, wall_ns, mono_ns, frame_id = self.queue.get(timeout=0.05)
                    except queue.Empty:
                        continue
                    jpeg = encode_jpeg(frame, self.quality)
                    if self.window is None:
                        filename = f"{wall_ns}.jpg"
                        (self.directory / filename).write_bytes(jpeg)
                        writer.writerow([frame_id, mono_ns, wall_ns, filename])
                    else:
                        width, height = (frame.width, frame.height) if isinstance(frame, MjpegFrame) else frame.shape[1::-1]
                        if avi is None:
                            avi = MjpegAviWriter(self.directory / "video.avi", width, height)
                        if (width, height) != (avi.width, avi.height):
                            raise OSError("录制期间右相机分辨率改变")
                        offset = avi.write(jpeg)
                        writer.writerow([frame_id, mono_ns, wall_ns, offset, len(jpeg),
                                         (mono_ns-self.window.bounds[0])/1e6])
                    with self.lock:
                        self.frames_saved += 1
                        if self.first_saved_ns is None:
                            self.first_saved_ns = mono_ns
                        self.last_saved_ns = mono_ns
                file.flush()
            if not self.frames_saved:
                self.error = "录制期间没有保存相机帧"
        except Exception as error:
            self.error = str(error)
        finally:
            with self.lock:
                self.active = False
            if avi is not None:
                try:
                    avi.close(self.status()["saved_fps"])
                except OSError as error:
                    self.error = self.error or str(error)
            # Release queued image references promptly on a write failure.
            while True:
                try:
                    self.queue.get_nowait()
                except queue.Empty:
                    break
            try:
                state = self.status()
                state["finalized"] = True
                (self.directory / "recording.json").write_text(json.dumps(state, ensure_ascii=False, indent=2), encoding="utf-8")
            except Exception as error:
                self.error = str(error)
            try:
                if self.on_done:
                    self.on_done(self.error)
            finally:
                self.done.set()


@dataclass
class Segment:
    video: Path
    index: Path
    first_ns: int
    last_ns: int
    width: int
    height: int
    bytes: int = 0
    frames: int = 0
    pins: int = 0


class ReplaySnapshot:
    def __init__(self, start_ns, end_ns):
        self.start_ns, self.end_ns = start_ns, end_ns
        self.ready = threading.Event()
        self.segments = []
        self.error = None
        self.cancelled = False
        self.released = False


class DiskReplayBuffer:
    def __init__(self, cache_root, history_sec=DEFAULT_REPLAY_HISTORY_SEC, segment_sec=2, max_bytes=1024**3,
                 queue_size=16, quality=80, min_free_bytes=128*1024**2):
        self.cache_root = Path(cache_root)
        self.cache_dir = None
        self.history_ns = int(history_sec * 1e9)
        self.segment_ns = int(segment_sec * 1e9)
        self.max_bytes, self.quality, self.min_free_bytes = max_bytes, quality, min_free_bytes
        self.queue = queue.Queue(queue_size)
        self.pending_releases = queue.SimpleQueue()
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.enabled = False
        self.fps = float(DEFAULT_REPLAY_FPS)
        self.next_due_ns = None
        self.input_frames = self.rate_skips = self.queue_drops = self.frames_saved = 0
        self.error = None
        self.segments = []
        self.current = self.writer = self.index_file = self.index_writer = None
        self.thread = None
        self.limited_by_bytes = False
        self.busy_drops = 0
        self.recent_saved = deque(maxlen=480)
        self.last_status = {"enabled": False, "target_fps": self.fps, "buffered_sec": 0,
                            "history_sec": history_sec, "frames_saved": 0, "cached_frames": 0,
                            "cache_bytes": 0, "queue_drops": 0, "busy_drops": 0,
                            "rate_skips": 0, "queue_depth": 0, "saved_fps": None, "error": None}

    def enable(self, enabled, fps=DEFAULT_REPLAY_FPS):
        if not math.isfinite(fps) or not 1 <= fps <= 240:
            raise ValueError("回放录制帧率需为1～240")
        if not self.lock.acquire(timeout=.05):
            raise RuntimeError("回放磁盘正忙，请稍后重试")
        try:
            if enabled and self.stop_event.is_set():
                raise RuntimeError("相机回放已关闭，请重启后台")
            if enabled and self.error:
                raise RuntimeError(f"回放存储已失败，请重启后台：{self.error}")
            if enabled and self.thread is None:
                self.cache_dir = self.cache_root / uuid.uuid4().hex
                self.thread = threading.Thread(target=self._run, name="camera-replay", daemon=True)
                self.thread.start()
            if not self.enabled or fps != self.fps:
                self.next_due_ns = None
                self.recent_saved.clear()
            self.fps = fps
            self.enabled = enabled
        finally:
            self.lock.release()

    def submit(self, frame, wall_ns, mono_ns, frame_id):
        # A slow disk operation must not hold the camera's capture thread.
        if not self.enabled:
            return False
        if not self.lock.acquire(blocking=False):
            self.busy_drops += 1
            return False
        try:
            if not self.enabled or self.error or self.stop_event.is_set():
                return False
            self.input_frames += 1
            if self.next_due_ns is not None and mono_ns < self.next_due_ns:
                self.rate_skips += 1
                return False
            period = round(1e9 / self.fps)
            if self.next_due_ns is None:
                self.next_due_ns = mono_ns + period
            else:
                self.next_due_ns += max(1, (mono_ns - self.next_due_ns) // period + 1) * period
            try:
                self.queue.put_nowait(("frame", (frame, wall_ns, mono_ns, frame_id)))
                return True
            except queue.Full:
                self.queue_drops += 1
                return False
        finally:
            self.lock.release()

    def status(self):
        if not self.lock.acquire(blocking=False):
            return {**self.last_status, "busy": True, "busy_drops": self.busy_drops}
        try:
            parts = self.segments + ([self.current] if self.current else [])
            now = time.monotonic_ns()
            cutoff = now - self.history_ns
            valid = [part for part in parts if part.last_ns >= cutoff and part.frames]
            first = max(cutoff, valid[0].first_ns) if valid else None
            last = valid[-1].last_ns if valid else None
            span = max(0, (last - first) / 1e9) if first is not None else 0
            recent = [stamp for stamp in self.recent_saved if now-1_000_000_000<=stamp<=now]
            saved_fps = ((len(recent)-1)*1e9/(recent[-1]-recent[0])
                         if len(recent)>1 and recent[-1]-recent[0]>=200_000_000 else None)
            result = {"enabled": self.enabled, "target_fps": self.fps,
                    "saved_fps": saved_fps,
                    "buffered_sec": span, "history_sec": self.history_ns / 1e9,
                    "frames_saved": self.frames_saved, "cached_frames": sum(p.frames for p in valid),
                    "cache_bytes": sum(p.bytes for p in parts), "max_cache_bytes": self.max_bytes,
                    "queue_depth": self.queue.qsize(), "queue_capacity": self.queue.maxsize,
                    "queue_drops": self.queue_drops, "rate_skips": self.rate_skips,
                    "limited_by_bytes": self.limited_by_bytes, "error": self.error,
                    "busy_drops": self.busy_drops}
            self.last_status = result
            return dict(result)
        finally:
            self.lock.release()

    def snapshot(self, end_ns):
        request = ReplaySnapshot(end_ns - self.history_ns, end_ns)
        if not self.lock.acquire(timeout=.05):
            raise RuntimeError("回放磁盘正忙，请稍后再次保存")
        try:
            if self.thread is None or self.error or self.stop_event.is_set():
                raise RuntimeError(self.error or "尚未开启相机回放缓冲")
            try:
                self.queue.put_nowait(("snapshot", request))
            except queue.Full:
                raise RuntimeError("回放写盘队列繁忙，请稍后再次保存") from None
        finally:
            self.lock.release()
        if not request.ready.wait(15):
            request.cancelled = True
            # The worker may be stuck in a disk syscall while holding its lock.
            # Let it release any pins when it resumes, without blocking this timeout.
            self.pending_releases.put(request)
            raise RuntimeError("等待回放片段完成超时")
        if request.error:
            raise RuntimeError(request.error)
        return request

    def release(self, snapshot):
        if not self.lock.acquire(blocking=False):
            self.pending_releases.put(snapshot)
            return
        try:
            self._release_locked(snapshot)
            self._prune(time.monotonic_ns())
            if self.stop_event.is_set() and self.writer is None:
                self._discard_closed()
        finally:
            self.lock.release()

    def _release_locked(self, snapshot):
        if not snapshot.released:
            for part in snapshot.segments:
                part.pins -= 1
            snapshot.released = True

    def _drain_releases(self):
        while True:
            try:
                self._release_locked(self.pending_releases.get_nowait())
            except queue.Empty:
                return

    def _delete_segment(self, part):
        # Each buffer owns one UUID directory; never touch saved exports or other runs.
        for path in (part.video, part.index):
            if path.resolve().parent != self.cache_dir.resolve():
                raise RuntimeError("拒绝删除缓存目录之外的文件")
            path.unlink(missing_ok=True)
        self.segments.remove(part)

    def _discard_closed(self):
        for part in list(self.segments):
            if not part.pins:
                self._delete_segment(part)
        if self.cache_dir and self.cache_dir.exists() and not any(self.cache_dir.iterdir()):
            self.cache_dir.rmdir()

    def _prune(self, now_ns):
        total = sum(part.bytes for part in self.segments) + (self.current.bytes if self.current else 0)
        for part in list(self.segments):
            if part.pins:
                continue
            too_old = part.last_ns < now_ns - self.history_ns
            over_budget = total > self.max_bytes
            if not too_old and not over_budget:
                continue
            if over_budget and not too_old:
                self.limited_by_bytes = True
            self._delete_segment(part)
            total -= part.bytes

    def _open_segment(self, width, height, mono_ns):
        if shutil.disk_usage(self.cache_dir).free < self.min_free_bytes:
            raise OSError("磁盘剩余空间不足，回放已停止；请清理已保存录像")
        stem = uuid.uuid4().hex
        self.current = Segment(self.cache_dir / (stem + ".avi"), self.cache_dir / (stem + ".csv"),
                               mono_ns, mono_ns, width, height)
        self.writer = MjpegAviWriter(self.current.video, width, height, self.fps)
        self.index_file = self.current.index.open("x", newline="", encoding="utf-8")
        self.index_writer = csv.writer(self.index_file)
        self.index_writer.writerow(INDEX_FIELDS)

    def _close_segment(self):
        if self.writer is None:
            return
        part = self.current
        span = (part.last_ns - part.first_ns) / 1e9
        try:
            self.writer.close((part.frames - 1) / span if part.frames > 1 and span else self.fps)
        finally:
            if self.index_file:
                self.index_file.close()
        part.bytes = part.video.stat().st_size + part.index.stat().st_size
        self.segments.append(part)
        self.current = self.writer = self.index_file = self.index_writer = None

    def _run(self):
        try:
            self.cache_root.mkdir(parents=True, exist_ok=True)
            self.cache_dir.mkdir()
            while not self.stop_event.is_set() or not self.queue.empty():
                with self.lock:
                    self._drain_releases()
                try:
                    kind, item = self.queue.get(timeout=0.1)
                except queue.Empty:
                    with self.lock:
                        if not self.enabled:
                            self._close_segment()
                        self._prune(time.monotonic_ns())
                    continue
                if kind == "snapshot":
                    try:
                        with self.lock:
                            if item.cancelled:
                                continue
                            self._close_segment()
                            item.segments = [part for part in self.segments
                                             if part.last_ns >= item.start_ns and part.first_ns <= item.end_ns]
                            for part in item.segments:
                                part.pins += 1
                            if item.cancelled:
                                self._release_locked(item)
                        if not item.segments:
                            item.error = "回放窗口内没有相机帧；请先开启回放并等待画面"
                    except Exception as error:
                        item.error = str(error)
                        raise
                    finally:
                        item.ready.set()
                    continue
                frame, wall_ns, mono_ns, frame_id = item
                jpeg = encode_jpeg(frame, self.quality)
                if isinstance(frame, MjpegFrame):
                    width, height = frame.width, frame.height
                else:
                    height, width = frame.shape[:2]
                with self.lock:
                    if self.current and (mono_ns - self.current.first_ns >= self.segment_ns or
                                         (width, height) != (self.current.width, self.current.height)):
                        self._close_segment()
                    if not self.current:
                        self._open_segment(width, height, mono_ns)
                    offset = self.writer.write(jpeg)
                    self.index_writer.writerow([frame_id, mono_ns, wall_ns, offset, len(jpeg)])
                    self.current.last_ns = mono_ns
                    self.current.frames += 1
                    self.current.bytes += len(jpeg) + 100
                    self.frames_saved += 1
                    self.recent_saved.append(mono_ns)
                    self._prune(mono_ns)
        except Exception as error:
            with self.lock:
                self.error = str(error)
                self.enabled = False
            while True:
                try:
                    kind, item = self.queue.get_nowait()
                    if kind == "snapshot":
                        item.error = self.error
                        item.ready.set()
                except queue.Empty:
                    break
        finally:
            with self.lock:
                try:
                    self._drain_releases()
                    self._close_segment()
                    if self.stop_event.is_set():
                        self._discard_closed()
                except Exception as error:
                    self.error = str(error)

    def close(self):
        # Never wait on a lock held by a hung filesystem operation before join's timeout.
        self.enabled = False
        self.stop_event.set()
        if self.thread:
            self.thread.join(timeout=3)
            if not self.thread.is_alive():
                def cleanup():
                    with self.lock:
                        self._drain_releases()
                        self._discard_closed()
                worker = threading.Thread(target=cleanup, name='replay-cleanup', daemon=True)
                worker.start()
                worker.join(timeout=3)


def export_replay(buffer, snapshot, directory, name):
    """Copy JPEG packets inside the requested time window to a standalone AVI."""
    directory = Path(directory)
    video_path, index_path = directory / f"{name}.avi", directory / f"{name}.index.csv"
    partial = directory / f"{name}.avi.part"
    muxer = None
    first = last = None
    count = 0
    try:
        directory.mkdir(parents=True, exist_ok=True)
        with index_path.open("x", newline="", encoding="utf-8") as output:
            writer = csv.writer(output)
            writer.writerow(["video_frame", "frame_id", "host_receive_monotonic_ns", "host_receive_unix_ns", "elapsed_sec"])
            for part in snapshot.segments:
                with part.index.open(newline="", encoding="utf-8") as index, part.video.open("rb") as source:
                    for row in csv.DictReader(index):
                        stamp = int(row["host_receive_monotonic_ns"])
                        if not snapshot.start_ns <= stamp <= snapshot.end_ns:
                            continue
                        if muxer is None:
                            muxer = MjpegAviWriter(partial, part.width, part.height, buffer.fps)
                            first = stamp
                        if (part.width, part.height) != (muxer.width, muxer.height):
                            raise RuntimeError("回放期间图像尺寸改变，请分开保存")
                        source.seek(int(row["jpeg_offset"]))
                        jpeg = source.read(int(row["jpeg_bytes"]))
                        if len(jpeg) != int(row["jpeg_bytes"]):
                            raise OSError("缓存片段不完整")
                        muxer.write(jpeg)
                        writer.writerow([count, row["frame_id"], stamp, row["host_receive_unix_ns"], (stamp - first) / 1e9])
                        count += 1
                        last = stamp
        if not count:
            raise RuntimeError("请求的时间范围内没有相机帧")
        span = (last - first) / 1e9
        fps = (count - 1) / span if count > 1 and span else buffer.fps
        muxer.close(fps)
        partial.replace(video_path)
        return {"video": video_path.name, "index": index_path.name, "frames": count,
                "coverage_sec": span, "first_monotonic_ns": first, "last_monotonic_ns": last,
                "playback_fps": fps, "requested_window_sec": buffer.history_ns / 1e9,
                "playback_timing": "constant average FPS; use index CSV for exact host read timestamps",
                "buffer_stats": buffer.status()}
    finally:
        try:
            if muxer is not None:
                muxer.close()
        finally:
            buffer.release(snapshot)
