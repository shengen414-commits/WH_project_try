"""Asynchronous control logs on the same monotonic timeline as the right camera."""
import csv
import json
import queue
import re
import threading
import time


TRACE_PREFIX = '[FLOG],'
FIELDS = (
    'elapsed_ms', 'host_receive_monotonic_ns', 'host_receive_unix_ns',
    'esp32_sample_elapsed_ms', 'clock_uncertainty_ms', 'session_id', 'sequence', 'esp32_ms',
    'target_speed_m_s', 'firmware_requested_speed_m_s', 'route_target_speed_m_s',
    'speed_setpoint_m_s', 'actual_speed_m_s', 'servo_pwm_us', 'esc_pwm_us',
    'lateral_error_m', 'heading_error_rad', 'yaw_rate_rad_s',
    'active', 'ready', 'route_valid', 'vision_fresh', 'vision_lost', 'line_usable',
    'vision_confirming', 'degraded', 'fault', 'reason',
)


def decode_trace(line):
    fields = line.split(',')
    if len(fields) != 15 or fields[0] != '[FLOG]' or not re.fullmatch(r'[A-Za-z0-9_-]{1,40}', fields[-1]):
        return None
    if any(not re.fullmatch(r'-?[0-9]{1,10}', item) for item in fields[1:-1]):
        return None
    values = [int(item) for item in fields[1:-1]]
    session, sequence, stamp, request, target, setpoint, speed, servo, esc, lateral, heading, yaw, flags = values
    if (not 1 <= session <= 0xffffffff or not 0 <= sequence <= 0xffffffff or not 0 <= stamp <= 0xffffffff
            or any(not 0 <= v <= 800 for v in (request, target, setpoint))
            or not 500 <= servo <= 2500 or not 500 <= esc <= 2500 or not 0 <= flags <= 511):
        return None
    return values, fields[-1]


class RecordingWindow:
    """Published once after both writers are attached, closed once on stop."""
    def __init__(self):
        self.bounds = None
        self.closed = threading.Event()
        self.reason = None

    def start(self, now_ns):
        self.bounds = (now_ns, None)

    def stop(self, now_ns, reason):
        if self.bounds is not None and not self.closed.is_set():
            started, _ = self.bounds
            self.bounds = (started, now_ns)
            self.reason = reason
            self.closed.set()

    def contains(self, ns):
        bounds = self.bounds
        return bounds is not None and bounds[0] <= ns and (bounds[1] is None or ns < bounds[1])


class FusionRecording:
    def __init__(self, directory, with_camera):
        self.directory = directory
        self.directory.mkdir(parents=True, exist_ok=False)
        self.with_camera = with_camera
        self.window = RecordingWindow()
        self.queue = queue.Queue(512)
        self.lock = threading.Lock()
        self.accepting = True
        self.writer_done = threading.Event()
        self.done = threading.Event()
        self.rows = self.queue_drops = self.sequence_gaps = 0
        self.last_sequence = None
        self.error = None
        self.lifecycle = 'starting'
        self.camera_status = None
        file = (directory / 'fusion_control.csv').open('x', newline='', encoding='utf-8')
        threading.Thread(target=self._write, args=(file,), name='fusion-log', daemon=True).start()

    def submit(self, trace, rx_ns, unix_ns, operator_target, sample_ns, uncertainty):
        with self.lock:
            if not self.accepting or not self.window.contains(rx_ns):
                return
            try:
                self.queue.put_nowait((trace, rx_ns, unix_ns, operator_target, sample_ns, uncertainty))
            except queue.Full:
                self.queue_drops += 1

    def finish(self):
        with self.lock:
            self.accepting = False

    def _write(self, file):
        try:
            with file:
                writer = csv.writer(file)
                writer.writerow(FIELDS)
                while True:
                    with self.lock:
                        if not self.accepting and self.queue.empty():
                            break
                    try:
                        item = self.queue.get(timeout=.05)
                    except queue.Empty:
                        continue
                    self._write_row(writer, *item)
        except (OSError, csv.Error) as exc:
            self.error = str(exc)
        finally:
            self.finish()
            self.writer_done.set()

    def _write_row(self, writer, trace, rx_ns, unix_ns, operator_target, sample_ns, uncertainty):
        values, reason = trace
        session, seq, stamp, request, target, setpoint, speed, servo, esc, lateral, heading, yaw, flags = values
        start_ns = self.window.bounds[0]
        active, ready, route_valid, vision_fresh, line, confirming, degraded, fault, estimated = (
            int(bool(flags & (1 << bit))) for bit in range(9))
        writer.writerow((
            (rx_ns-start_ns)/1e6, rx_ns, unix_ns,
            (sample_ns-start_ns)/1e6 if sample_ns is not None else None, uncertainty, session, seq, stamp,
            operator_target, request/1000, target/1000, setpoint/1000, speed/1000 if estimated else None,
            servo, esc, lateral/1000 if route_valid else None, heading/1000 if route_valid else None,
            yaw/1000 if estimated else None, active, ready, route_valid, vision_fresh,
            int(not vision_fresh) if estimated else None, line, confirming, degraded, fault, reason,
        ))
        if self.last_sequence is not None and self.last_sequence[0] == session:
            step = (seq-self.last_sequence[1]) & 0xffffffff
            if 1 < step < 0x80000000:
                self.sequence_gaps += step-1
        self.last_sequence = session, seq
        self.rows += 1

    def status(self):
        bounds = self.window.bounds
        started, ended = bounds if bounds is not None else (None, None)
        return dict(status=self.lifecycle, session_id=self.directory.name, folder=str(self.directory),
                    with_camera=self.with_camera, rows=self.rows, queue_drops=self.queue_drops,
                    sequence_gaps=self.sequence_gaps, started_monotonic_ns=started,
                    stopped_monotonic_ns=ended,
                    elapsed_sec=max(0, (ended if ended is not None else time.monotonic_ns())-started)/1e9 if bounds else 0,
                    stop_reason=self.window.reason, message=self.error, right_camera=self.camera_status)

    def save_status(self):
        try:
            (self.directory / 'session.json').write_text(
                json.dumps(self.status(), ensure_ascii=False, indent=2), encoding='utf-8')
        except OSError as exc:
            self.error = self.error or str(exc)
            self.lifecycle = 'error'
        finally:
            self.done.set()
