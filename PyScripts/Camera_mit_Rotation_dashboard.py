import os
# Keep tiny vision fits/filters from launching competing math worker pools.
# Respect explicit numerical-library settings made by the operator.
for _thread_setting in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):
    os.environ.setdefault(_thread_setting,'1')
import cv2
cv2.setNumThreads(max(1,int(os.environ.get('CAR_CV_THREADS','1'))))
import bisect
import csv
import json
import time
import threading
import re
import numpy as np
from datetime import datetime
from pathlib import Path
import sys
from contextlib import nullcontext, contextmanager
# Direct script execution must also resolve the sibling mps4264_app package.
if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from flask import Flask, Response, render_template, jsonify, request
try:
    from .telemetry import EncoderStream, CsvRecorder
    from .sync_recording import SyncRecorder
    from .sync_web import register_sync_routes
    from .dashboard_runtime import run_dashboard
    from .imu_visualization import ImuVisualization
    from .serial_connection import open_esp32_serial
    from .serial_worker import SerialWorker
    from .steering_requests import SteeringRequests
    from .camera_recording import AsyncImageRecorder, DiskReplayBuffer, MjpegFrame
    from .fusion_recording import FusionRecording, TRACE_PREFIX, decode_trace
    from .camera_replay import CameraReplay, register_camera_replay_routes
    from .manual_steering import ManualSteering
    from .steering_reference import load_reference
    from .vehicle_state.profile import ProfileStore
    from .vehicle_state.profile import calibration_status
    from .vehicle_state.service import VehicleLab
    from .vehicle_state.web import register_vehicle_lab
    from .diagnostic_output import DiagnosticOutput
    from .line_response import LineResponse
    from .independent_steering import IndependentSteering
except ImportError:
    from telemetry import EncoderStream, CsvRecorder
    from sync_recording import SyncRecorder
    from sync_web import register_sync_routes
    from dashboard_runtime import run_dashboard
    from imu_visualization import ImuVisualization
    from serial_connection import open_esp32_serial
    from serial_worker import SerialWorker
    from steering_requests import SteeringRequests
    from camera_recording import AsyncImageRecorder, DiskReplayBuffer, MjpegFrame
    from fusion_recording import FusionRecording, TRACE_PREFIX, decode_trace
    from camera_replay import CameraReplay, register_camera_replay_routes
    from manual_steering import ManualSteering
    from steering_reference import load_reference
    from vehicle_state.profile import ProfileStore
    from vehicle_state.profile import calibration_status
    from vehicle_state.service import VehicleLab
    from vehicle_state.web import register_vehicle_lab
    from diagnostic_output import DiagnosticOutput
    from line_response import LineResponse
    from independent_steering import IndependentSteering

# 确保录像保存根目录存在
SAVE_DIR = str(Path(os.environ.get('CAR_RECORDS_DIR', str(Path(__file__).resolve().parent.parent / 'Car_Records'))).resolve())
os.makedirs(SAVE_DIR, exist_ok=True)
SNAPSHOT_DIR = os.path.join(SAVE_DIR, "Snapshots")
os.makedirs(SNAPSHOT_DIR, exist_ok=True)
PPR = 12.0
KMH_PER_RPM = 0.007173
SPEED_RECORD_DIR = os.path.join(SAVE_DIR, "Speed_Records")
os.makedirs(SPEED_RECORD_DIR, exist_ok=True)
SPEED_RECORD_MAX_DURATION_SEC = 10 * 60
SERIAL_DEBUG_PRINT = False
SERIAL_DEBUG_MIN_INTERVAL_SEC = 0.5
ENCODER_FRESH_SEC = 1.0
BRAKE_REVERSE_DURATION_SEC = 2.00
BRAKE_REVERSE_MIN_DELTA = 80
BRAKE_REVERSE_MAX_DELTA = 300
BRAKE_REVERSE_DEADBAND_DELTA = 50
ESC_REVERSE_THRESHOLD_US = 1450

# =================================================================
# 传感器后台数据读取与速度计算线程
# =================================================================
sensor_state = {
    "position": 0,
    "speed_pps": 0.0,
    "last_time_ms": 0,
    "last_pos": 0,
    "mode": "WEB",      # 新增：当前控制权
    "throttle": 1500,   # 新增：当前真实油门
    "last_serial_line": "",
    "last_serial_rx_wall": 0.0,
    "last_serial_rx_mono": 0.0,
    "serial_line_count": 0,
    "last_drive_line": "",
    "esc_feedback": None,
    "steering": {},
    "last_steering_rx_mono": 0.0,
}

try:
    serial_open = SerialWorker if __name__ == '__main__' and sys.platform.startswith('linux') else open_esp32_serial
    esp32_serial = serial_open(os.environ.get('ESP32_SERIAL_PORT', '/dev/ttyUSB0'))
    esp32_serial.reset_input_buffer()
    print("已清空启动积压数据！")
    print("✅ 成功连接到 ESP32 霍尔传感器模块！")
except Exception as e:
    sensor_state['serial_error'] = f'无法独占连接 ESP32 串口：{e}；请关闭串口监视器或其他后台后重启 Dashboard'
    print(f"⚠️ {sensor_state['serial_error']}")
    esp32_serial = None


serial_write_lock = threading.Lock()
record_command_lock = threading.Lock()
snapshot_lock = threading.Lock()
record_workflow_active = threading.Event()
brake_sequence_active = threading.Event()
brake_sequence_lock = threading.Lock()
brake_sequence_token = 0
speed_record_lock = threading.Lock()
speed_recorder = None
session_recorder = None
fusion_run = None
session_status = {"active": False, "status": "idle"}
encoder_stream = EncoderStream(PPR, KMH_PER_RPM)
imu_visualization = ImuVisualization()
steering_requests = SteeringRequests()
manual_steering = ManualSteering()
line_response = LineResponse()
estop_ignore_until = 0.0
serial_diagnostics = DiagnosticOutput()


def write_vehicle_lab_packet(packet):
    with serial_write_lock:
        if not esp32_serial or not esp32_serial.is_open:
            raise OSError('ESP32 串口未连接')
        if esp32_serial.write(packet) != len(packet):
            raise OSError('串口命令未完整发送')


def probe_vehicle_lab_clock(timer):
    # Timestamp after acquiring the UART lock, not before waiting for another writer.
    with serial_write_lock:
        if not esp32_serial or not esp32_serial.is_open:
            raise OSError('ESP32 串口未连接')
        packet = timer.probe(time.monotonic())
        if esp32_serial.write(packet) != len(packet):
            raise OSError('串口命令未完整发送')


vehicle_profile = ProfileStore(Path(SAVE_DIR) / 'Vehicle_Calibration' / 'profile.json')
vehicle_lab = VehicleLab(vehicle_profile,
                         Path(SAVE_DIR) / 'State_Records', write_vehicle_lab_packet,
                         camera=lambda: cam_left.get_observation_frame(), probe=probe_vehicle_lab_clock)
independent_steering = IndependentSteering(Path(SAVE_DIR) / 'Vehicle_Calibration' / 'independent_steering.json',
    write_vehicle_lab_packet, lambda: cam_left.get_observation_frame(), probe=probe_vehicle_lab_clock,
    camera_capture=lambda enabled: cam_left.request_capture('independent', enabled),
    fusion_profile=vehicle_profile.snapshot,
    fusion_capture=lambda enabled: cam_left.request_capture('fusion', enabled))


def clamp_throttle_value(value, fallback=1500):
    try:
        return max(1000, min(2000, int(value)))
    except (TypeError, ValueError):
        return fallback


def calculate_reverse_brake_pwm(current_pwm):
    current_pwm = clamp_throttle_value(current_pwm)
    delta = current_pwm - 1500
    if delta <= BRAKE_REVERSE_DEADBAND_DELTA:
        return 1500

    reverse_delta = int(round(delta * BRAKE_REVERSE_MAX_DELTA / 500.0))
    reverse_delta = max(BRAKE_REVERSE_MIN_DELTA, min(BRAKE_REVERSE_MAX_DELTA, reverse_delta))
    return 1500 - reverse_delta


def write_esp32_throttle(pwm):
    command = f"T{clamp_throttle_value(pwm)}\n"
    with serial_write_lock:
        esp32_serial.write(command.encode('utf-8'))


def write_esp32_boost(pwm):
    command = f"B{clamp_throttle_value(pwm)}\n"
    with serial_write_lock:
        esp32_serial.write(command.encode('utf-8'))


def encoder_ready():
    return bool(esp32_serial and esp32_serial.is_open and
                not manual_steering.blocking() and not vehicle_lab.blocking() and
                time.monotonic() - sensor_state.get("last_encoder_rx_mono", 0) < ENCODER_FRESH_SEC)


def encoder_public_state():
    last_rx = sensor_state.get('last_encoder_rx_mono', 0)
    last_line = sensor_state.get('last_serial_line', '')
    serial_open = bool(esp32_serial and esp32_serial.is_open)
    # A debug frame explains missing ENC data; do not mistake it for speed data.
    debug_mode = None
    if not encoder_ready() and time.monotonic() - sensor_state.get('last_serial_rx_mono', 0) < 1.5:
        if last_line.startswith('[SERVO]'):
            debug_mode = 'servo'
        elif last_line.startswith(('[MPU]', '[IMU]')):
            debug_mode = 'imu'
        elif last_line.startswith(('[LINE_DBG]', '[LINE]')):
            debug_mode = 'line'
    return {'serial_open': serial_open,
            'port': str(getattr(esp32_serial, 'port', os.environ.get('ESP32_SERIAL_PORT', '/dev/ttyUSB0'))),
            'last_sample_age_ms': round(max(0, time.monotonic() - last_rx) * 1000) if last_rx else None,
            'last_serial_line': last_line, 'debug_mode': debug_mode,
            'error': sensor_state.get('serial_error')}


sync_coordinator = SyncRecorder(SAVE_DIR, encoder_ready,
                               speed_calibration={'ppr': PPR, 'kmh_per_rpm': KMH_PER_RPM},
                               encoder_status=encoder_public_state)


def speed_record_public_state():
    with speed_record_lock:
        recorder = speed_recorder
    if recorder is None:
        return {"active": False, "sample_count": 0, "elapsed_sec": 0,
                "max_duration_sec": SPEED_RECORD_MAX_DURATION_SEC}
    state = recorder.status()
    state.update({"max_duration_sec": SPEED_RECORD_MAX_DURATION_SEC,
                  "session_id": os.path.splitext(os.path.basename(recorder.path))[0],
                  "started_at_iso": datetime.fromtimestamp(recorder.started_ns / 1e9).astimezone().isoformat(),
                  "stopped_at_iso": datetime.fromtimestamp(recorder.stopped_ns / 1e9).astimezone().isoformat()
                  if recorder.stopped_ns else None})
    return state


def start_speed_recording():
    global speed_recorder
    with record_command_lock:
        with speed_record_lock:
            if speed_recorder and not speed_recorder.done.is_set():
                error = "上一份速度记录仍在运行或保存"
            elif not encoder_ready():
                error = "没有新鲜编码器数据，请连接 ESP32 并烧录无 SD 版本固件"
            else:
                error = None
                session_id = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        if error is None:
            try:
                recorder = CsvRecorder(os.path.join(SPEED_RECORD_DIR, f"speed_record_{session_id}.csv"),
                                       SPEED_RECORD_MAX_DURATION_SEC)
                with speed_record_lock:
                    speed_recorder = recorder
            except OSError as exc:
                error = f"无法创建速度文件: {exc}"
    state = speed_record_public_state()
    if error:
        state["message"] = error
    return error is None, state


def stop_speed_recording():
    with record_command_lock:
        with speed_record_lock:
            recorder = speed_recorder
        if recorder is None or not recorder.status()["active"]:
            return False, speed_record_public_state()
        recorder.stop()
        recorder.done.wait(2.0)
    return True, speed_record_public_state()


def build_image_index(session_dir, camera_name):
    camera_dir = os.path.join(session_dir, camera_name)
    image_index = []
    if not os.path.isdir(camera_dir):
        return image_index

    for name in os.listdir(camera_dir):
        stem, ext = os.path.splitext(name)
        if ext.lower() != ".jpg" or not stem.isdigit():
            continue
        timestamp_ns = int(stem)
        image_index.append((timestamp_ns, os.path.join(camera_name, name)))

    image_index.sort(key=lambda item: item[0])
    return image_index


def find_nearest_image(timestamp_ns, image_index):
    if not image_index:
        return "", ""

    timestamps = [item[0] for item in image_index]
    insert_at = bisect.bisect_left(timestamps, timestamp_ns)
    candidates = []
    if insert_at < len(image_index):
        candidates.append(image_index[insert_at])
    if insert_at > 0:
        candidates.append(image_index[insert_at - 1])

    image_ts, image_path = min(
        candidates, key=lambda item: abs(item[0] - timestamp_ns))
    delta_ms = (image_ts - timestamp_ns) / 1_000_000.0
    return image_path, f"{delta_ms:.3f}"


def read_raw_sensor_rows(raw_csv_path):
    rows = []
    with open(raw_csv_path, "r", encoding="utf-8", errors="ignore", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                rows.append({
                    "esp32_time_ms": int(row["Time_ms"]),
                    "position": int(row["Position"]),
                    "received_ns": int(row["unix_time_ns"]),
                    "device_epoch": int(row["device_epoch"]),
                })
            except (KeyError, TypeError, ValueError):
                continue
    return rows


def write_enhanced_sensor_csv(session_id, raw_csv_path, record_start_ns, record_stop_ns):
    session_dir = os.path.join(SAVE_DIR, session_id)
    enhanced_csv = os.path.join(session_dir, "sensor_data_enhanced.csv")
    sync_meta_path = os.path.join(session_dir, "sync_meta.json")
    rows = read_raw_sensor_rows(raw_csv_path)

    if not rows:
        print(f"⚠️ 批次 {session_id} 的原始传感器CSV为空，无法生成增强版。")
        return False

    esp_first_ms = rows[0]["esp32_time_ms"]
    esp_last_ms = rows[-1]["esp32_time_ms"]

    left_images = build_image_index(session_dir, "Left")
    right_images = build_image_index(session_dir, "Right")

    fieldnames = [
        "esp32_time_ms",
        "esp32_elapsed_ms",
        "device_epoch",
        "host_received_time_ns",
        "python_time_ns_est",
        "python_elapsed_ms_est",
        "position",
        "rpm",
        "kmh",
        "left_image",
        "left_image_delta_ms",
        "right_image",
        "right_image_delta_ms",
    ]

    previous_row = None
    epoch_start_ms = esp_first_ms
    with open(enhanced_csv, "w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()

        for row in rows:
            if previous_row and row["device_epoch"] != previous_row["device_epoch"]:
                epoch_start_ms = row["esp32_time_ms"]
            esp_elapsed_ms = (row["esp32_time_ms"] - epoch_start_ms) & 0xFFFFFFFF
            python_time_ns_est = row["received_ns"]

            rpm = 0.0
            if previous_row is not None:
                dt_ms = (row["esp32_time_ms"] - previous_row["esp32_time_ms"]) & 0xFFFFFFFF
                if row["device_epoch"] == previous_row["device_epoch"] and 0 < dt_ms < 0x80000000:
                    delta_pos = ((row["position"] - previous_row["position"] + 0x80000000) & 0xFFFFFFFF) - 0x80000000
                    pulses_per_sec = delta_pos / (dt_ms / 1000.0)
                    rpm = (pulses_per_sec / PPR) * 60.0

            kmh = abs(rpm) * KMH_PER_RPM
            left_image, left_delta_ms = find_nearest_image(
                python_time_ns_est, left_images)
            right_image, right_delta_ms = find_nearest_image(
                python_time_ns_est, right_images)

            writer.writerow({
                "esp32_time_ms": row["esp32_time_ms"],
                "esp32_elapsed_ms": esp_elapsed_ms,
                "device_epoch": row["device_epoch"],
                "host_received_time_ns": python_time_ns_est,
                "python_time_ns_est": python_time_ns_est,
                "python_elapsed_ms_est": f"{(python_time_ns_est - record_start_ns) / 1_000_000.0:.3f}",
                "position": row["position"],
                "rpm": f"{rpm:.3f}",
                "kmh": f"{kmh:.3f}",
                "left_image": left_image,
                "left_image_delta_ms": left_delta_ms,
                "right_image": right_image,
                "right_image_delta_ms": right_delta_ms,
            })
            previous_row = row

    sync_meta = {
        "session_id": session_id,
        "raw_sensor_csv": "sensor_data.csv",
        "enhanced_sensor_csv": "sensor_data_enhanced.csv",
        "source": "esp32_serial_stream_v1",
        "python_record_start_ns": record_start_ns,
        "python_record_stop_ns": record_stop_ns,
        "esp32_first_time_ms": esp_first_ms,
        "esp32_last_time_ms": esp_last_ms,

        "mapping": "host serial reception timestamp; camera timestamps are host frame-read times, not exposure times",
        "ppr": PPR,
        "kmh_per_rpm": KMH_PER_RPM,
        "left_image_count": len(left_images),
        "right_image_count": len(right_images),
    }
    with open(sync_meta_path, "w", encoding="utf-8") as f:
        json.dump(sync_meta, f, ensure_ascii=False, indent=2)

    print(f"✅ 增强版传感器数据已生成: {enhanced_csv}")
    return True


def read_esp32_data():
    """Read complete frames without clearing backlog or writing files here."""
    if esp32_serial is None:
        return
    drive_pattern = re.compile(r"\[DRIVE\].*?\b(RC|WEB|FUSION)\b.*?(\d{3,4})")
    pending = bytearray()
    last_debug = 0.0
    while True:
        try:
            try:
                chunk = esp32_serial.read(min(max(esp32_serial.in_waiting, 1), 4096))
            except Exception as exc:
                # Fail closed: never join a pre-disconnect half-frame to data
                # from a different connection or repeatedly hammer a dead fd.
                pending.clear()
                message = f'ESP32 串口读取中断：{exc}；请关闭其他串口程序，检查 USB 后重启 Dashboard'
                sensor_state['serial_error'] = message
                sensor_state['last_encoder_rx_mono'] = 0
                sensor_state['last_steering_rx_mono'] = 0
                imu_visualization.invalidate(message)
                manual_steering.invalidate(message)
                independent_steering.invalidate(message)
                line_response.invalidate(message)
                vehicle_lab.invalidate(message)
                with serial_write_lock:
                    try:
                        esp32_serial.close()
                    except Exception:
                        pass
                serial_diagnostics.submit(message)
                return
            if not chunk:
                continue
            received_wall_ns = time.time_ns()
            received_mono_ns = time.monotonic_ns()
            pending.extend(chunk)
            while b'\n' in pending:
                raw_line, _, remainder = pending.partition(b'\n')
                pending = bytearray(remainder)
                # Preserve corrupt bytes as replacement characters for diagnostics;
                # silently deleting them can turn damaged numeric fields into numbers.
                line = raw_line.decode('utf-8', errors='replace').strip()
                now_ns = received_wall_ns
                now_mono_ns = received_mono_ns
                sensor_state["serial_error"] = None
                sensor_state["last_serial_line"] = line
                sensor_state["last_serial_rx_wall"] = now_ns / 1e9
                sensor_state["last_serial_rx_mono"] = now_mono_ns / 1e9
                sensor_state["serial_line_count"] += 1
                if line.startswith(TRACE_PREFIX):
                    run = fusion_run
                    if run is not None and run.window.contains(now_mono_ns):
                        trace = decode_trace(line)
                        if trace is not None:
                            session, _, stamp = trace[0][:3]
                            timing = independent_steering.fusion_trace_timing(session, stamp, now_mono_ns)
                            run.submit(trace, now_mono_ns, now_ns, *timing)
                    continue
                imu_visualization.feed(line, now_mono_ns / 1e9)
                steering_requests.feed(line)
                manual_steering.feed(line)
                independent_steering.feed(line, now_mono_ns / 1e9)
                line_response.feed(line, now_mono_ns / 1e9)
                vehicle_lab.enqueue(line, now_mono_ns / 1e9)
                sample = encoder_stream.decode(line, now_ns, sensor_state["throttle"], sensor_state["mode"], now_mono_ns)
                if sample is not None:
                    if sample['device_epoch'] != sensor_state.get('device_epoch',0):
                        line_response.invalidate('设备计数已重置，请重新应用巡线参数')
                    manual_steering.normal_frame()
                    sensor_state.update({"position": sample["Position"], "speed_pps": sample["speed_pps"],
                                         "last_time_ms": sample["Time_ms"], "last_pos": sample["Position"],
                                         "sequence_gaps": sample["sequence_gaps"],
                                         "device_epoch": sample["device_epoch"], "last_encoder_rx_mono": now_mono_ns / 1e9})
                    with speed_record_lock:
                        for recorder in (speed_recorder, session_recorder):
                            if recorder is not None:
                                recorder.submit(sample)
                    sync_coordinator.submit(sample)
                else:
                    if line.startswith('[FOLLOW]'):
                        fields = dict(re.findall(r'(\w+)=([^\s]+)', line))
                        if 'mode' in fields:
                            sensor_state['steering'] = fields
                            sensor_state['last_steering_rx_mono'] = now_mono_ns / 1e9
                    match = drive_pattern.search(line)
                    if match:
                        sensor_state["mode"] = match.group(1)
                        pwm = int(match.group(2))
                        sensor_state["throttle"] = pwm
                        sensor_state["esc_feedback"] = (pwm, now_mono_ns / 1e9)
                        sensor_state["last_drive_line"] = line
                    elif line.startswith('[ENC]'):
                        sensor_state["invalid_encoder_lines"] = sensor_state.get("invalid_encoder_lines", 0) + 1
                now = time.monotonic()
                if SERIAL_DEBUG_PRINT and now - last_debug >= SERIAL_DEBUG_MIN_INTERVAL_SEC:
                    serial_diagnostics.submit(f"ESP32 RX >> {line}")
                    last_debug = now
            if len(pending) > 4096:
                pending.clear()
                sensor_state["serial_framing_errors"] = sensor_state.get("serial_framing_errors", 0) + 1
        except Exception as exc:
            sensor_state["serial_error"] = str(exc)
            time.sleep(0.1)


threading.Thread(target=read_esp32_data, daemon=True).start()

# =================================================================
# 核心：高帧率后台“黑匣子”线程
# =================================================================


class HighSpeedCamera:
    def __init__(self, src=0, name="Cam", fps=210):
        # 初始化时稍微错峰，防止 USB 带宽瞬间冲顶
        if "Right" in name:
            time.sleep(1.0)
        else:
            time.sleep(0.2)

        self.name = name
        self.src = src
        self.target_fps = fps
        self.cap = None
        self.available = False

        # --- 新增：休眠开关 ---
        # 如果是右眼，初始状态设为休眠
        self.is_active = False if name == "Right" else True
        self.capture_consumers = set()
        self.capture_lock = threading.Lock()

        # Preview and snapshots share the latest frame and its wall-clock stamp.
        self.latest_snapshot_frame = None
        self.observation_frame = None
        self.running = True
        self.real_fps = 0.0
        self.capture_fps = 0.0
        self.negotiated_fps = 0.0
        self.native_mjpeg = False
        self.allow_native_mjpeg = name == 'Right' and os.environ.get('CAR_RIGHT_NATIVE_MJPEG', '1') != '0'
        self.invalid_mjpeg = 0

        self.is_recording = False
        self.image_recorder = None
        self.frame_id = 0
        self.replay = DiskReplayBuffer(Path(SAVE_DIR) / '.camera_replay_cache' / name)
        self.record_session_id = ""
        self.record_lock = threading.Lock()
        self.record_done = threading.Event()
        self.record_done.set()
        self.record_error = None
        self.record_deadline = 0.0
        self.record_window = None

        # 如果初始状态为激活，则立刻打开相机
        if self.is_active:
            self._open_camera()

        self.thread = threading.Thread(
            target=self._update, name=f"Thread-{name}", daemon=True)
        self.thread.start()

    def _open_camera(self):
        """尝试打开底层摄像头硬件"""
        if self.available:
            return
        self.cap = cv2.VideoCapture(self.src, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            print(f"⚠️ [{self.name}] 摄像头打不开！请检查 /dev/video{self.src}")
            self.available = False
            self.cap.release()
            self.cap = None
        else:
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            # 请求摄像头实际支持的 210 FPS 高速档位。
            fps_set = self.cap.set(cv2.CAP_PROP_FPS, self.target_fps)

            # 不再强制 CAP_PROP_BUFFERSIZE=1。OpenCV V4L2 默认使用 4 个
            # mmap 缓冲，使摄像头采集下一帧和当前帧解码能够流水并行。
            actual_fourcc_value = int(self.cap.get(cv2.CAP_PROP_FOURCC))
            actual_fourcc = "".join(
                chr((actual_fourcc_value >> (8 * i)) & 0xFF) for i in range(4)
            )
            actual_width = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            actual_height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            actual_fps = self.cap.get(cv2.CAP_PROP_FPS)
            actual_buffers = int(self.cap.get(cv2.CAP_PROP_BUFFERSIZE))
            self.negotiated_fps = actual_fps if np.isfinite(actual_fps) and actual_fps > 0 else 0.0
            self.native_mjpeg = False
            self.invalid_mjpeg = 0
            if self.allow_native_mjpeg and actual_fourcc in ('MJPG','JPEG'):
                self.native_mjpeg = bool(self.cap.set(cv2.CAP_PROP_CONVERT_RGB, 0))

            self.available = True
            print(
                f"✅ [{self.name}] 摄像头已初始化: "
                f"{actual_fourcc} {actual_width}x{actual_height} "
                f"@ {actual_fps:.1f} FPS, V4L2 buffers={actual_buffers}, "
                f"fps_set={fps_set}, native_mjpeg={self.native_mjpeg}"
            )

    def _close_camera(self):
        """释放底层硬件"""
        self.available = False
        if self.cap:
            self.cap.release()
            self.cap = None
        self.latest_snapshot_frame = None
        self.observation_frame = None
        self.real_fps = 0.0
        self.capture_fps = 0.0
        self.negotiated_fps = 0.0
        self.native_mjpeg = False
        print(f"💤 [{self.name}] 摄像头已释放硬件，进入休眠。")

    def capture_requested(self):
        with self.capture_lock:
            return self.is_active or bool(self.capture_consumers)

    def request_capture(self, owner, enabled):
        # HTTP changes intent only. The single capture thread owns open/read/release.
        with self.capture_lock:
            if enabled: self.capture_consumers.add(owner)
            else: self.capture_consumers.discard(owner)

    def set_active(self, state):
        with self.capture_lock:
            was_active = self.is_active
            self.is_active = bool(state)
        if was_active and not state:
            self.finish_record()
            self.replay.enable(False, self.replay.fps)
        # Other consumers (e.g. independent detection) retain acquisition ownership.

    def start_record(self, session_id, duration_sec=3, *, window=None):
        with self.record_lock:
            if self.name != 'Right' or not self.is_active or not self.available or not self.record_done.is_set():
                return False
            self.record_session_id = session_id
            self.record_deadline = time.monotonic() + duration_sec
            self.record_window = window
            self.record_error = None
            def on_done(error):
                self.record_error = error
            self.image_recorder = AsyncImageRecorder(
                Path(SAVE_DIR) / session_id / self.name,
                done=self.record_done, on_done=on_done, window=window)
            self.is_recording = True
            return True

    def _finish_record_locked(self):
        if not self.is_recording:
            return
        self.is_recording = False
        self.image_recorder.finish()

    def finish_record(self):
        with self.record_lock:
            self._finish_record_locked()

    def _update(self):
        stat_started_at = time.perf_counter()
        stat_frame_count = stat_grab_count = 0
        next_open = 0.
        next_vision_decode = 0.
        last_read_ok = time.monotonic()
        try:
            while self.running:
                if not self.capture_requested():
                    if self.cap is not None: self._close_camera()
                    stat_started_at = time.perf_counter()
                    stat_frame_count = stat_grab_count = 0
                    next_vision_decode = 0.
                    time.sleep(.05)
                    continue
                if not self.available:
                    if time.monotonic() >= next_open:
                        self._open_camera(); next_open = time.monotonic() + 1.
                        last_read_ok = time.monotonic()
                    if not self.available:
                        time.sleep(.05); continue
                try:
                    vision_only = self.name == 'Left'
                    if vision_only:
                        # Drain MJPEG buffers at device speed, decode at 30Hz.
                        # Sleeping here would accumulate stale hardware frames.
                        ret = self.cap.grab()
                        if ret:
                            stat_grab_count += 1
                            last_read_ok = time.monotonic()
                            if last_read_ok < next_vision_decode: continue
                            ret, frame = self.cap.retrieve()
                            period = 1./30
                            if next_vision_decode and last_read_ok-next_vision_decode < period:
                                next_vision_decode += period
                            else:
                                next_vision_decode = last_read_ok + period
                        else: frame = None
                    else:
                        next_vision_decode = 0.
                        ret, frame = self.cap.read()
                        if ret:
                            stat_grab_count += 1
                        if ret and self.native_mjpeg:
                            try:
                                frame = MjpegFrame.from_capture(frame)
                            except ValueError:
                                self.invalid_mjpeg += 1
                                ret = False
                                if self.invalid_mjpeg >= 3:
                                    print(f"[{self.name}] 压缩帧不可用，切回解码采集")
                                    self.allow_native_mjpeg = False
                                    self._close_camera()
                                    next_open = time.monotonic()
                                    stat_started_at = time.perf_counter()
                                    stat_frame_count = stat_grab_count = 0
                            else:
                                self.invalid_mjpeg = 0
                except (cv2.error, OSError):
                    ret, frame = False, None
                if not ret:
                    self.observation_frame = None
                    self.real_fps = 0.
                    if time.monotonic()-last_read_ok > .5:
                        self._close_camera(); next_open = time.monotonic() + .2
                    time.sleep(.01); continue
                last_read_ok = time.monotonic()
                if not self.capture_requested(): continue
                curr_ns = time.time_ns()
                mono_ns = time.monotonic_ns()
                self.frame_id += 1
                self.latest_snapshot_frame = (curr_ns, frame)
                self.observation_frame = (self.frame_id, mono_ns / 1e9, frame)
                with self.record_lock:
                    if self.is_recording:
                        if self.record_window is not None or mono_ns / 1e9 < self.record_deadline:
                            self.image_recorder.submit(frame, curr_ns, mono_ns, self.frame_id)
                        else:
                            self._finish_record_locked()
                if self.name == 'Right':
                    self.replay.submit(frame, curr_ns, mono_ns, self.frame_id)
                stat_frame_count += 1
                stat_now = time.perf_counter()
                elapsed = stat_now - stat_started_at
                if elapsed >= 1:
                    self.real_fps = stat_frame_count / elapsed
                    self.capture_fps = stat_grab_count / elapsed
                    stat_started_at = stat_now
                    stat_frame_count = stat_grab_count = 0
        finally:
            self._close_camera()

    def get_observation_frame(self):
        return self.observation_frame if self.capture_requested() and self.available else None

    def get_latest_frame(self):
        if not self.is_active:
            # 休眠时返回灰屏提示
            idle_img = np.zeros((480, 640, 3), dtype=np.uint8)
            idle_img[:] = (50, 50, 50)
            cv2.putText(idle_img, f"{self.name} STANDBY", (180, 240),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (150, 150, 150), 2)
            return idle_img

        if not self.available or self.latest_snapshot_frame is None:
            error_img = np.zeros((480, 640, 3), dtype=np.uint8)
            cv2.putText(error_img, f"{self.name} NO SIGNAL (/dev/video{self.src})",
                        (50, 240), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
            return error_img

        _, frame = self.get_latest_raw_frame()
        if self.is_recording and frame is not None:
            cv2.circle(frame, (30, 30), 10, (0, 0, 255), -1)
            cv2.putText(frame, "REC", (50, 38),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        return frame

    def get_latest_mjpeg(self):
        if not self.is_active or not self.available:
            return None
        latest = self.latest_snapshot_frame
        frame = latest[1] if latest is not None else None
        return frame.jpeg if isinstance(frame,MjpegFrame) else None

    def get_latest_raw_frame(self):
        """Return the newest unannotated frame for a still-image snapshot."""
        latest = self.latest_snapshot_frame
        if not self.is_active or not self.available or latest is None:
            return None, None
        stamp, frame = latest
        if isinstance(frame,MjpegFrame):
            frame = cv2.imdecode(np.frombuffer(frame.jpeg,dtype=np.uint8),cv2.IMREAD_COLOR)
            return (stamp,frame) if frame is not None else (None,None)
        return stamp, frame.copy()


# =================================================================
# Flask 逻辑
# =================================================================
app = Flask(__name__)


@contextmanager
def vehicle_lab_operation(action):
    if not sync_coordinator.operation_lock.acquire(blocking=False):
        raise ValueError('设备正在执行其他操作')
    try:
        if not record_command_lock.acquire(blocking=False):
            raise ValueError('记录操作正在执行，请稍后重试')
        try:
            if action != 'stop':
                if independent_steering.blocking() and action != 'independent':
                    raise ValueError('请先关闭 IMU/相机独立转向')
                with sync_coordinator.lock:
                    syncing = sync_coordinator.state['active']
                with speed_record_lock:
                    recording = any(r is not None and not r.done.is_set() for r in (speed_recorder, session_recorder))
                if syncing or recording or record_workflow_active.is_set() or brake_sequence_active.is_set():
                    raise ValueError('请先结束记录或制动，再进行状态/执行器标定')
                if sensor_state.get('throttle', 1500) != 1500 or sensor_state.get('mode') == 'RC' or time.monotonic() < estop_ignore_until:
                    raise ValueError('请先归中油门并退出遥控接管/制动')
                if action == 'start' and (manual_steering.blocking() or independent_steering.blocking() or not encoder_ready()):
                    raise ValueError('请先退出手动/IMU调试并等待正常编码器数据')
                if action == 'point' and vehicle_lab.blocking():
                    raise ValueError('请先退出联合观察，再进入手动舵机测试')
            yield
        finally:
            record_command_lock.release()
    finally:
        sync_coordinator.operation_lock.release()


register_vehicle_lab(app, vehicle_lab, vehicle_lab_operation, lambda: manual_steering.snapshot())
register_sync_routes(app, sync_coordinator)

cam_left = HighSpeedCamera(src=int(os.environ.get('CAR_VISION_CAMERA', '0')), name="Left", fps=210)
cam_right = HighSpeedCamera(src=int(os.environ.get('CAR_RECORD_CAMERA', '2')), name="Right", fps=210)
camera_replay = CameraReplay(SAVE_DIR, lambda: (cam_right,))
register_camera_replay_routes(app, camera_replay)


@app.route('/')
def index():
    try:
        steering_reference = load_reference().snapshot()
    except (OSError, ValueError) as exc:
        app.logger.warning('舵机实测参考未载入：%s', exc)
        steering_reference = None
    return Response(render_template('index.html', steering_reference=steering_reference),
                    headers={'Cache-Control': 'no-store'})


@app.get('/imu')
def imu_page():
    return render_template('imu.html')


@app.get('/imu/status')
def imu_status():
    state = imu_visualization.status()
    state['serial_open'] = bool(esp32_serial and esp32_serial.is_open)
    state['serial_error'] = sensor_state.get('serial_error')
    if not state['serial_open'] or state['serial_error']:
        state['fresh'] = False
    return jsonify(state)


@app.post('/imu/command')
def imu_command():
    body = request.get_json(silent=True)
    action = body.get('action') if isinstance(body, dict) else None
    if action not in ('start', 'stop', 'calibrate', 'zero'):
        return jsonify(error='无效的三维测试命令'), 400
    if action == 'zero':
        if not imu_visualization.zero():
            return jsonify(error='没有新鲜三维数据，无法归零'), 409
        return jsonify(message='已将当前显示姿态设为参考零点')
    if not sync_coordinator.operation_lock.acquire(blocking=False):
        return jsonify(error='设备正在执行操作，请稍后重试'), 409
    try:
        with record_command_lock:
            with sync_coordinator.lock:
                sync_active = sync_coordinator.state['active']
            with speed_record_lock:
                recording = any(r is not None and not r.done.is_set() for r in (speed_recorder, session_recorder))
            if sync_active or recording or record_workflow_active.is_set() or brake_sequence_active.is_set():
                return jsonify(error='请先结束记录或制动，再切换 MPU 测试模式'), 409
            if manual_steering.blocking():
                return jsonify(error='请先归中退出手动舵机测试'), 409
            if independent_steering.blocking():
                return jsonify(error='请先关闭 IMU/相机独立转向'), 409
            if vehicle_lab.blocking():
                return jsonify(error='请先退出状态估计联合观察'), 409
            if not esp32_serial or not esp32_serial.is_open:
                return jsonify(error='ESP32 串口未连接'), 409
            if action == 'calibrate' and not imu_visualization.status()['fresh']:
                return jsonify(error='请先启动三维测试并等待有效读数'), 409
            packet = {'start': b'O\n', 'stop': b'R\n', 'calibrate': b'Z\n'}[action]
            with serial_write_lock:
                if action in ('start', 'stop'):
                    imu_visualization.reset()
                    sensor_state['last_encoder_rx_mono'] = 0
                if esp32_serial.write(packet) != len(packet):
                    return jsonify(error='串口命令未完整发送'), 503
    except OSError as exc:
        return jsonify(error=f'串口命令发送失败：{exc}'), 503
    finally:
        sync_coordinator.operation_lock.release()
    return jsonify(message={'start': '已发送 O，等待固件三维数据；测试模式保持油门中立',
                            'stop': '已发送 R，等待恢复编码器数据；正常油门控制恢复',
                            'calibrate': '已发送 Z，请保持模块静止至少两秒，等待 cal=OK'}[action])


def gen_stream(camera):
    while True:
        frame = camera.get_latest_frame()
        if frame is not None:
            # 🚀 降维打击：长宽缩小一半，极大减轻网络和手机浏览器的解码负担
            small_frame = cv2.resize(frame, (320, 240))

            ret, buffer = cv2.imencode('.jpg', small_frame, [
                                       cv2.IMWRITE_JPEG_QUALITY, 60])
            yield (b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + buffer.tobytes() + b'\r\n\r\n')
        # 休眠时减慢轮询速率节省 CPU
        time.sleep(0.04 if camera.is_active else 0.5)


@app.get('/camera/preview/<name>')
def camera_preview(name):
    camera = {'left': cam_left, 'right': cam_right}.get(name)
    if camera is None:
        return '', 404
    if name == 'right':
        jpeg = camera.get_latest_mjpeg()
        if jpeg is not None:
            return Response(jpeg, mimetype='image/jpeg', headers={'Cache-Control': 'no-store'})
    # Preview uses a copy of the latest captured image, without opening the device again.
    frame = camera.get_latest_frame()
    if frame is None:
        return '', 204, {'Cache-Control': 'no-store'}
    small_frame = cv2.resize(frame, (320, 240))
    ok, jpeg = cv2.imencode('.jpg', small_frame, [cv2.IMWRITE_JPEG_QUALITY, 60])
    if not ok:
        return '', 503, {'Cache-Control': 'no-store'}
    return Response(jpeg.tobytes(), mimetype='image/jpeg', headers={'Cache-Control': 'no-store'})


@app.route('/video_feed/left')
def video_left():
    return Response(gen_stream(cam_left), mimetype='multipart/x-mixed-replace; boundary=frame')


@app.route('/video_feed/right')
def video_right():
    return Response(gen_stream(cam_right), mimetype='multipart/x-mixed-replace; boundary=frame')


@app.route('/fps_stats')
def fps_stats():
    return jsonify(camera_fps_state())


def camera_fps_state():
    return {'left': f'{cam_left.real_fps:.1f}', 'right': f'{cam_right.real_fps:.1f}',
            'left_capture': round(cam_left.capture_fps,1), 'right_capture': round(cam_right.capture_fps,1),
            'left_negotiated': cam_left.negotiated_fps, 'right_negotiated': cam_right.negotiated_fps,
            'right_native_mjpeg': cam_right.native_mjpeg}


@app.route('/capture_snapshot', methods=['POST'])
def capture_snapshot():
    with snapshot_lock:
        left_timestamp_ns, left_frame = cam_left.get_latest_raw_frame()
        right_timestamp_ns, right_frame = cam_right.get_latest_raw_frame()

        missing = []
        if left_frame is None:
            missing.append("left")
        if right_frame is None:
            missing.append("right")
        if missing:
            return jsonify({
                "status": "camera_unavailable",
                "message": f"请先开启并等待摄像头出图: {', '.join(missing)}",
                "missing": missing,
            }), 409

        snapshot_id = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        snapshot_path = os.path.join(SNAPSHOT_DIR, snapshot_id)
        os.makedirs(snapshot_path, exist_ok=False)
        left_path = os.path.join(snapshot_path, "left.jpg")
        right_path = os.path.join(snapshot_path, "right.jpg")

        left_saved = cv2.imwrite(
            left_path, left_frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
        right_saved = cv2.imwrite(
            right_path, right_frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
        if not left_saved or not right_saved:
            return jsonify({
                "status": "error",
                "message": "单张图片写入失败，请检查磁盘空间和目录权限",
            }), 500

    relative_folder = os.path.relpath(snapshot_path, SAVE_DIR)
    print(
        f"📸 双目单张已保存: {snapshot_path} "
        f"(left={left_timestamp_ns}, right={right_timestamp_ns})"
    )
    return jsonify({
        "status": "saved",
        "folder": relative_folder,
        "left": os.path.join(relative_folder, "left.jpg"),
        "right": os.path.join(relative_folder, "right.jpg"),
    })


def sensor_public_state():
    esc = sensor_state['esc_feedback']
    return {
        "position": sensor_state["position"],
        "speed": f"{sensor_state['speed_pps']:.1f}",
        "mode": sensor_state["mode"],         # 🚀 新增
        "throttle": sensor_state["throttle"],
        "esc_pwm_us": esc[0] if esc and time.monotonic()-esc[1] < .6 else None,
        "encoder_fresh": encoder_ready(),
        "sequence_gaps": sensor_state.get("sequence_gaps", 0),
        "device_epoch": sensor_state.get("device_epoch", 0),
        "invalid_encoder_lines": sensor_state.get("invalid_encoder_lines", 0),
        "serial_framing_errors": sensor_state.get("serial_framing_errors", 0),
        "serial_error": sensor_state.get("serial_error"),
        "manual_steering": manual_steering_public_state(),
        "independent_steering": independent_steering.snapshot(),
        "line_response": line_response.snapshot(),
        "steering": {**sensor_state.get('steering', {}),
                     'fresh': time.monotonic() - sensor_state.get('last_steering_rx_mono', 0) < 1.0,
                     'request': steering_requests.snapshot()}
    }


@app.route('/sensor_stats')
def sensor_stats():
    return jsonify(sensor_public_state())


@app.route('/speed_record/start', methods=['POST'])
def speed_record_start():
    started, state = start_speed_recording()
    status = "started" if started else "unavailable"
    return jsonify({"status": status, **state}), (200 if started else 409)


@app.route('/speed_record/stop', methods=['POST'])
def speed_record_stop():
    stopped, state = stop_speed_recording()
    status = "stopped" if stopped else "idle"
    return jsonify({"status": status, **state})


@app.route('/speed_record/status')
def speed_record_status():
    return jsonify({"status": "ok", **speed_record_public_state()})


@app.post('/sync_record/encoder/normal')
def restore_encoder_stream():
    if not sync_coordinator.operation_lock.acquire(blocking=False):
        return jsonify(error='设备操作进行中，请稍后恢复编码器上报'), 409
    try:
        with sync_coordinator.lock:
            if sync_coordinator.state['active']:
                return jsonify(error='同步记录期间不能切换 ESP32 调试模式'), 409
        if not esp32_serial or not esp32_serial.is_open:
            return jsonify(error='ESP32 串口未连接，请检查串口和后台启动日志'), 409
        with serial_write_lock:
            esp32_serial.write(b'R\n')
    except OSError as exc:
        return jsonify(error=f'恢复编码器上报失败：{exc}'), 503
    finally:
        sync_coordinator.operation_lock.release()
    return jsonify(message='已发送 R，等待编码器数据；正常油门控制已恢复', status=sync_coordinator.status())

# --- 新增：接收前端开关右摄像头的指令 ---


@app.route('/toggle_cam')
def toggle_cam():
    state_str = request.args.get('state', 'off')
    camera_name = request.args.get('camera', 'right')
    is_on = (state_str == 'on')
    if camera_name == 'left':
        cam_left.set_active(is_on)
        return jsonify({"status": "success", "camera": "left", "left_active": is_on})
    if camera_name == 'right':
        with record_command_lock:
            if not is_on and fusion_run and fusion_run.with_camera:
                stop_fusion_record_locked(fusion_run, 'right_camera_disabled')
            cam_right.set_active(is_on)
        return jsonify({"status": "success", "camera": "right", "right_active": is_on})
    return jsonify({"status": "error", "message": "unknown camera"}), 400


def finalize_session(recorder, session_id, cameras):
    global session_status
    try:
        recorder.done.wait()
        for camera in cameras:
            camera.finish_record()
        deadline = time.monotonic() + 30.0
        for camera in cameras:
            if not camera.record_done.wait(max(0, deadline - time.monotonic())):
                raise RuntimeError(f"{camera.name} 图片保存超时，原始 CSV 已保留")
            if camera.record_error:
                raise RuntimeError(f"{camera.name}: {camera.record_error}")
        state = recorder.status()
        if state["stop_reason"].startswith("error:"):
            raise RuntimeError(state["stop_reason"])
        enhanced = write_enhanced_sensor_csv(session_id, recorder.path, recorder.started_ns, recorder.stopped_ns)
        with open(os.path.join(SAVE_DIR, session_id, "record_stats.json"), "w", encoding="utf-8") as f:
            json.dump(state, f, ensure_ascii=False, indent=2)
        if not enhanced:
            raise RuntimeError("录制期间没有有效编码器数据，原始文件已保留")
        with speed_record_lock:
            session_status = {"active": False, "status": "saved", "session_id": session_id, **state}
    except Exception as exc:
        with speed_record_lock:
            session_status = {**recorder.status(), "active": False, "status": "error",
                              "session_id": session_id, "message": str(exc)}
        print(f"多源记录失败: {exc}")
    finally:
        record_workflow_active.clear()


def record_public_state():
    with speed_record_lock:
        state = dict(session_status)
        if state.get("active") and session_recorder:
            live = session_recorder.status()
            state.update({key: live[key] for key in ("sample_count", "queue_drops", "sequence_gaps", "elapsed_sec")})
            state["status"] = "recording" if live["active"] else "saving"
    with cam_right.record_lock:
        if state.get('session_id') and state['session_id'] == cam_right.record_session_id and cam_right.image_recorder:
            state['right_camera'] = cam_right.image_recorder.status()
    return state


def stop_fusion_record_locked(run, reason):
    if run.lifecycle == 'recording':
        run.window.stop(time.monotonic_ns(), reason)
        run.lifecycle = 'saving'
        run.finish()
        if run.with_camera:
            cam_right.finish_record()


def finalize_fusion_record(run, images):
    while not run.window.closed.wait(.05):
        if run.writer_done.is_set() or (images is not None and images.done.is_set()):
            with record_command_lock:
                stop_fusion_record_locked(run, 'writer_error')
    run.writer_done.wait()
    if images is not None:
        images.done.wait()
        run.camera_status = images.status()
        run.error = run.error or run.camera_status['error']
    if not run.rows:
        run.error = run.error or '未收到联合控制日志。请确认 ESP32 已烧录新版固件，并在录制期间开启联合控制。'
    with record_command_lock:
        run.lifecycle = 'error' if run.error else 'saved'
        run.save_status()
        record_workflow_active.clear()


def fusion_record_state():
    run = fusion_run
    return run.status() if run is not None else {'status': 'idle'}


@app.post('/fusion-record/start')
def start_fusion_record():
    global fusion_run
    payload = request.get_json(silent=True)
    if not isinstance(payload, dict) or type(payload.get('with_camera')) is not bool:
        return jsonify(status='error', message='请选择是否同时录制右相机'), 400
    with_camera = payload['with_camera']
    with record_command_lock:
        if record_workflow_active.is_set():
            return jsonify(status='busy', message='已有记录正在进行或保存'), 409
        if with_camera and (not cam_right.is_active or not cam_right.available or not cam_right.record_done.is_set()):
            return jsonify(status='unavailable', message='请开启右相机并等待就绪，或取消勾选同时录像'), 409
        session_id = Path('Fusion_Records') / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        run = None
        try:
            run = FusionRecording(Path(SAVE_DIR) / session_id, with_camera)
            if with_camera and not cam_right.start_record(session_id, window=run.window):
                raise RuntimeError('右相机启动记录失败')
        except (OSError, RuntimeError) as exc:
            if run is not None:
                run.finish()
            return jsonify(status='error', message=str(exc)), 500
        images = cam_right.image_recorder if with_camera else None
        fusion_run = run
        record_workflow_active.set()
        run.window.start(time.monotonic_ns())
        run.lifecycle = 'recording'
        threading.Thread(target=finalize_fusion_record, args=(run, images),
                         name='fusion-record-session', daemon=True).start()
        return jsonify(run.status())


@app.post('/fusion-record/stop')
def stop_fusion_record():
    with record_command_lock:
        if fusion_run is not None:
            stop_fusion_record_locked(fusion_run, 'manual')
        return jsonify(fusion_record_state())


@app.route('/record/status')
def record_status():
    return jsonify(record_public_state())


@app.get('/dashboard/status')
def dashboard_status():
    """One bounded UI request replaces six independently queued poll streams."""
    return jsonify(sensor=sensor_public_state(),
                   fps=camera_fps_state(),
                   record=record_public_state(), speed_record=speed_record_public_state(),
                   sync=sync_coordinator.status(), conversion=sync_coordinator.conversion_status(),
                   replay=camera_replay.status(), fusion_record=fusion_record_state())


@app.route('/start_record')
def start_record():
    global session_recorder, session_status
    with record_command_lock:
        if record_workflow_active.is_set():
            return jsonify({"status": "busy", "message": "上一批记录仍在保存"}), 409
        if not encoder_ready():
            return jsonify({"status": "unavailable", "message": "没有新鲜编码器数据，请连接 ESP32 并烧录无 SD 版本固件"}), 409
        cameras = [cam_right]
        if any(not cam.is_active or not cam.available or not cam.record_done.is_set() for cam in cameras):
            return jsonify({"status": "unavailable", "message": "请开启右侧实验相机并等待就绪或保存完成"}), 409
        session_id = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        try:
            recorder = CsvRecorder(os.path.join(SAVE_DIR, session_id, "sensor_data.csv"), 3.0)
            with speed_record_lock:
                session_recorder = recorder
                session_status = {"active": True, "status": "recording", "session_id": session_id}
            record_workflow_active.set()
            for camera in cameras:
                if not camera.start_record(session_id=session_id, duration_sec=3):
                    raise RuntimeError(f"{camera.name} 相机启动失败")
        except Exception as exc:
            if record_workflow_active.is_set():
                recorder.stop("start_failed")
                for camera in cameras:
                    camera.finish_record()
                record_workflow_active.clear()
                with speed_record_lock:
                    session_status = {"active": False, "status": "error", "message": str(exc)}
            return jsonify({"status": "error", "message": str(exc)}), 500
        threading.Thread(target=finalize_session, args=(recorder, session_id, cameras), daemon=True).start()
    return jsonify({"status": "started", "session_id": session_id})


# --- 新增：接收前端油门控制指令 ---

def manual_steering_public_state():
    state = manual_steering.snapshot()
    return {**state, 'calibration': calibration_status(vehicle_lab.store.snapshot(), state),
            'serial_open': bool(esp32_serial and esp32_serial.is_open),
            'serial_error': sensor_state.get('serial_error')}


@app.get('/steering/manual/status')
def manual_steering_status():
    return jsonify(manual_steering_public_state())


@app.post('/steering/independent')
def independent_steering_command():
    data=request.get_json(silent=True)
    if not isinstance(data,dict) or data.get('action') not in ('start','stop','save','speed'):
        return jsonify(error='需要 start / stop / save / speed 操作'),400
    action=data['action']
    try:
        if action=='stop':
            independent_steering.stop()
        elif action=='speed':
            independent_steering.set_fusion_speed(data.get('speed_m_s'))
        else:
            with vehicle_lab_operation('independent'):
                if manual_steering.blocking() or vehicle_lab.blocking():raise ValueError('请先退出手动舵机或联合观察模式')
                if action=='save':independent_steering.configure(data.get('source'),data.get('settings'))
                else:
                    if independent_steering.blocking():raise ValueError('请先关闭上一种独立转向')
                    if not esp32_serial or not esp32_serial.is_open or not encoder_ready():raise ValueError('请连接 ESP32，并退出调试模式等待正常编码器上报')
                    if sensor_state.get('steering',{}).get('mode') in ('LINE','YAW') or steering_requests.snapshot()['status']=='pending':
                        raise ValueError('先关闭巡线转向并等待固件确认，再切换独立模式')
                    independent_steering.start(data.get('source'))
        return jsonify(independent_steering.snapshot())
    except (ValueError,OSError) as exc:return jsonify(error=str(exc),state=independent_steering.snapshot()),409


@app.post('/steering/independent/camera')
def independent_camera_preview():
    data = request.get_json(silent=True)
    if not isinstance(data, dict) or set(data) != {'enabled'} or type(data['enabled']) is not bool:
        return jsonify(error='enabled需为布尔值'), 400
    try:
        independent_steering.set_camera_enabled(data['enabled'])
        return jsonify(independent_steering.snapshot())
    except (ValueError,OSError) as exc:
        return jsonify(error=str(exc)), 409


@app.get('/steering/independent/status')
def independent_steering_status():
    return jsonify(independent_steering.snapshot())


@app.get('/steering/independent/image')
def independent_steering_image():
    jpeg=independent_steering.preview_jpeg()
    return Response(jpeg,mimetype='image/jpeg',headers={'Cache-Control':'no-store'}) if jpeg else ('',204,{'Cache-Control':'no-store'})


@app.post('/steering/manual')
def manual_steering_command():
    body = request.get_json(silent=True)
    action = body.get('action') if isinstance(body, dict) else None
    if action not in ('start', 'set', 'center', 'stop', 'range'):
        return jsonify(error='无效的手动舵机操作'), 400
    pulse = body.get('pulse_us')
    limits = (body.get('low_us'), body.get('high_us')) if action == 'range' else None
    if action == 'range' and not manual_steering.valid_range(limits):
        return jsonify(error='手动调试范围固定为1100～1900μs'), 400
    if action == 'set':
        state = manual_steering.snapshot()
        if type(pulse) is not int or not state['low_us'] <= pulse <= state['high_us']:
            return jsonify(error=f"脉宽必须是 {state['low_us']}～{state['high_us']}μs 的整数"), 400
    if not esp32_serial or not esp32_serial.is_open:
        return jsonify(error='ESP32 串口未连接'), 409
    if action == 'stop' and not manual_steering.blocking():
        return jsonify(status='idle', state=manual_steering_public_state())
    operation_acquired = action != 'stop'
    if operation_acquired and not sync_coordinator.operation_lock.acquire(blocking=False):
        return jsonify(error='设备操作进行中，请稍后重试'), 409
    request_id = None
    try:
        with (record_command_lock if action != 'stop' else nullcontext()):
            if action != 'stop':
                if independent_steering.blocking():
                    return jsonify(error='请先关闭 IMU/相机独立转向'), 409
                if vehicle_lab.blocking():
                    return jsonify(error='请先退出状态估计联合观察'), 409
                with sync_coordinator.lock:
                    sync_active = sync_coordinator.state['active']
                with speed_record_lock:
                    recording = any(r is not None and not r.done.is_set() for r in (speed_recorder, session_recorder))
                if sync_active or recording or record_workflow_active.is_set():
                    return jsonify(error='手动测试会暂停编码器上报，请先结束速度/同步/多源记录'), 409
                if sensor_state.get('throttle', 1500) != 1500 or sensor_state.get('mode') == 'RC' or \
                        brake_sequence_active.is_set() or time.monotonic() < estop_ignore_until:
                    return jsonify(error='请先归中油门并退出遥控接管或制动，再测试舵机'), 409
                if action == 'start' and not encoder_ready():
                    return jsonify(error='请先退出其他调试模式并等待正常编码器上报'), 409
            with serial_write_lock:
                request_id, packet = manual_steering.begin(action, pulse, limits)
                if esp32_serial.write(packet) != len(packet):
                    raise OSError('串口命令未完整发送')
                if action == 'start':
                    sensor_state['last_encoder_rx_mono'] = 0
    except ValueError as error:
        return jsonify(error=str(error)), 409
    except OSError as error:
        if request_id is not None:
            manual_steering.fail(request_id, str(error))
        return jsonify(error=f'舵机命令发送失败：{error}'), 503
    finally:
        if operation_acquired:
            sync_coordinator.operation_lock.release()
    return jsonify(status='requested', request_id=request_id, state=manual_steering_public_state())


@app.post('/steering/line')
def set_line_steering():
    payload = request.get_json(silent=True)
    if not isinstance(payload, dict) or not isinstance(payload.get('enabled'), bool):
        return jsonify(error='enabled 必须是布尔值'), 400
    enabled = payload['enabled']
    if enabled and independent_steering.blocking():
        return jsonify(error='请先关闭 IMU/相机独立转向，再开启巡线'), 409
    if not enabled and independent_steering.blocking():
        try:independent_steering.stop()
        except OSError as exc:return jsonify(error=str(exc)),503
    if enabled and line_response.snapshot()['request']['status'] not in ('idle','confirmed'):
        return jsonify(error='巡线参数尚未获固件确认，请先应用参数并等待确认'),409
    if enabled and vehicle_lab.blocking():
        return jsonify(error='请先退出状态估计联合观察'), 409
    if enabled and manual_steering.blocking():
        return jsonify(error='请先归中退出手动舵机测试，再开启巡线'), 409
    if not esp32_serial or not esp32_serial.is_open:
        return jsonify(error='ESP32 串口未连接'), 409
    if enabled and (sensor_state.get('throttle', 1500) != 1500 or sensor_state.get('mode') == 'RC' or
                    brake_sequence_active.is_set() or time.monotonic() < estop_ignore_until):
        return jsonify(error='请先归中油门并退出遥控接管/制动，再开启巡线'), 409
    try:
        with serial_write_lock:
            # Ownership is published before U acquires this UART lock. Read the
            # atomic flag here; acquiring the lab lock would invert lock order.
            if enabled and line_response.snapshot()['request']['status'] not in ('idle','confirmed'):
                return jsonify(error='巡线参数正在更新，等待固件确认后再开启'),409
            if enabled and vehicle_lab.owned:
                return jsonify(error='请先退出状态估计联合观察'), 409
            if enabled and independent_steering.blocking():
                return jsonify(error='请先关闭 IMU/相机独立转向'),409
            if enabled and manual_steering.blocking():
                return jsonify(error='请先归中退出手动舵机测试，再开启巡线'), 409
            request_id = steering_requests.begin(enabled)
            command = f"N{1 if enabled else 0},{request_id}\n".encode('ascii')
            if not enabled:
                command = b'N0\n' + command  # Older firmware can still honor STOP.
            esp32_serial.write(command)
    except OSError as exc:
        steering_requests.fail(request_id, f'串口命令发送失败：{exc}')
        return jsonify(error=str(exc)), 503
    # A successful write is only a request; firmware checks live sensor validity.
    return jsonify(status='requested', message='命令已发送，等待 ESP32 确认（最多3秒）',
                   enabled=enabled, request_id=request_id)


@app.post('/steering/line/config')
def configure_line_response():
    identifier = None
    try:
        with vehicle_lab_operation('line_config'):
            state = sensor_state.get('steering', {})
            if state.get('mode') in ('LINE','YAW') or steering_requests.snapshot().get('status') == 'pending':
                raise ValueError('先关闭巡线并等待确认，再修改参数')
            if independent_steering.blocking() or vehicle_lab.blocking() or manual_steering.blocking() or not encoder_ready():
                raise ValueError('先退出联合观察、手动/IMU测试，恢复正常编码器上报')
            with serial_write_lock:
                identifier, packet = line_response.begin(request.get_json(silent=True))
                if not esp32_serial or not esp32_serial.is_open or esp32_serial.write(packet) != len(packet):
                    raise OSError('参数发送失败或串口未连接')
        return jsonify(line_response.snapshot())
    except (ValueError,OSError) as exc:
        if identifier is not None: line_response.fail(identifier,str(exc))
        return jsonify(error=str(exc)),409


@app.get('/steering/line/config')
def line_response_status():
    return jsonify(line_response.snapshot())


@app.route('/set_throttle', methods=['GET', 'POST'])
def set_throttle():
    global estop_ignore_until
    # 默认油门为 1500 (中位/停止)
    val_str = request.args.get('val', '1500')
    boost_enabled = request.args.get('boost', '0').lower() in ('1', 'true', 'yes', 'on')
    try:
        val = int(val_str)
        # 安全断言保护
        if 1000 <= val <= 2000:
            assist=independent_steering.snapshot()
            if assist['blocking'] and assist['source']=='fusion':
                if val!=1500:
                    return jsonify(status='ignored',message='联合模式请使用目标车速',reason='fusion_owns_throttle'),409
                independent_steering.stop()
                return jsonify(status='success',throttle=1500)
            if val != 1500 and independent_steering.blocking() and not independent_steering.can_drive():
                return jsonify(status='ignored',message='独立转向尚未就绪或已故障，请先关闭重试',reason='independent_not_ready',throttle=1500),409
            if val != 1500 and vehicle_lab.blocking():
                return jsonify(status='ignored', message='联合观察期间动力锁定中位，请先退出观察',
                               reason='vehicle_lab_active', throttle=1500), 409
            if val != 1500 and manual_steering.blocking():
                return jsonify(status='ignored', message='手动舵机测试期间动力锁定中位，请先归中退出',
                               reason='manual_steering_active', throttle=1500), 409
            if brake_sequence_active.is_set():
                print(f"🛡️ 反向制动期间丢弃普通油门指令: {val} us")
                return jsonify({"status": "ignored", "reason": "brake_sequence_active", "throttle": sensor_state["throttle"]}), 409
            if time.monotonic() < estop_ignore_until:
                print(f"🛡️ 急停保护窗口内丢弃普通油门指令: {val} us")
                return jsonify({"status": "ignored", "reason": "estop_active", "throttle": 1500})
            if esp32_serial and esp32_serial.is_open:
                # 按照 ESP32 设定的协议，发送 "T1600\n"
                boost_enabled = boost_enabled and val > 1500
                if boost_enabled:
                    write_esp32_boost(val)
                    print(f"🚀 下发填数增速指令: {val} us")
                else:
                    write_esp32_throttle(val)
                    print(f"🎮 下发油门指令: {val} us")
                return jsonify({"status": "success", "throttle": val, "boost": boost_enabled})
            else:
                return jsonify({"status": "error", "message": "串口未连接"}), 500
        else:
            return jsonify({"status": "error", "message": "油门值越界"}), 400
    except ValueError:
        return jsonify({"status": "error", "message": "无效的油门数值"}), 400
    except Exception as e:
        print(f"⚠️ set_throttle failed: {e}")
        return jsonify({"status": "error", "message": str(e)}), 500


def reverse_brake_sequence(token, source_pwm, brake_pwm):
    try:
        with brake_sequence_lock:
            if token != brake_sequence_token:
                return
            write_esp32_throttle(brake_pwm)
            sensor_state["throttle"] = brake_pwm
        print(f"🚨 [反向制动] 已下发 {brake_pwm} us，来源油门 {source_pwm} us")
        time.sleep(BRAKE_REVERSE_DURATION_SEC)

        with brake_sequence_lock:
            if token != brake_sequence_token:
                return
            write_esp32_throttle(1500)
            sensor_state["throttle"] = 1500
        print("✅ [反向制动] 2秒结束，已归中 1500 us")
    except Exception as e:
        print(f"⚠️ reverse_brake_sequence failed: {e}")
    finally:
        with brake_sequence_lock:
            if token == brake_sequence_token:
                brake_sequence_active.clear()


@app.route('/e_stop', methods=['GET', 'POST'])
def e_stop():
    """前进使用既有制动流程，倒车和联合控制直接归中。"""
    global estop_ignore_until, brake_sequence_token
    assist=independent_steering.snapshot()
    if assist['blocking'] and assist['source']=='fusion':
        estop_ignore_until=time.monotonic()+1.
        try:
            independent_steering.stop(emergency=True)
        except OSError as error:
            return jsonify(status='error',message=str(error)),503
        return jsonify(status='success',throttle=1500,brake_pwm=1500,duration_sec=0)
    if independent_steering.blocking():
        try:independent_steering.stop()
        except OSError:pass
    if esp32_serial and esp32_serial.is_open:
        payload = request.get_json(silent=True) or {}
        requested_pwm = clamp_throttle_value(
            request.args.get('val') or payload.get('val'),
            clamp_throttle_value(sensor_state.get("throttle", 1500))
        )
        sensed_pwm = clamp_throttle_value(sensor_state.get("throttle", 1500))
        source_pwm = requested_pwm if abs(requested_pwm - 1500) >= abs(sensed_pwm - 1500) else sensed_pwm
        if min(requested_pwm, sensed_pwm) < ESC_REVERSE_THRESHOLD_US:
            estop_ignore_until = time.monotonic() + 1.
            try:
                with brake_sequence_lock:
                    brake_sequence_token += 1
                    brake_sequence_active.clear()
                    with serial_write_lock:
                        esp32_serial.reset_output_buffer()
                        esp32_serial.write(b'E\n')
            except OSError as error:
                return jsonify(status='error', message=str(error)), 503
            return jsonify(status='success', source_pwm=source_pwm, brake_pwm=1500, duration_sec=0, throttle=1500)
        brake_pwm = calculate_reverse_brake_pwm(source_pwm)
        estop_ignore_until = time.monotonic() + BRAKE_REVERSE_DURATION_SEC + 0.3

        with brake_sequence_lock:
            brake_sequence_token += 1
            token = brake_sequence_token
            brake_sequence_active.set()

        with serial_write_lock:
            esp32_serial.reset_output_buffer()
            esp32_serial.write(b'N0\n')  # Disable automatic steering before the existing reverse-brake sequence.

        threading.Thread(
            target=reverse_brake_sequence,
            args=(token, source_pwm, brake_pwm),
            daemon=True
        ).start()

        print(f"🚨 [反向制动] source={source_pwm} us -> brake={brake_pwm} us, {BRAKE_REVERSE_DURATION_SEC:.1f}s 后归中")
        return jsonify({
            "status": "success",
            "source_pwm": source_pwm,
            "brake_pwm": brake_pwm,
            "duration_sec": BRAKE_REVERSE_DURATION_SEC,
            "throttle": brake_pwm
        })
    else:
        return jsonify({"status": "error", "message": "串口未连接"}), 500


if __name__ == '__main__':
    try:
        run_dashboard(app, sync_coordinator)
    finally:
        with record_command_lock:
            if fusion_run is not None:
                stop_fusion_record_locked(fusion_run, 'shutdown')
        vehicle_lab.shutdown()
        independent_steering.shutdown()
        for camera in (cam_left, cam_right):
            camera.running = False
            camera.finish_record()
        camera_replay.close()
        for camera in (cam_left, cam_right):
            camera.record_done.wait(3)
        if fusion_run is not None:
            fusion_run.done.wait(3)
        if esp32_serial is not None:
            esp32_serial.close()
