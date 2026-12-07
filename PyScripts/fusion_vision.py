"""Run the selected visual detector and publish one immutable ground observation."""
import os
from pathlib import Path
import subprocess
import threading
import time

try:
    from .vehicle_state.vision import ground_observation, validate_camera
except ImportError:
    from vehicle_state.vision import ground_observation, validate_camera


class FusionVision:
    def __init__(self, camera, calibration, settings, clock=time.monotonic, on_observation=None):
        self.camera = camera
        self.calibration = validate_camera(calibration)
        if self.calibration['latency_ms'] is None:
            raise ValueError('联合转向需要标定左相机的曝光至读帧延迟')
        self.clock = clock
        self.settings = settings
        self.latest = None
        self.timing = None
        self.on_observation = on_observation
        self.error = None
        self.stop_event = threading.Event()
        self.process = None
        self.band_detector = None
        if settings.get('detector_mode') == 'ground_band':
            try:
                from .camera_line_detector import DetectorConfig
                from .ground_band_detector import GroundBandDetector
            except ImportError:
                from camera_line_detector import DetectorConfig
                from ground_band_detector import GroundBandDetector
            self.band_detector = GroundBandDetector(
                DetectorConfig(), self.calibration, settings.get('tape_width_mm', 0))
            if not self.band_detector.templates:
                raise ValueError('左相机实测标定区太窄，无法容纳胶带和两侧地面')
        else:
            self.process = self._open_native()
        self.thread = threading.Thread(target=self._work, name='fusion-vision', daemon=True)
        self.thread.start()

    def _open_native(self):
        suffix = '.exe' if os.name == 'nt' else ''
        default = Path(__file__).resolve().parent / 'native' / ('line_detector'+suffix)
        binary = Path(os.environ.get('CAR_NATIVE_LINE_DETECTOR', default)).resolve()
        if not binary.is_file():
            raise ValueError('没有找到 C++ 中线程序，请先编译 PyScripts/native/line_detector.cpp')
        options = {'creationflags': subprocess.CREATE_NO_WINDOW} if os.name == 'nt' else {}
        return subprocess.Popen([str(binary)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, **options)

    def _detect(self, image):
        if self.band_detector is not None:
            result, _, _ = self.band_detector.detect(image)
            if not result['valid']:
                reasons = {'ambiguous_lines':'暗带匹配存在多条候选线',
                           'ground_band_no_match':'实测标定区内没有连续的直线暗带'}
                raise ValueError(reasons.get(result['reason'], result['reason']))
            return result
        params = f"{self.settings['roi_top']:.4f} {self.settings['max_width']:.4f}\n".encode('ascii')
        self.process.stdin.write(params+image.tobytes())
        self.process.stdin.flush()
        fields = self.process.stdout.readline(1024).split()
        if not fields:
            raise OSError('C++ 中线进程已退出')
        if fields == [b'0']:
            raise ValueError('C++ 检测未找到可信的直线胶带')
        try:
            count, confidence = int(fields[0]), float(fields[1])
            if not 6 <= count <= 18 or len(fields) != 2+2*count:
                raise ValueError('invalid point count')
            points = [(float(fields[i]), float(fields[i+1])) for i in range(2,len(fields),2)]
        except (ValueError,IndexError) as exc:
            raise OSError('C++ 中线进程返回了异常数据') from exc
        return dict(points=points, width=256, height=192, valid=True, confidence=confidence)

    def _work(self):
        import cv2

        last = None
        try:
            while not self.stop_event.is_set():
                started = self.clock()
                packet = self.camera()
                if packet is not None and packet[0] != last and 0 <= started-packet[1] < .15:
                    last, read_at, frame = packet
                    h,w = frame.shape[:2]
                    image = cv2.resize(frame, (256,192), interpolation=cv2.INTER_AREA)
                    if image.ndim == 3:
                        image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
                    prepared = self.clock()
                    try:
                        if [w,h] != self.calibration['image_size']:
                            raise ValueError('图像分辨率已变化，请重新标定')
                        result = self._detect(image)
                        detected = self.clock()
                        observation = ground_observation(result, (w,h), self.calibration, read_at, last)
                    except ValueError as exc:
                        self.latest = None
                        self.error = str(exc)
                    else:
                        ready = self.clock()
                        self.timing = (last, ready, (prepared-started)*1000,
                                       (detected-prepared)*1000, (ready-detected)*1000)
                        self.latest = observation
                        self.error = None
                        if self.on_observation is not None:
                            self.on_observation()
                self.stop_event.wait(max(.003, .04-(self.clock()-started)))
        except (OSError, ValueError, cv2.error) as exc:
            self.latest = None
            self.error = str(exc)

    def close(self):
        self.stop_event.set()
        if self.process is not None:
            if self.process.poll() is None:
                self.process.kill()
            self.process.wait(timeout=1)
        self.thread.join(timeout=1)
        if self.process is not None and not self.thread.is_alive():
            self.process.stdin.close()
            self.process.stdout.close()
