import tempfile
import threading
import time
import unittest
from pathlib import Path

import numpy as np

from PyScripts.camera_line_detector import DetectorConfig, render_overlay
from PyScripts.ground_band_detector import GroundBandDetector
from PyScripts.fusion_vision import FusionVision
from PyScripts.independent_steering import IndependentSteering


def calibration():
    return {
        'schema': 1, 'reference': 'rear_axle_x_forward_y_left_m', 'image_size': [640,480],
        'camera_matrix': [[600,0,320],[0,600,240],[0,0,1]], 'dist_coeffs': [0]*5,
        'homography': [[0,-.0016,.9],[-.001,0,.32],[0,0,1]],
        'image_hull': [[126,60],[514,60],[514,370],[126,370]],
        'validation_max_m': .003, 'latency_ms': None,
    }


def floor_frame():
    v, u = np.ogrid[:480,:640]
    floor = 91 + .017 * u + 4 * np.sin(v / 55)
    return floor, .9-.0016*v, .32-.001*u


class GroundBandTests(unittest.TestCase):
    def test_weak_stripe_with_short_glare_is_detected_and_reprojects_with_correct_sign(self):
        floor, x, y = floor_frame()
        band = np.abs(y - (.018 + .12 * (x-.55))) < .025
        image = np.where(band, floor-6, floor)
        image[220:243, 265:320] = 170
        detector = GroundBandDetector(DetectorConfig(), calibration(), 50)
        result = detector.detect(image.astype(np.uint8))[0]
        self.assertTrue(result['valid'], result['reason'])
        self.assertGreater(result['near_error_norm'], 0)
        self.assertLess(result['lookahead_error_norm'], result['near_error_norm'])
        self.assertLess(result['image_angle_deg'], 0)
        self.assertGreater(result['confidence'], .32)
        self.assertEqual(render_overlay(image.astype(np.uint8), result, detector.config).shape,
                         (480,640,3))

    def test_bare_floor_thin_seam_and_long_occlusion_do_not_create_a_line(self):
        floor, x, y = floor_frame()
        detector = GroundBandDetector(DetectorConfig(), calibration())
        seam = np.where(np.abs(y) < .002, floor-60, floor)
        occluded = np.where((np.abs(y) < .025) & ((x < .39) | (x > .71)), floor-15, floor)
        for image in (floor, seam, occluded):
            self.assertFalse(detector.detect(image.astype(np.uint8))[0]['valid'])

    def test_two_similar_stripes_are_ambiguous(self):
        floor, _, y = floor_frame()
        detector = GroundBandDetector(DetectorConfig(), calibration(), 40)
        image = np.where((np.abs(y-.065) < .02) | (np.abs(y+.065) < .02), floor-13, floor)
        result = detector.detect(image.astype(np.uint8))[0]
        self.assertEqual(result['reason'], 'ambiguous_lines')

    def test_independent_search_can_read_a_stripe_to_the_side_of_calibrated_region(self):
        cal = {**calibration(), 'image_hull': [[270,60],[370,60],[370,370],[270,370]]}
        floor, _, y = floor_frame()
        image = np.where(np.abs(y-.07) < .025, floor-13, floor).astype(np.uint8)
        strict = GroundBandDetector(DetectorConfig(), cal, 50)
        extended = GroundBandDetector(DetectorConfig(), cal, 50, extend_search=True)
        self.assertFalse(strict.detect(image)[0]['valid'])
        result = extended.detect(image)[0]
        self.assertTrue(result['valid'], result['reason'])
        self.assertIn('ground_search_hull', result)
        self.assertLess(result['near_error_norm'], -.15)

    def test_independent_auto_width_keeps_the_near_limit_and_looks_further_ahead(self):
        cal = {**calibration(), 'image_hull': [[260,150],[380,150],[380,370],[260,370]]}
        floor, _, y = floor_frame()
        image = np.where(np.abs(y-.008)<.025, floor-13, floor).astype(np.uint8)
        strict = GroundBandDetector(DetectorConfig(), cal)
        extended = GroundBandDetector(DetectorConfig(), cal, extend_search=True)
        a = strict.detect(image)[0]
        b = extended.detect(image)[0]
        self.assertTrue(a['valid'], a['reason'])
        self.assertTrue(b['valid'], b['reason'])
        self.assertAlmostEqual(extended.x[0], strict.x[0])
        self.assertGreater(extended.x[-1] - strict.x[-1], .28)
        self.assertLess(b['lookahead_xy'][1], a['lookahead_xy'][1]-70)
        self.assertEqual(a['ground_width_mm'], b['ground_width_mm'])

    def test_fusion_band_publishes_calibrated_observation_and_clears_it_on_loss(self):
        settings = {'detector_mode':'ground_band', 'tape_width_mm':50}
        floor, _, y = floor_frame()
        image = np.where(np.abs(y-.025) < .025, floor-13, floor).astype(np.uint8)
        ready = threading.Event()
        with self.assertRaisesRegex(ValueError, '曝光至读帧延迟'):
            FusionVision(lambda:None, calibration(), settings)
        packet = (1, time.monotonic(), image)
        vision = FusionVision(lambda:packet, {**calibration(), 'latency_ms':30}, settings,
                              on_observation=ready.set)
        self.addCleanup(vision.close)
        self.assertTrue(ready.wait(1))
        self.assertEqual(vision.latest.sequence, 1)
        self.assertAlmostEqual(vision.latest.time_s, packet[1]-.03)
        self.assertAlmostEqual(vision.latest.lateral_error_m, -.025, delta=.01)
        packet = (2, time.monotonic(), floor.astype(np.uint8))
        wait_until = time.monotonic()+1
        while vision.latest is not None and time.monotonic() < wait_until:
            time.sleep(.005)
        self.assertIsNone(vision.latest)
        self.assertIn('没有连续', vision.error)

    def test_independent_preview_reads_profile_and_rejects_wrong_capture_size(self):
        floor, _, y = floor_frame()
        image = np.where(np.abs(y-.025) < .025, floor-10, floor).astype(np.uint8)
        packets = []
        with tempfile.TemporaryDirectory() as folder:
            service = IndependentSteering(Path(folder)/'camera.json', packets.append,
                lambda:(1, 10., image), clock=lambda:10., autostart=False,
                fusion_profile=lambda:{'camera':calibration()})
            service.configure('camera', {**service.settings['camera'], 'detector_mode':'ground_band',
                                         'tape_width_mm':50, 'confidence_min':.32})
            observation, _ = service._detect_camera(10.)
            self.assertTrue(observation.valid, observation.reason)
            self.assertEqual(packets, [])
            service.camera=lambda:(2, 10., image[::2, ::2])
            with self.assertRaisesRegex(ValueError, '分辨率'):
                service._detect_camera(10.)

