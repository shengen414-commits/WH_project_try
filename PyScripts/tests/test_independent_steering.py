import copy
import tempfile
import json
import unittest
from binascii import crc_hqx
from pathlib import Path
from unittest.mock import Mock,patch
from PyScripts.independent_steering import IndependentSteering,DEFAULTS,validate_settings
from PyScripts.vehicle_state.contracts import VisionObservation
from PyScripts.steering_control_pipeline import (SteeringObservation,camera_observation,
    standalone_proposal,arbitrate,line_observation)


class IndependentSteeringTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.now=10.;self.packets=[]
        self.service=IndependentSteering(Path(self.temp.name)/'independent.json',self.packets.append,
            lambda:(1,self.now,object()),clock=lambda:self.now,autostart=False)
        self.service.set_camera_enabled(True)

    def arm(self,source):
        self.service.start(source);s=self.service.identifier;p=self.service.settings[source]
        bounds=f"low={p['low_us']} high={p['high_us']}"
        self.service.feed(f"[ASSIST_ACK] id={s} action=1 source={1 if source=='imu' else 2} ok=1 lim={p['max_us']} slew={p['slew_us_s']} dir={p['direction']} {bounds} reason=ok")
        return s

    def test_pure_policies_are_opposite_to_error_and_use_separate_gains(self):
        for source,o in [('imu',SteeringObservation('imu',1,10,True,1.,'ok',relative_heading_deg=10,yaw_rate_deg_s=0)),
                         ('camera',camera_observation({'valid':True,'confidence':.9,'lookahead_error_norm':.3,'image_angle_deg':0},1,10))]:
            p=standalone_proposal(o,DEFAULTS[source],10.01)
            self.assertLess(arbitrate(source,p,10.01),0)
            with self.assertRaises(ValueError):arbitrate('fusion',p,10.01)
            self.assertFalse(standalone_proposal(o,DEFAULTS[source],10.51).valid)
        self.assertIsNone(o.relative_heading_deg)
        line=line_observation({'valid':True,'fresh':True,'center_channel':0,'sequence':1},10)
        self.assertEqual(line.line_offset_norm,-1)

    def test_configuration_validation_and_persistence_never_arm(self):
        settings=copy.deepcopy(DEFAULTS['imu']);settings['kp']=7
        self.service.configure('imu',settings)
        restored=IndependentSteering(self.service.path,self.packets.append,lambda:None,autostart=False)
        self.assertEqual(restored.settings['imu']['kp'],7)
        self.assertFalse(restored.blocking());self.assertEqual(self.packets,[])
        for key,value in [('max_us',500),('direction',0),('kp',float('nan')),('slew_us_s',True)]:
            bad={**settings,key:value}
            with self.assertRaises(ValueError):validate_settings('imu',bad)
        with self.assertRaises(ValueError):self.service.start('fusion')

    def test_low_contrast_camera_setting_detects_wide_tape_but_rejects_thin_joint(self):
        import numpy as np

        image = np.full((192, 256), 77, dtype=np.uint8)
        image[:, 116:137] = 67
        self.service.camera = lambda: (1, self.now, image)
        observation, _ = self.service._detect_camera(self.now)
        self.assertFalse(observation.valid)

        camera = {**self.service.settings['camera'], 'min_contrast':6, 'confidence_min':.32}
        self.service.configure('camera', camera)
        self.service.camera = lambda: (2, self.now, image)
        observation, _ = self.service._detect_camera(self.now)
        self.assertTrue(observation.valid, observation.reason)
        self.assertLess(abs(observation.image_near_offset_norm), .03)

        image.fill(77)
        image[:, 126:129] = 67
        self.service.camera = lambda: (3, self.now, image)
        observation, _ = self.service._detect_camera(self.now)
        self.assertFalse(observation.valid)

        legacy = dict(camera)
        del legacy['min_contrast']
        self.service.configure('camera', legacy)
        self.assertEqual(self.service.settings['camera']['min_contrast'], 6)
        with self.assertRaises(ValueError):
            self.service.configure('camera', {**camera, 'min_contrast': 5})

    def test_ack_is_source_session_and_configuration_specific(self):
        self.service.start('camera');sid=self.service.identifier
        self.assertEqual(self.service.phase,'arming')
        self.service.feed(f'[ASSIST_ACK] id={sid+1} action=1 source=2 ok=1 lim=80 slew=400 dir=1 reason=ok')
        self.assertEqual(self.service.phase,'arming')
        self.service.feed(f'[ASSIST_ACK] id={sid} action=1 source=1 ok=1 lim=80 slew=400 dir=1 reason=ok')
        self.assertEqual(self.service.phase,'fault');self.assertTrue(self.service.blocking())

    def test_camera_uses_latest_observation_and_latches_loss_without_auto_resume(self):
        sid=self.arm('camera')
        observation=camera_observation({'valid':True,'confidence':.95,'lookahead_error_norm':.3,'image_angle_deg':0},1,10)
        self.service._camera_observation=lambda now:observation
        self.service.step();self.assertTrue(self.packets[-1].startswith(f'@A2,{sid},1,-'.encode()))
        before=len(self.packets);self.service.step();self.assertEqual(len(self.packets),before)
        self.now=10.16;self.service.step()
        self.assertEqual(self.service.phase,'running')
        self.assertTrue(self.packets[-1].endswith(b',0.0000\n'))
        self.now=11.17;self.service.received=self.now;self.service.step()
        self.assertEqual(self.service.phase,'fault');self.assertEqual(self.packets[-1],f'@A3,{sid}\n'.encode())
        observation=camera_observation({'valid':True,'confidence':1.,'lookahead_error_norm':0,'image_angle_deg':0},2,10.2)
        self.service.step();self.assertEqual(self.packets[-1],f'@A3,{sid}\n'.encode())
        self.service.stop();self.assertTrue(self.service.blocking())
        self.service.feed(f'[FOLLOW_ACK] id={sid} action=0 ok=1')
        self.assertFalse(self.service.blocking())

    def test_imu_waits_for_clock_mapping_and_does_not_invent_lateral_error(self):
        sid=self.arm('imu')
        self.assertEqual(self.service.phase,'calibrating')
        probe=self.service.timer.probe(10.);pid=int(probe[1:])
        self.now=10.004;self.service.feed(f'[SYNC],{pid},1000')
        self.now=10.014;self.service.feed(f'[ASSIST_IMU],{sid},1010,10.0,0.0')
        self.assertEqual(self.service.phase,'running')
        o=self.service.observation
        self.assertIsNone(o.image_offset_norm);self.assertIsNone(o.line_offset_norm)
        self.assertEqual(o.relative_heading_deg,10)
        self.service.step()
        self.assertTrue(any(p.startswith(f'@A2,{sid},1,-'.encode()) for p in self.packets))
        self.service.feed(f'[ASSIST_IMU],{sid},1010,20.0,0.0')
        self.assertEqual(self.service.observation.relative_heading_deg,10)
        self.service.feed(f'[ASSIST_IMU],{sid},10,0.0,0.0')
        self.assertEqual(self.service.phase,'fault')

    def test_old_firmware_timeout_and_missing_camera_never_claim_success(self):
        self.service.camera=lambda:None
        with self.assertRaises(ValueError):self.service.start('camera')
        self.service.start('imu');self.now=13.1;self.service.step()
        self.assertEqual(self.service.phase,'fault');self.assertFalse(self.service.can_drive())

    def test_real_camera_detector_controls_only_from_fresh_detected_tape(self):
        import cv2
        import numpy as np
        from PyScripts.camera_line_detector import BlackTapeDetector,render_overlay
        image=np.full((240,320),210,dtype=np.uint8)
        cv2.rectangle(image,(210,0),(224,239),20,-1)
        BlackTapeDetector().detect(image)
        def fresh_frame():
            # Camera publication races just after the control loop timestamp.
            self.now+=.001
            return (1,self.now,image)
        self.service.camera=fresh_frame
        self.arm('camera')
        with patch('PyScripts.camera_line_detector.render_overlay',wraps=render_overlay) as overlay:
            self.service.camera_step()
        self.service.step()
        self.assertEqual(overlay.call_args.kwargs['control_label'],'STEER gate=OK')
        self.assertIsNotNone(self.service.proposal)
        self.assertLess(self.service.proposal.correction,0)
        self.assertIsNotNone(self.service.jpeg)
        blank=np.full_like(image,210)
        self.service.camera=lambda:(2,self.now,blank)
        self.service.camera_step();self.service.step()
        self.assertEqual(self.service.phase,'running')
        self.now+=1.01;self.service.received=self.now;self.service.step()
        self.assertEqual(self.service.phase,'fault')
        self.assertTrue(self.packets[-1].startswith(b'@A3,'))

    def test_camera_preview_keeps_processing_after_control_fault_and_recovers_from_read_loss(self):
        import numpy as np
        image=np.full((240,320),210,dtype=np.uint8)
        self.service.camera=lambda:(1,self.now,image)
        sid=self.arm('camera')
        self.service.camera_step();self.service.step()
        self.assertEqual(self.service.phase,'running')
        self.now+=1.01;self.service.received=self.now;self.service.step()
        self.assertEqual(self.service.phase,'fault')  # No line: stop control only.
        self.assertTrue(self.service.camera_enabled)
        self.assertIsNone(self.service.preview_jpeg()) # The original frame is over one second old.
        self.assertTrue(self.packets[-1].startswith(f'@A3,{sid}'.encode()))
        packets=list(self.packets)
        self.now+=.25
        image[:,150:163]=20
        self.service.camera=lambda:(2,self.now,image)
        self.service.camera_step();self.service.step()
        self.assertEqual(self.service.phase,'fault')
        self.assertTrue(self.service.snapshot()['camera']['observation']['valid'])
        self.assertEqual(self.packets,packets)  # New valid preview cannot re-arm steering.
        self.service.camera=lambda:None
        self.service.camera_step()
        self.assertIsNotNone(self.service.preview_jpeg()) # Brief capture gaps do not blink the preview.
        self.now+=1.1
        self.assertIsNone(self.service.preview_jpeg())
        self.assertIn('未出图',self.service.snapshot()['camera']['error'])
        self.now+=.25
        self.service.camera=lambda:(3,self.now,image)
        self.service.camera_step()
        self.assertIsNotNone(self.service.preview_jpeg())
        self.assertEqual(self.service.phase,'fault')
        self.service.set_camera_enabled(False)
        self.assertEqual(self.service.phase,'stopping')
        self.assertIsNone(self.service.preview_jpeg())

    def test_camera_capture_switch_and_controllers_have_separate_lifetimes(self):
        owners=[]
        self.service.camera_capture=owners.append
        self.service.set_camera_enabled(False)
        self.assertEqual(owners,[False])
        with self.assertRaisesRegex(ValueError,'下方'):self.service.start('camera')
        self.service.set_camera_enabled(True)
        self.assertEqual(owners,[False,True])
        sid=self.arm('camera')
        self.service.stop()
        self.service.feed(f'[FOLLOW_ACK] id={sid} action=0 ok=1')
        self.assertTrue(self.service.camera_enabled)
        self.assertEqual(owners,[False,True])

    def test_imu_calibration_diagnostics_use_matching_session_and_survive_fault(self):
        sid=self.arm('imu')
        line=f'[ASSIST_ZERO] id={sid} n=140 reset=1 bias=8.20 sd=0.040 a=1.001 reason=collecting'
        self.assertTrue(self.service.feed(line))
        self.assertEqual(self.service.snapshot()['imu_calibration']['samples'],140)
        self.assertFalse(self.service.feed(line.replace(f'id={sid}',f'id={sid+1}')))
        self.service.feed(f'[ASSIST] id={sid} active=1 fault=1 ready=0 reason=gyro_unstable')
        self.assertEqual(self.service.phase,'fault')
        self.assertEqual(self.service.snapshot()['imu_calibration']['bias'],8.2)

    def test_frame_from_previous_enable_generation_cannot_reappear_after_toggle(self):
        observation=camera_observation({'valid':True,'confidence':.95,'lookahead_error_norm':0,'image_angle_deg':0},1,self.now)
        def finish_old_detection(now,publish=None):
            self.service.set_camera_enabled(False)
            self.service.set_camera_enabled(True)
            return observation,b'old-jpeg'
        with patch.object(self.service,'_detect_camera',side_effect=finish_old_detection):
            self.service.camera_step()
        self.assertIsNone(self.service.jpeg)
        self.assertIsNone(self.service.camera_observation)

    def test_optional_zero_diagnostics_cannot_turn_invalid_metrics_into_control_fault(self):
        sid=self.arm('imu')
        for line in [f'[ASSIST_ZERO] id={sid} n=-1 reset=0 bias=0 sd=0 a=1 reason=x',
                     f'[ASSIST_ZERO] id={sid} n=1 reset=0 bias=nan sd=0 a=1 reason=x',
                     f'[ASSIST_ZERO] id={sid} incomplete']:
            self.assertFalse(self.service.feed(line))
            self.assertEqual(self.service.phase,'calibrating')

    def test_legacy_imu_profile_migrates_travel_and_retains_gains_and_camera(self):
        old=copy.deepcopy(DEFAULTS)
        old['imu'].pop('low_us');old['imu'].pop('high_us')
        old['imu'].update(kp=7.,max_us=80,direction=-1)
        old['camera']['max_us']=120
        self.service.path.write_text(json.dumps({'schema':1,'profiles':old}),encoding='utf-8')
        restored=IndependentSteering(self.service.path,self.packets.append,lambda:None,autostart=False)
        self.assertIsNone(restored.error)
        self.assertEqual((restored.settings['imu']['low_us'],restored.settings['imu']['high_us'],restored.settings['imu']['max_us']),(1130,1850,370))
        self.assertEqual((restored.settings['imu']['kp'],restored.settings['imu']['direction']),(7.,-1))
        self.assertEqual(restored.settings['camera'],{**old['camera'],'max_us':370,'low_us':1130,'high_us':1850})
        restored.configure('imu',restored.settings['imu'])
        self.assertEqual(json.loads(self.service.path.read_text())['schema'],5)
        restored.settings['imu']['max_us']=200
        restored.configure('imu',restored.settings['imu'])
        again=IndependentSteering(self.service.path,self.packets.append,lambda:None,autostart=False)
        self.assertEqual(again.settings['imu']['max_us'],200) # Migration only once, explicit later choices persist.

    def test_imu_travel_is_transmitted_and_must_be_acknowledged(self):
        self.service.start('imu');sid=self.service.identifier
        self.assertEqual(self.packets[-1],f'@A1,1,{sid},370,400,1,1130,1850\n'.encode())
        self.service.feed(f'[ASSIST_ACK] id={sid} action=1 source=1 ok=1 lim=370 slew=400 dir=1 low=1200 high=1800 reason=ok')
        self.assertEqual(self.service.phase,'fault')
        self.assertIsNone(self.service.snapshot()['output_limits'])
        for low,high in [(1099,1850),(1130,1901),(1500,1850),(1130,1500),(True,1850)]:
            with self.assertRaises(ValueError):validate_settings('imu',{**DEFAULTS['imu'],'low_us':low,'high_us':high})

    def test_schema_two_migrates_only_camera_and_schema_three_retains_custom_values(self):
        saved=copy.deepcopy(DEFAULTS)
        saved['imu'].update(max_us=200,kp=8,low_us=1200,high_us=1800)
        saved['camera'].pop('low_us');saved['camera'].pop('high_us')
        saved['camera'].update(max_us=80,kp=250)
        self.service.path.write_text(json.dumps({'schema':2,'profiles':saved}),encoding='utf-8')
        restored=IndependentSteering(self.service.path,self.packets.append,lambda:None,autostart=False)
        self.assertIsNone(restored.error)
        self.assertEqual(restored.settings['imu'],saved['imu'])
        self.assertEqual(restored.settings['camera']['max_us'],370)
        self.assertEqual(restored.settings['camera']['kp'],250)
        restored.configure('camera',{**restored.settings['camera'],'max_us':220})
        again=IndependentSteering(self.service.path,self.packets.append,lambda:None,autostart=False)
        self.assertEqual(again.settings['camera']['max_us'],220)
        self.service.start('camera');sid=self.service.identifier
        self.assertEqual(self.packets[-1],f'@A1,2,{sid},370,400,1,1130,1850\n'.encode())

    def test_camera_diagnostics_show_cancellation_without_changing_control_policy(self):
        o=camera_observation({'valid':True,'confidence':.95,'lookahead_error_norm':-.23,'image_angle_deg':20.},1,10.)
        p=standalone_proposal(o,{**DEFAULTS['camera'],'kp':200.,'kd':2.},10.)
        self.assertAlmostEqual(p.lateral_us,40.)
        self.assertAlmostEqual(p.heading_us,-40.)
        self.assertAlmostEqual(p.requested_us,0.)
        self.assertAlmostEqual(p.correction,0.)
        p=standalone_proposal(o,{**DEFAULTS['camera'],'kp':200.,'kd':100.},10.)
        self.assertEqual(p.limited_us,-370.)
        self.assertEqual(p.correction,-1.)

    def test_camera_migrates_default_geometry_and_keeps_custom_values(self):
        profiles=copy.deepcopy(DEFAULTS)
        profiles['camera'].update(roi_top=.35,lookahead=.4,kp=370)
        for schema,top,lookahead,expected in (
            (4,.35,.4,(.25,.28)), (4,.32,.4,(.32,.4)), (5,.35,.4,(.35,.4)),
        ):
            with self.subTest(schema=schema,top=top):
                profiles['camera'].update(roi_top=top,lookahead=lookahead)
                self.service.path.write_text(json.dumps({'schema':schema,'profiles':profiles}),encoding='utf-8')
                restored=IndependentSteering(self.service.path,self.packets.append,lambda:None,autostart=False)
                camera=restored.settings['camera']
                self.assertEqual((camera['roi_top'],camera['lookahead']),expected)
                self.assertEqual(camera['kp'],370)
                self.assertEqual(restored.settings['fusion']['roi_top'],top)
                restored.configure('camera',{**camera,'roi_top':.3})
                saved=IndependentSteering(self.service.path,self.packets.append,lambda:None,autostart=False)
                self.assertEqual(saved.settings['fusion']['roi_top'],top)

    def test_camera_parallel_offset_keeps_lateral_correction_in_both_directions(self):
        settings={**DEFAULTS['camera'],'kp':200.,'kd':20.}
        for side in (-1,1):
            result={'valid':True,'confidence':.9,'near_error_norm':side*.421,
                    'lookahead_error_norm':side*.264,'image_angle_deg':-side*13.}
            observation=camera_observation(result,1,10.)
            p=standalone_proposal(observation,settings,10.)
            self.assertAlmostEqual(p.image_control_offset_norm,side*(.8*.264+.2*.421))
            self.assertAlmostEqual(p.requested_us,p.lateral_us/2)
            self.assertTrue(p.heading_limited)
            self.assertLess(side*p.requested_us,-20.)
        # A line passing across the target still permits the heading correction.
        crossing=camera_observation(
            {**result,'near_error_norm':.18,'lookahead_error_norm':-.10,'image_angle_deg':10.},2,10.)
        p=standalone_proposal(crossing,settings,10.)
        self.assertFalse(p.heading_limited)
        self.assertEqual(p.heading_us,-200.)

    def test_camera_geometry_moves_roi_and_control_point_farther(self):
        import cv2
        import numpy as np
        from PyScripts.camera_line_detector import BlackTapeDetector,DetectorConfig
        image=np.full((240,320),210,dtype=np.uint8)
        cv2.line(image,(174,0),(225,239),12,13)
        old=BlackTapeDetector(DetectorConfig(roi_top=.35,lookahead=.4)).detect(image)[0]
        new=BlackTapeDetector(DetectorConfig(roi_top=DEFAULTS['camera']['roi_top'],
                                           lookahead=DEFAULTS['camera']['lookahead'])).detect(image)[0]
        self.assertTrue(old['valid'])
        self.assertTrue(new['valid'])
        self.assertLess(new['roi'][1],old['roi'][1])
        self.assertLess(new['lookahead_xy'][1],old['lookahead_xy'][1]-20)
        self.assertAlmostEqual(new['near_xy'][1],old['near_xy'][1],delta=4)

    def test_low_confidence_keeps_preview_but_stops_control_and_preview_has_bounded_age(self):
        sid=self.arm('camera')
        observation=camera_observation({'valid':True,'confidence':.60,'lookahead_error_norm':-.2,'image_angle_deg':10.},1,self.now,.65)
        with patch.object(self.service,'_detect_camera',return_value=(observation,b'jpeg')):
            self.service.camera_step()
        self.service.step()
        self.assertEqual(self.service.phase,'running')
        self.now+=.51
        self.assertTrue(self.service.snapshot()['camera']['preview_stale'])
        self.now+=.50;self.service.received=self.now;self.service.step()
        self.assertEqual(self.service.phase,'fault')
        self.assertEqual(self.service.camera_observation.reason,'low_confidence')
        self.assertIsNone(self.service.preview_jpeg())
        self.assertEqual(self.packets[-1],f'@A3,{sid}\n'.encode())
        self.now+=.3
        self.assertTrue(self.service.snapshot()['camera']['preview_stale'])
        self.assertIsNone(self.service.preview_jpeg())
        self.now+=.8
        self.assertIsNone(self.service.preview_jpeg())
        self.assertEqual(self.service.phase,'fault')

    def test_fault_reason_survives_generic_firmware_acknowledgement(self):
        sid=self.arm('camera')
        self.service._fail('观测无效：observation_stale')
        self.service.feed(f'[ASSIST] id={sid} active=1 fault=1 ready=1 reason=host_sensor_invalid')
        self.assertEqual(self.service.message,'观测无效：observation_stale')
        self.assertEqual(self.service.snapshot()['fault_detail']['reason'],self.service.message)

    def test_setting_new_confidence_invalidates_old_inflight_classification(self):
        old=camera_observation({'valid':True,'confidence':.4,'lookahead_error_norm':0,'image_angle_deg':0},1,self.now,.65)
        self.service.camera_observation=old
        generation=self.service.camera_generation
        self.service.configure('camera',{**DEFAULTS['camera'],'confidence_min':.3})
        self.assertIsNone(self.service.camera_observation)
        self.assertGreater(self.service.camera_generation,generation)

    def test_slow_camera_uses_new_fresh_results_without_faulting_on_old_repeats(self):
        sid=self.arm('camera')
        current=[None]
        self.service._camera_observation=lambda now:current[0]
        for seq in range(1,5):
            # A 104ms detector running at roughly 8Hz, as on the user's device.
            current[0]=camera_observation({'valid':True,'confidence':.59,'lookahead_error_norm':-.2,'image_angle_deg':5.},seq,self.now-.104,.35)
            self.service.step()
            self.assertEqual(self.service.phase,'running')
            sent=len(self.packets)
            self.now+=.08;self.service.step() # Last result is now 184ms old, already sent.
            self.assertEqual(self.service.phase,'running')
            self.assertEqual(len(self.packets),sent)
            self.now+=.045
        self.now+=.26;self.service.received=self.now;self.service.step()
        self.assertEqual(self.service.phase,'running')
        self.now+=1.01;self.service.received=self.now;self.service.step()
        self.assertEqual(self.service.phase,'fault')

    def test_camera_worker_submits_immediately_after_detection(self):
        sid=self.arm('camera')
        def detect_once():
            read_at=self.now
            self.now+=.104
            self.service.camera_observation=camera_observation({'valid':True,'confidence':.59,'lookahead_error_norm':-.2,'image_angle_deg':5.},1,read_at,.35)
            self.service.camera_shutdown.set()
        with patch.object(self.service,'camera_step',side_effect=detect_once):
            self.service._camera_work()
        self.assertEqual(self.service.phase,'running')
        self.assertTrue(self.packets[-1].startswith(f'@A2,{sid},'.encode()))

    def test_arm_rejection_retains_actual_and_expected_fields(self):
        self.service.start('camera');sid=self.service.identifier
        self.service.feed(f'[ASSIST_ACK] id={sid} action=1 source=2 ok=0 lim=80 slew=400 dir=1 reason=controller_owned')
        state=self.service.snapshot()
        self.assertEqual(state['request']['expected']['lim'],370)
        self.assertEqual(state['request']['ack']['lim'],'80')
        self.assertIn('controller_owned',state['message'])
        self.assertIn('lim:请求370/回包80',state['message'])
        self.assertIn('low:请求1130/回包缺失',state['message'])

    def test_camera_start_discards_old_preflight_result_before_arm(self):
        self.service.camera_observation=camera_observation({'valid':True,'confidence':.59,'lookahead_error_norm':0,'image_angle_deg':0},1,self.now-.4,.35)
        self.service.start('camera')
        self.assertIsNone(self.service.camera_observation)

    def test_source_specific_freshness_boundaries(self):
        for source,age,valid in [('camera',.499,True),('camera',.501,False),('imu',.149,True),('imu',.151,False)]:
            o=SteeringObservation(source,1,10.,True,1.,'ok',image_offset_norm=.2,image_heading_deg=0.,relative_heading_deg=10.,yaw_rate_deg_s=0.)
            p=standalone_proposal(o,DEFAULTS[source],10.+age)
            self.assertEqual(p.valid,valid)
            if valid:arbitrate(source,p,10.+age)
            else:
                with self.assertRaises(ValueError):arbitrate(source,p,10.+age)

    def test_fusion_trace_projects_wrap_without_affecting_control_clock(self):
        service = self.service
        service.source, service.identifier, service.speed_request = 'fusion', 7, .5
        send_ns = 4_294_967_300_000_000
        probe_id = int(service.timer.probe(send_ns/1e9)[1:])
        received_ns = send_ns + 4_000_000
        self.assertTrue(service.timer.reply(probe_id, 4, received_ns/1e9))
        status = service.timer.status(received_ns/1e9)
        target, stamp, uncertainty = service.fusion_trace_timing(7, 0xffffffff, received_ns)
        self.assertEqual(target, .5)
        self.assertAlmostEqual(stamp, send_ns-3_000_000, delta=2)
        self.assertEqual(uncertainty, status['uncertainty_ms'])
        self.assertEqual(service.fusion_trace_timing(7, 0xffffff00-2_000, received_ns), (.5, None, None))
        self.assertEqual(service.timer.status(received_ns/1e9), status)

    def test_fusion_sends_clocked_observations_without_host_pwm_targets(self):
        self.service.fusion_profile=lambda:{
            'geometry':dict(line_pitch_m=.012,line_x_m=.25,line_y_m=0,
                            meters_per_count=.001,encoder_sign=1,wheelbase_m=.30),
            'camera':{}}
        vision=Mock(latest=None,timing=None)
        self.service.fusion_capture=Mock()
        with patch('PyScripts.independent_steering.FusionVision',return_value=vision) as make_vision:
            self.service.start('fusion')
        on_observation=make_vision.call_args.kwargs['on_observation']
        self.assertFalse(self.service.fusion_wakeup.is_set())
        on_observation()
        self.assertTrue(self.service.fusion_wakeup.is_set())
        sid=self.service.identifier
        self.service.feed(f'[ASSIST_ACK] id={sid} action=1 ok=1 source=3 lim=140 slew=400 dir=1 low=1130 high=1850')
        with self.assertRaises(ValueError):self.service.set_fusion_speed(.4)
        self.service.step()
        self.assertTrue(any(p.startswith(f'@A5,{sid},1,0.000,'.encode()) for p in self.packets))
        vision.latest=VisionObservation(self.now-.04,1,.03,.02,(.01,0,0,.01),.9)
        vision.timing=(1,self.now-.005,1.,2.,3.)
        with patch.object(self.service.timer,'status',return_value={'valid':True,'offset_s':1.,'uncertainty_ms':3.}):
            self.service.step()
            self.service.step()
            vision.latest=VisionObservation(self.now-.3,2,.03,.02,(.01,0,0,.01),.9)
            self.service.step()
        observations=[p for p in self.packets if p.startswith(b'@A4,')]
        self.assertEqual(len(observations),1)
        body,crc=observations[0][1:].strip().rsplit(b',',1)
        self.assertEqual(int(crc),crc_hqx(body,0xffff))
        self.assertEqual(int(body.split(b',')[3]),8957)
        self.assertFalse(any(p.startswith(b'@A2,') for p in self.packets))
        self.assertFalse(self.service.feed('[FUT],bad'))
        self.assertFalse(self.service.feed(f'[FUT],{sid+1},1,48,7000,10,12,340,2'))
        self.assertEqual(self.service.phase,'calibrating')
        self.now+=.08
        status_at=self.service.received
        self.assertTrue(self.service.feed(f'[FUT],{sid},1,48,7000,10,12,340,2'))
        self.assertEqual(self.service.received,status_at)
        diagnostic=self.service.snapshot()['fusion']['timing']
        self.assertEqual(diagnostic['esp32']['exposure_to_pwm_ms'],55)
        self.assertEqual(diagnostic['esp32']['peak_period_ms'],12)
        self.assertEqual(diagnostic['matched_host']['detector_ms'],2)
        self.assertAlmostEqual(diagnostic['matched_host']['wait_to_send_ms'],5)
        self.assertTrue(self.service.feed(f'[FUT],{sid},1,48,7000,10,12,340,2,200,6'))
        extended=self.service.snapshot()['fusion']['timing']['esp32']
        self.assertEqual(extended['speed_setpoint_m_s'],.2)
        self.assertTrue(extended['camera_confirming'])
        self.assertTrue(extended['line_usable'])
        self.assertFalse(extended['camera_fresh'])
        self.service.feed(f'[ASSIST] id={sid} source=3 active=1 fault=0 ready=1')
        self.service.set_fusion_speed(.4)
        self.service.step()
        self.assertTrue(self.packets[-1].startswith(f'@A5,{sid},2,0.400,'.encode()))
        self.service.stop(emergency=True)
        self.assertEqual(self.packets[-1],b'E\n')
        self.service.feed(f'[ASSIST] id={sid} source=3 active=0 fault=0 ready=0')
        self.assertFalse(self.service.blocking())

    def test_camera_loss_sends_neutral_and_recovers_without_rearming(self):
        sid=self.arm('camera')
        def frame(seq,valid=True):
            self.service.camera_observation=camera_observation({'valid':valid,'reason':'no_line','confidence':.95 if valid else 0.,'lookahead_error_norm':-.3,'image_angle_deg':0},seq,self.now)
        frame(1);self.service.step()
        self.now+=.05;frame(2,False);self.service.step()
        self.assertEqual(self.service.phase,'running')
        self.assertTrue(self.packets[-1].endswith(b',0.0000\n'))
        self.assertFalse(self.service.can_drive())
        for _ in range(8):
            self.now+=.1;self.service.received=self.now;self.service.step()
            self.assertEqual(self.service.phase,'running')
            self.assertTrue(self.packets[-1].endswith(b',0.0000\n'))
        self.now+=.05;frame(3);self.service.step()
        self.assertEqual(self.service.identifier,sid)
        self.assertIsNone(self.service.camera_invalid_since)
        self.assertGreater(self.service.proposal.correction,0)
        self.now+=.05;frame(4,False);self.service.step()
        self.now+=1.001;self.service.received=self.now;self.service.step()
        self.assertEqual(self.service.phase,'fault')
        frame(5);self.service.step()
        self.assertEqual(self.service.phase,'fault')
        self.assertEqual(self.packets[-1],f'@A3,{sid}\n'.encode())

    def test_control_published_before_slow_overlay(self):
        sid=self.arm('camera')
        observation=camera_observation({'valid':True,'confidence':.95,'lookahead_error_norm':-.3,'image_angle_deg':0},1,self.now)
        def detect(now,publish=None):
            self.now+=.1
            publish(observation)
            self.assertTrue(self.packets[-1].startswith(f'@A2,{sid},'.encode()))
            self.now+=.3 # Encoding has not delayed the first control submission.
            return observation,b'jpeg'
        with patch.object(self.service,'_detect_camera',side_effect=detect):self.service.camera_step()
        self.assertEqual(self.service.phase,'running')

    def test_camera_read_errors_and_no_frames_use_same_grace(self):
        self.arm('camera');self.service.camera_error='相机读取失败'
        self.service.step()
        self.assertEqual(self.service.phase,'running')
        self.assertTrue(self.packets[-1].endswith(b',0.0000\n'))
        self.now+=1.001;self.service.received=self.now;self.service.step()
        self.assertEqual(self.service.phase,'fault')


if __name__=='__main__':unittest.main()
