import json
import tempfile
import unittest
from contextlib import contextmanager
from pathlib import Path
from unittest.mock import Mock, patch
from flask import Flask
from PyScripts.vehicle_state.profile import ProfileStore
from PyScripts.vehicle_state.service import VehicleLab
from PyScripts.vehicle_state.web import register_vehicle_lab


class VehicleLabWebTests(unittest.TestCase):
    def setUp(self):
        self.directory=tempfile.TemporaryDirectory()
        self.root=Path(self.directory.name)
        self.now=[10.]
        self.writes=[]
        self.lab=VehicleLab(ProfileStore(self.root/'profile.json'),self.root,self.writes.append,clock=lambda:self.now[0])
        self.manual={'active':False,'fresh':False,'ready':False,'precise':False}
        @contextmanager
        def operation(_): yield
        project=Path(__file__).resolve().parents[1]
        app=Flask(__name__,template_folder=str(project/'templates'),static_folder=str(project/'static'))
        register_vehicle_lab(app,self.lab,operation,lambda:self.manual)
        self.client=app.test_client()

    def tearDown(self):
        self.lab.shutdown(2)
        if self.lab.trace:
            self.lab.trace.close(); self.assertTrue(self.lab.trace.done.wait(2))
        self.directory.cleanup()

    def test_observation_requires_firmware_confirmation_zero_and_exit_confirmation(self):
        response=self.client.post('/vehicle-lab/command',json={'action':'start'})
        self.assertEqual(response.status_code,200)
        self.assertEqual(response.json['request']['status'],'pending')
        self.assertFalse(response.json['active'])
        self.assertTrue(self.writes[0].startswith(b'U\n!'))
        self.lab.feed('[ENC],0,1000,0',10.)
        self.assertTrue(self.lab.owned) # Queued normal data cannot confirm entry/exit.
        self.lab.feed('[LAB],1000,1,0',10.)
        self.assertTrue(self.lab.status()['active'])
        self.assertEqual(self.client.post('/vehicle-lab/command',json={'action':'zero'}).status_code,200)
        self.lab.feed('[LAB],1020,1,0',10.02)
        self.assertEqual(self.lab.request['status'],'pending')
        self.lab.feed('[LAB],1040,1,1',10.04)
        self.lab.feed('[LAB],3000,1,0',12.)
        self.assertEqual(self.lab.request['status'],'confirmed')
        self.client.post('/vehicle-lab/command',json={'action':'stop'})
        self.assertTrue(self.lab.blocking())
        self.lab.feed('[ENC],1,3001,0',12.001)
        self.assertFalse(self.lab.blocking())
        self.assertEqual(self.writes[-1],b'R\n')

    def test_sensor_switches_reset_estimator_and_do_not_send_actuator_commands(self):
        settings={'line':True,'imu':False,'camera':False}
        response=self.client.post('/vehicle-lab/channels',json=settings)
        self.assertEqual(response.status_code,200)
        self.assertEqual(response.json['channels'],settings)
        self.assertEqual(self.writes,[])
        self.assertIsNone(self.lab.jpeg)
        self.lab.owned=True
        self.lab.feed('[IMU],1000,0,0,-1,0,0,0,25,0,OK',10.)
        self.assertNotIn('imu',self.lab.raw)
        self.assertEqual(self.client.post('/vehicle-lab/channels',json={'line':1,'imu':True,'camera':True}).status_code,409)

    def test_wide_centered_tape_is_a_valid_joint_line_observation(self):
        self.lab.owned = True
        self.lab.feed('[LAB],1000,1,0',10.)
        self.now[0] = 10.02
        self.lab.feed('[OBS],1,1020,0,188,60,1020,1500,1500,1200,1800')
        line = self.client.get('/vehicle-lab/status').json['raw']['line']
        self.assertEqual(line['reason'], 'valid')
        self.assertEqual(line['center_channel'], 3.5)
        self.assertEqual(line['raw_mask'], 188)
        self.now[0] += .02
        self.lab.feed('[OBS],2,1040,0,252,124,1040,1500,1500,1200,1800')
        line = self.client.get('/vehicle-lab/status').json['raw']['line']
        self.assertEqual(line['reason'], 'valid')
        self.assertEqual(line['center_channel'], 4)
        self.now[0] += .02
        self.lab.feed('[OBS],3,1060,0,126,126,1060,1500,1500,1200,1800')
        line = self.client.get('/vehicle-lab/status').json['raw']['line']
        self.assertEqual(line['reason'], 'too_wide')

    def test_encoder_capture_requires_current_observation_epoch_and_fresh_count(self):
        self.lab.owned = True
        self.lab.feed('[LAB],1000,1,0',10.)
        probe = self.lab.timer.probe(10.)
        self.lab.feed(f'[SYNC],{int(probe[1:])},1000',10.004)
        self.now[0] = 10.014
        self.lab.feed('[OBS],7,1010,-812,24,24,1010,1500,1500,1200,1800')
        response = self.client.get('/vehicle-lab/status').json
        self.assertEqual(response['encoder_sample'], {'session': self.lab.session, 'epoch': 0, 'count': -812})
        self.now[0] += .3
        response = self.client.get('/vehicle-lab/status').json
        self.assertTrue(response['fresh'])
        self.assertIsNone(response['encoder_sample'])
        self.now[0] = 10.324
        self.lab.feed('[OBS],8,1320,-900,24,24,1320,1500,1500,1200,1800')
        self.assertEqual(self.client.get('/vehicle-lab/status').json['encoder_sample']['count'], -900)
        self.lab.feed('[OBS],1,10,3,24,24,10,1500,1500,1200,1800')
        self.assertIsNone(self.client.get('/vehicle-lab/status').json['encoder_sample'])

    def test_actuator_status_reports_only_confirmed_settled_measurement_reference(self):
        self.manual.update(active=True,fresh=True,ready=True,precise=True,center_us=1500,target_us=1520,
                           request={'id':71,'status':'confirmed','confirmed_at':9.9})
        self.assertIsNone(self.client.get('/vehicle-lab/status').json['manual_point'])
        self.now[0] += .5
        result = self.client.get('/vehicle-lab/status').json
        self.assertEqual(result['manual_point'], {'request_id':71,'pulse_us':1520})
        self.manual['request']['id'] = 72
        self.assertEqual(self.client.post('/vehicle-lab/actuator/point',
                                         json={**result['manual_point'],'angle_deg':2}).status_code,409)

    def test_profile_rejects_unconfirmed_actuator_points_and_changes_during_observation(self):
        self.assertEqual(self.client.post('/vehicle-lab/profile',json={'actuator':{}}).status_code,409)
        self.assertEqual(self.client.post('/vehicle-lab/actuator/point',json={'angle_deg':5}).status_code,409)
        profile=self.lab.store.snapshot()
        self.assertEqual(self.client.post('/vehicle-lab/profile',json={'geometry':profile['geometry']}).status_code,200)
        self.lab.owned=True
        self.assertEqual(self.client.post('/vehicle-lab/profile',json={'geometry':profile['geometry']}).status_code,409)

    def test_manual_point_uses_acknowledged_target_and_preview_never_sends_command(self):
        self.manual.update(active=True,fresh=True,ready=True,precise=True,center_us=1540,target_us=1440,
                           request={'status':'pending','sent_at':9})
        self.assertEqual(self.client.post('/vehicle-lab/actuator/point',json={'angle_deg':-10}).status_code,409)
        self.manual['request']['status']='confirmed'
        for pulse,angle in [(1440,-10),(1540,0),(1640,10)]:
            self.manual['target_us']=pulse
            self.assertEqual(self.client.post('/vehicle-lab/actuator/point',json={'angle_deg':angle}).status_code,200)
        response=self.client.post('/vehicle-lab/actuator/preview',json={'angle_deg':5})
        self.assertEqual(response.status_code,200)
        self.assertEqual(response.json['pulse_us'],1590)
        self.assertFalse(response.json['sent_to_hardware'])
        self.assertEqual(self.writes,[])
        self.assertTrue(self.client.get('/vehicle-lab/status').json['actuator_ready'])
        self.manual['center_us']=1500
        self.assertFalse(self.client.get('/vehicle-lab/status').json['actuator_ready'])

    def test_vision_rejects_invalid_times_and_covariances_and_download_requires_complete_trace(self):
        data={'time_s':10.,'sequence':1,'lateral_error_m':0.,'heading_error_rad':0.,'covariance':[.001,0,0,.001],'confidence':.9}
        self.assertEqual(self.client.post('/vehicle-lab/vision',json=data).status_code,409)
        self.lab.active=self.lab.owned=True
        packet=self.lab.timer.probe(10.)
        self.lab.timer.reply(int(packet[1:]),1000,10.004)
        self.now[0]=10.004
        self.assertEqual(self.client.post('/vehicle-lab/vision',json=data).status_code,200)
        data['time_s']=9.
        self.assertEqual(self.client.post('/vehicle-lab/vision',json=data).status_code,409)
        self.assertEqual(self.client.get('/vehicle-lab/trace').status_code,409)
        self.assertEqual(self.client.get('/vehicle-lab').status_code,200)

    def test_manual_endpoints_persist_with_optional_angles_and_probe_interpolation(self):
        self.manual.update(active=True,fresh=True,ready=True,precise=True,center_us=1500,target_us=1100,
                           request={'id':42,'status':'confirmed','sent_at':9,'confirmed_at':9})
        endpoint='/steering/manual/calibration/endpoint'
        self.assertEqual(self.client.post(endpoint,json={'side':'right','pulse_us':1200}).status_code,409)
        response=self.client.post(endpoint,json={'side':'right','pulse_us':1100,'request_id':42})
        self.assertEqual(response.status_code,200)
        self.assertIsNone(response.json['endpoints']['right']['angle_deg'])
        self.assertEqual(self.lab.store.snapshot()['actuator']['points'],[])
        self.assertEqual(self.client.post(endpoint,json={'side':'right','angle_deg':30}).status_code,409)
        for pulse,angle in [(1100,-30),(1500,0),(1900,30)]:
            self.manual['target_us']=pulse
            response=self.client.post('/steering/manual/calibration/point',json={'angle_deg':angle,'pulse_us':pulse,'request_id':42})
            self.assertEqual(response.status_code,200,response.json)
        response=self.client.post(endpoint,json={'side':'left','angle_deg':30})
        self.assertEqual(response.status_code,200)
        self.assertEqual(response.json['endpoints']['left']['pulse_us'],1900)
        self.assertEqual(response.json['endpoints']['right']['angle_deg'],-30)
        restored=ProfileStore(self.root/'profile.json').snapshot()
        self.assertEqual(restored,self.lab.store.snapshot())
        self.manual['target_us']=1700
        self.assertAlmostEqual(self.client.get('/steering/manual/calibration').json['estimated_angle_deg'],15)
        preview=self.client.post('/vehicle-lab/actuator/preview',json={'angle_deg':15})
        self.assertEqual(preview.json['pulse_us'],1700)
        self.assertFalse(preview.json['sent_to_hardware'])
        # Exploration outside ±300 is allowed in read-only preview, never in the
        # existing controller-facing adapter or state estimator's actuator table.
        self.assertFalse(self.client.get('/vehicle-lab/status').json['actuator_ready'])
        self.assertEqual(self.client.post('/vehicle-lab/actuator/preview',json={'angle_deg':31}).status_code,409)
        exported=self.client.get('/steering/manual/calibration/export').get_data(as_text=True)
        self.assertIn('1100,-30.0,right,1500',exported)
        self.assertIn('1900,30,left,1500',exported)
        self.assertEqual(self.writes,[])
        self.assertEqual(self.client.post('/steering/manual/calibration/remove',json={'pulse_us':1100}).status_code,200)
        self.assertNotIn('right',self.lab.store.snapshot()['actuator']['endpoints'])

    def test_full_manual_range_endpoints_persist_and_export(self):
        self.manual.update(active=True,fresh=True,ready=True,precise=True,center_us=1500,
                           request={'id':42,'status':'confirmed','sent_at':9,'confirmed_at':9})
        for pulse,side,angle in [(500,'right',-30),(2500,'left',30)]:
            self.manual['target_us']=pulse
            result=self.client.post('/steering/manual/calibration/endpoint',json={'side':side,'angle_deg':angle,'pulse_us':pulse,'request_id':42})
            self.assertEqual(result.status_code,200,result.json)
        restored=ProfileStore(self.root/'profile.json').snapshot()['actuator']
        self.assertEqual(restored['endpoints']['right']['pulse_us'],500)
        self.assertEqual(restored['endpoints']['left']['pulse_us'],2500)
        exported=self.client.get('/steering/manual/calibration/export').get_data(as_text=True)
        self.assertIn('500,-30,right,1500',exported)
        self.assertIn('2500,30,left,1500',exported)
        self.assertEqual(self.writes,[])

    def test_endpoint_blocks_unsettled_stale_same_side_and_changed_reference(self):
        self.manual.update(active=True,fresh=True,ready=True,precise=True,center_us=1500,target_us=1600,
                           request={'id':10,'status':'confirmed','sent_at':8,'confirmed_at':9.9})
        endpoint='/steering/manual/calibration/endpoint'
        self.assertEqual(self.client.post(endpoint,json={'side':'left'}).status_code,409)
        self.manual['request']['confirmed_at']=9
        self.assertEqual(self.client.post(endpoint,json={'side':'left'}).status_code,200)
        self.manual['target_us']=1700
        self.assertEqual(self.client.post(endpoint,json={'side':'right'}).status_code,409)
        self.manual['fresh']=False
        self.assertEqual(self.client.post(endpoint,json={'side':'left'}).status_code,409)
        self.manual.update(fresh=True,center_us=1540,target_us=1440)
        self.assertEqual(self.client.post(endpoint,json={'side':'right'}).status_code,200)
        a=self.lab.store.snapshot()['actuator']
        self.assertEqual(a['center_us'],1540)
        self.assertNotIn('left',a['endpoints'])


if __name__=='__main__':unittest.main()
