"""Cross-component contracts and real localhost HTTP -> UDP -> dry-run tests."""
import asyncio
import copy
import json
from pathlib import Path
import tempfile
import socket
import threading
import time
import unittest
import urllib.error
import urllib.request
from unittest.mock import patch

from me193.controller.server import RobotClient, ControllerServer
from me193.robot.runtime import RobotRuntime, UDPProtocol
from me193.shared import sample_gait
from me193.sim.gaits import sample as simulation_sample
from me193.updates import build_bundle, download_gaits

ROOT = Path(__file__).resolve().parents[1]


class IntegratedSystemTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.directory = Path(self.temp.name)
        self.config = json.loads((ROOT/'configs/robot.json').read_text())
        self.config['watchdog_s'] = .3
        self.config['pump_max_on_s'] = .12
        self.config_path = self.directory/'robot.json'
        self.config_path.write_text(json.dumps(self.config))
        self.gait = json.loads((ROOT/'gaits/demo-trot.json').read_text())
        (self.directory/'demo.json').write_text(json.dumps(self.gait))
        self.runtime = RobotRuntime(self.config, [self.gait], token='integration-test',
            gait_dir=self.directory/'received', config_path=self.config_path)
        self.loop = asyncio.new_event_loop()
        self.ready = threading.Event()
        self.errors = []
        def run():
            asyncio.set_event_loop(self.loop)
            async def start():
                self.transport, _ = await self.loop.create_datagram_endpoint(
                    lambda: UDPProtocol(self.runtime), local_addr=('127.0.0.1', 0))
                self.udp_port = self.transport.get_extra_info('sockname')[1]
                self.ready.set()
            try:
                self.loop.run_until_complete(start())
                self.loop.run_forever()
            except Exception as exc:
                self.errors.append(exc)
                self.ready.set()
            finally:
                self.loop.close()
        self.udp_thread = threading.Thread(target=run, daemon=True)
        self.udp_thread.start()
        self.assertTrue(self.ready.wait(3), 'UDP listener did not start')
        if self.errors: raise self.errors[0]
        self.client = RobotClient('127.0.0.1', self.udp_port, 'integration-test', timeout=.5)
        self.server = ControllerServer(('127.0.0.1',0), self.client,self.config_path,self.directory)
        self.http_thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.http_thread.start()
        self.base = 'http://127.0.0.1:'+str(self.server.server_port)

    def tearDown(self):
        self.server.shutdown(); self.server.server_close(); self.http_thread.join(2)
        self.loop.call_soon_threadsafe(self.transport.close)
        self.loop.call_soon_threadsafe(self.loop.stop)
        self.udp_thread.join(2)
        self.runtime.stop()
        self.temp.cleanup()

    def post(self, kind, payload=None, headers=None):
        body=json.dumps({'type':kind,'payload':payload or {}}).encode()
        request=urllib.request.Request(self.base+'/api/command',data=body,
            headers=headers or {'Content-Type':'application/json','X-ME193':'1'})
        with urllib.request.urlopen(request,timeout=5) as response:
            return json.load(response)

    def tick(self):
        done=threading.Event()
        def action():
            try:self.runtime.tick()
            finally:done.set()
        self.loop.call_soon_threadsafe(action)
        self.assertTrue(done.wait(2))

    def test_reconnect_with_earlier_clock_and_reused_address(self):
        # Another controller on the same hotspot address used nanoseconds.
        self.client.sequence = time.time_ns()
        self.client.command('status')
        deck = RobotClient('127.0.0.1', self.udp_port, 'integration-test', timeout=.5)
        self.assertLess(deck.sequence, self.client.sequence)
        self.assertFalse(deck.command('status')['telemetry']['armed'])
        self.assertEqual(deck.sequence, self.client.sequence + 1)
        self.assertTrue(deck.command('arm')['telemetry']['armed'])
        self.assertTrue(deck.command('heartbeat')['ok'])

    def test_stale_arm_and_movement_require_fresh_input(self):
        self.client.command('status')
        self.client.sequence = 0
        with self.assertRaisesRegex(ValueError, 'not repeated'):
            self.client.command('arm')
        self.assertFalse(self.runtime.armed)
        self.client.command('arm')
        self.client.sequence = 0
        with self.assertRaisesRegex(ValueError, 'not repeated'):
            self.client.command('manual', {'forward':1})
        self.assertFalse(any(self.runtime.manual.values()))
        self.client.command('manual', {'forward':.25})
        self.assertEqual(self.runtime.manual['forward'], .25)
        self.client.sequence = 0
        self.client.command('manual', {'forward':0})
        self.assertFalse(any(self.runtime.manual.values()))

    def test_heartbeat_and_urgent_stops_can_resync(self):
        self.client.command('arm')
        self.client.sequence = 0
        self.assertTrue(self.client.command('heartbeat')['telemetry']['armed'])
        for kind in ['disarm', 'estop']:
            self.client.sequence = 0
            with self.client.wire_lock:
                result = self.client.command(kind)
            self.assertFalse(result['telemetry']['armed'])
            if kind == 'disarm':
                self.client.command('arm')
        self.assertTrue(self.runtime.estop)

    def test_http_udp_lifecycle_manual_diagnostics_and_estop(self):
        with urllib.request.urlopen(self.base,timeout=3) as page:
            self.assertIn(b'ME193',page.read())
        self.assertFalse(self.post('status')['telemetry']['armed'])
        self.post('arm');self.post('startup');self.tick()
        self.assertAlmostEqual(self.runtime.hardware.positions['fl_knee'],self.config['home']['fl_knee'])
        self.post('manual',{'forward':.5,'arm_x':.5});time.sleep(.03);self.tick()
        self.assertGreater(self.runtime.hardware.positions['arm_l'],0)
        self.post('servo',{'joint':'arm_l','position_rad':.2})
        self.assertAlmostEqual(self.runtime.hardware.positions['arm_l'],.2)
        with self.assertRaises(urllib.error.HTTPError):self.post('servo',{'joint':'arm_l','position_rad':10})
        self.post('estop')
        with self.assertRaises(urllib.error.HTTPError):self.post('arm')
        self.post('reset_estop');self.post('arm');self.post('shutdown');self.tick()
        self.assertFalse(self.runtime.armed)

    def test_http_origin_and_authentication_rejection(self):
        with self.assertRaises(urllib.error.HTTPError) as error:
            self.post('arm',headers={'Content-Type':'application/json','X-ME193':'1','Origin':'https://untrusted.invalid'})
        self.assertEqual(error.exception.code,403)
        with self.assertRaises(urllib.error.HTTPError) as missing:
            self.post('arm',headers={'Content-Type':'application/json'})
        self.assertEqual(missing.exception.code,403)
        self.assertIn(b'Local controller header required',missing.exception.read())
        self.assertFalse(self.runtime.armed)
        wrong=RobotClient('127.0.0.1',self.udp_port,'wrong',timeout=.5)
        with self.assertRaisesRegex(ValueError,'Authentication'):wrong.command('arm')
        self.assertFalse(self.runtime.armed)

    def test_rejected_http_body_can_arrive_after_headers_without_reset(self):
        body=b'{"type":"arm"}'
        with socket.create_connection(('127.0.0.1',self.server.server_port),timeout=3) as connection:
            headers=(f'POST /api/command HTTP/1.0\r\nHost: localhost\r\n'
                     f'Content-Length: {len(body)}\r\nX-ME193: 1\r\n'
                     'Origin: https://untrusted.invalid\r\n\r\n')
            connection.sendall(headers.encode())
            time.sleep(.03)
            connection.sendall(body)
            response=b''
            while True:
                chunk=connection.recv(4096)
                if not chunk:break
                response+=chunk
        self.assertIn(b'403 Forbidden',response)
        self.assertIn(b'Foreign origin rejected',response)
        self.assertFalse(self.runtime.armed)

    def test_urgent_estop_bypasses_controller_normal_command_lock(self):
        self.post('arm')
        self.client.wire_lock.acquire()
        try:
            response=self.post('estop')
            self.assertTrue(response['telemetry']['estop'])
            self.assertFalse(response['telemetry']['armed'])
        finally:
            self.client.wire_lock.release()

    def test_malformed_http_command_is_rejected_without_disconnect(self):
        for data in ([], {'type':42}, {'type':'manual','payload':[]}):
            request=urllib.request.Request(self.base+'/api/command',data=json.dumps(data).encode(),
                headers={'Content-Type':'application/json','X-ME193':'1'})
            with self.assertRaises(urllib.error.HTTPError) as error:
                urllib.request.urlopen(request,timeout=3)
            self.assertEqual(error.exception.code,400)
        self.assertTrue(self.post('status')['ok'])

    def test_watchdog_and_continuous_grab_through_transport(self):
        self.post('arm');self.post('grip',{'closed':True})
        self.assertTrue(self.runtime.hardware.outputs['pump'])
        time.sleep(.15);self.tick()
        self.assertEqual(self.runtime.hardware.outputs, {'pump':True, 'valve':True})
        self.assertTrue(self.runtime.armed)
        time.sleep(.2);self.tick()
        self.assertEqual(self.post('status')['telemetry']['state'],'watchdog_timeout')
        self.assertEqual(self.runtime.hardware.outputs, {'pump':False, 'valve':False})
        self.post('heartbeat');self.assertFalse(self.runtime.armed)

    def test_release_bundle_download_upload_select_and_motion(self):
        best=ROOT/'gaits/optimized-provisional.json'
        source=best if best.exists() else ROOT/'gaits/demo-trot.json'
        release=self.directory/'release';build_bundle([source],release)
        assets={n:'https://github.com/maevebaksa/ME193/releases/download/v-test/'+n for n in ('gaits.json','manifest.json')}
        with patch('me193.updates.check_release',return_value={'assets':assets}),patch('me193.updates._get',side_effect=lambda url:(release/url.rsplit('/',1)[1]).read_bytes()):
            downloaded=download_gaits('maevebaksa/ME193',self.directory/'downloaded',self.config['model_id'])
        gait=json.loads(downloaded[0].read_text())
        self.post('gait_upload',{'gait':gait});self.post('gait_select',{'id':gait['id']})
        self.assertTrue(any((self.directory/'received').glob('*.json')))
        self.post('arm');self.post('script',{'steps':[{'command':'forward','cycles':.1},{'command':'grab'}]})
        time.sleep(.02);self.tick()
        for name,value in self.runtime.hardware.positions.items():
            self.assertGreaterEqual(value,self.config['joints'][name]['min_rad'])
            self.assertLessEqual(value,self.config['joints'][name]['max_rad'])
        before=dict(self.runtime.hardware.positions)
        self.post('gait_upload',{'gait':gait})
        self.assertTrue(self.runtime.armed)
        self.assertEqual(self.runtime.hardware.positions,before)
        self.assertIsNone(self.runtime.step_command)
        self.post('disarm');bad=copy.deepcopy(gait);bad['model_id']='wrong-model'
        with self.assertRaises(urllib.error.HTTPError):self.post('gait_upload',{'gait':bad})

    def test_full_setup_wizard_persists_all_ten_assignments(self):
        self.runtime.setup=True
        reply=self.post('setup_scan')
        self.assertEqual(len(reply['telemetry']['setup']['detected']),10)
        self.post('setup_identify',{'id':1,'delta_deg':3})
        for name,joint in self.config['joints'].items():
            self.post('setup_assign',dict(joint,joint=name))
        with self.assertRaises(urllib.error.HTTPError):self.post('setup_complete')
        self.post('setup_complete',{'confirmed':True})
        self.assertTrue(json.loads(self.config_path.read_text())['calibrated'])
        with self.assertRaises(urllib.error.HTTPError):self.post('arm')


class ContractTests(unittest.TestCase):
    def test_ble_snapshot_supplies_controller_identity_and_age(self):
        from types import SimpleNamespace
        from me193.robot.ble import BeaconScanner
        scanner=BeaconScanner()
        scanner.detected(SimpleNamespace(address='test-address',name='Beacon'),
            SimpleNamespace(manufacturer_data={0xFFFF:b'FIS\x01\x04'},local_name=None,rssi=-60))
        device=scanner.snapshot()[0]
        self.assertEqual(device['id'],4)
        self.assertEqual(device['me134']['beacon_id'],4)
        self.assertGreaterEqual(device['age_s'],0)
        self.assertEqual(device['rssi'],-60)

    def test_exported_metrics_are_centroid_displacement_over_time(self):
        path=ROOT/'artifacts/best/metrics.json'
        if not path.exists():self.skipTest('No generated physics evidence yet')
        data=json.loads(path.read_text())
        distance=data['centroid_end_m'][0]-data['centroid_start_m'][0]
        self.assertAlmostEqual(data['forward_displacement_m'],distance)
        self.assertAlmostEqual(data['speed_m_s'],distance/data['measured_interval_s'])
        self.assertAlmostEqual(data['speed_cm_s'],100*data['speed_m_s'])
        self.assertEqual(data['simulator'],'MuJoCo')
        self.assertTrue(data['provisional'])

    def test_simulator_and_robot_sample_identical_forward_angles(self):
        source=ROOT/'gaits/optimized-provisional.json'
        gait=json.loads((source if source.exists() else ROOT/'gaits/demo-trot.json').read_text())
        for t in (0,.03,.5,1.2,3.14):
            a,b=sample_gait(gait,t),simulation_sample(gait,t)
            self.assertEqual(set(a),set(b))
            for name in a:self.assertAlmostEqual(a[name],b[name])

    def test_checksum_rejects_tampered_gait_before_install(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);build_bundle([ROOT/'gaits/demo-trot.json'],root)
            assets={n:'https://github.com/a/b/releases/download/v1/'+n for n in ('gaits.json','manifest.json')}
            (root/'gaits.json').write_bytes((root/'gaits.json').read_bytes()+b' ')
            with patch('me193.updates.check_release',return_value={'assets':assets}),patch('me193.updates._get',side_effect=lambda u:(root/u.rsplit('/',1)[1]).read_bytes()):
                with self.assertRaisesRegex(ValueError,'checksum'):download_gaits('a/b',root/'installed','me193-provisional-v1')
            self.assertFalse((root/'installed').exists())

    def test_config_matches_simulator_joint_names_and_bounds(self):
        from me193.sim.model import JOINTS
        config=json.loads((ROOT/'configs/robot.json').read_text())
        self.assertEqual(set(config['joints']),set(JOINTS))
        for name,spec in config['joints'].items():
            expected=(-1.2,1.2) if name.endswith('hip') else (-.1,2.2) if name.endswith('knee') else (-.7,.7)
            self.assertEqual((spec['min_rad'],spec['max_rad']),expected)
