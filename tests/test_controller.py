import json
import socket
import threading
import unittest
from me193.controller.server import RobotClient


class TransportTests(unittest.TestCase):
    def robot(self, action):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(('127.0.0.1', 0))
        sock.settimeout(2)
        client = RobotClient('127.0.0.1', sock.getsockname()[1], 'test-token', timeout=.04)
        thread = threading.Thread(target=lambda: action(sock), daemon=True)
        thread.start()
        self.addCleanup(sock.close)
        return client, thread

    def test_retry_preserves_id_and_sequence(self):
        seen = []
        def serve(sock):
            for _ in range(2):
                raw, address = sock.recvfrom(65535)
                seen.append(json.loads(raw))
            sock.sendto(json.dumps(dict(version=1,id=seen[-1]['id'],ok=True,telemetry={'armed':False})).encode(), address)
        client, thread = self.robot(serve)
        result = client.command('status')
        thread.join(1)
        self.assertTrue(result['ok'])
        self.assertEqual(seen[0], seen[1])
        self.assertEqual(seen[0]['token'], 'test-token')
        self.assertFalse(client.telemetry['armed'])

    def test_rejects_mismatched_ack_and_accepts_matching(self):
        def serve(sock):
            raw, address = sock.recvfrom(65535)
            command = json.loads(raw)
            for identity in ['wrong', command['id']]:
                sock.sendto(json.dumps(dict(version=1,id=identity,ok=True)).encode(),address)
        client, thread = self.robot(serve)
        self.assertTrue(client.command('heartbeat')['ok'])
        thread.join(1)

    def test_rejection_surfaces_reason(self):
        def serve(sock):
            raw, address = sock.recvfrom(65535)
            sock.sendto(json.dumps(dict(version=1,id=json.loads(raw)['id'],ok=False,error='Disarm first')).encode(),address)
        client, thread = self.robot(serve)
        with self.assertRaisesRegex(ValueError,'Disarm first'):
            client.command('gait_select', {'id':'test'})
        thread.join(1)

    def test_stale_retry_is_bounded_and_uses_fresh_id(self):
        seen = []
        def serve(sock):
            for _ in range(2):
                raw, address = sock.recvfrom(65535)
                message = json.loads(raw)
                seen.append(message)
                reply = dict(version=1, id=message['id'], ok=False,
                             error='Stale sequence', last_seq=message['seq'] + 25)
                sock.sendto(json.dumps(reply).encode(), address)
        client, thread = self.robot(serve)
        with self.assertRaisesRegex(ValueError, 'Stale sequence'):
            client.command('status')
        thread.join(1)
        self.assertEqual(len(seen), 2)
        self.assertNotEqual(seen[0]['id'], seen[1]['id'])
        self.assertEqual(seen[1]['seq'], seen[0]['seq'] + 26)
        self.assertEqual(client.sequence, seen[1]['seq'] + 25)

    def test_old_pi_or_invalid_hint_does_not_reset_sequence(self):
        def serve(sock):
            raw, address = sock.recvfrom(65535)
            reply = dict(version=1, id=json.loads(raw)['id'], ok=False, error='Stale sequence')
            if hint is not None:
                reply['last_seq'] = hint
            sock.sendto(json.dumps(reply).encode(), address)
        for hint in (None, True, -1, 99.5, '99'):
            with self.subTest(hint=hint):
                client, thread = self.robot(serve)
                client.sequence = 0
                with self.assertRaisesRegex(ValueError, 'Stale sequence'):
                    client.command('status')
                thread.join(1)
                self.assertEqual(client.sequence, 1)

    def test_nonfinite_motion_never_sent(self):
        client = RobotClient()
        with self.assertRaises(ValueError):
            client.command('manual', {'forward':float('nan')})

    def test_commands_are_serialized(self):
        seen=[]
        def serve(sock):
            for _ in range(2):
                raw,address=sock.recvfrom(65535)
                message=json.loads(raw);seen.append(message)
                sock.sendto(json.dumps(dict(version=1,id=message['id'],ok=True)).encode(),address)
        client, thread=self.robot(serve)
        workers=[threading.Thread(target=client.command,args=(kind,)) for kind in ['heartbeat','status']]
        for w in workers:w.start()
        for w in workers:w.join(1)
        thread.join(1)
        self.assertEqual(len(seen),2)
        self.assertLess(seen[0]['seq'],seen[1]['seq'])


if __name__=='__main__': unittest.main()
