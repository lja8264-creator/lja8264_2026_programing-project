import importlib.util
import json
import os
from pathlib import Path
import signal
import socket
import sys
import tempfile
import threading
import time
import unittest

spec = importlib.util.spec_from_file_location('supervisor', Path(__file__).with_name('transfer_supervisor.py'))
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class LifecycleTest(unittest.TestCase):
    def test_drive_disconnect_stops_without_closing_map(self):
        class Process:
            def poll(self):
                return None
        supervisor = module.Supervisor()
        supervisor.proc = Process()
        supervisor.mode = 'mgeo'
        calls = []
        supervisor.mgeo_command = lambda name: calls.append(name) or {'ok': True}
        client, server = socket.socketpair()
        worker = threading.Thread(target=supervisor.handle, args=(server,))
        worker.start()
        client.sendall(b'{"mode":"mgeo-drive"}\n')
        self.assertTrue(json.loads(client.recv(1024))['ok'])
        client.close()
        worker.join(timeout=2)
        self.assertFalse(worker.is_alive())
        self.assertEqual(calls, ['start', 'stop'])
        self.assertIsNotNone(supervisor.proc)
        self.assertIsNone(supervisor.drive_owner)

    def test_drive_requires_map_session(self):
        supervisor = module.Supervisor()
        client, server = socket.socketpair()
        worker = threading.Thread(target=supervisor.handle, args=(server,))
        worker.start()
        client.sendall(b'{"mode":"mgeo-drive"}\n')
        self.assertFalse(json.loads(client.recv(1024))['ok'])
        client.close()
        worker.join(timeout=2)

    def test_disconnect_stops_parent_and_child_and_rejects_second_session(self):
        with tempfile.TemporaryDirectory() as directory:
            record = Path(directory) / 'child.pid'
            code = ('import subprocess,time,pathlib; '
                    'p=subprocess.Popen(["sleep","60"]); '
                    'pathlib.Path(%r).write_text(str(p.pid)); time.sleep(60)' % str(record))
            supervisor = module.Supervisor([sys.executable, '-c', code])
            # The fake launcher must not inspect a real transfer run record.
            old_root = module.ROOT
            module.ROOT = Path(directory)
            (module.ROOT / 'openplanner_runtime').mkdir()
            client, server = socket.socketpair()
            worker = threading.Thread(target=supervisor.handle, args=(server,))
            worker.start()
            try:
                client.sendall(b'{"mode":"preview"}\n')
                self.assertTrue(json.loads(client.recv(1024))['ok'])
                proc = supervisor.proc
                for _ in range(100):
                    if record.exists():
                        break
                    time.sleep(.01)
                self.assertTrue(record.exists())
                with self.assertRaisesRegex(ValueError, 'already running'):
                    supervisor.start('drive-enabled')
                client.close()
                worker.join(timeout=12)
                self.assertFalse(worker.is_alive())
                self.assertIsNotNone(proc.poll())
                child = Path('/proc/%s/stat' % record.read_text())
                for _ in range(100):
                    if not child.exists() or child.read_text().split()[2] == 'Z':
                        break
                    time.sleep(.01)
                self.assertTrue(not child.exists() or child.read_text().split()[2] == 'Z')
                self.assertIsNone(supervisor.proc)
                with self.assertRaises(ValueError):
                    supervisor.start('arbitrary command')
            finally:
                client.close()
                if supervisor.proc is not None:
                    supervisor.stop(supervisor.proc)
                module.ROOT = old_root


if __name__ == '__main__':
    unittest.main()
