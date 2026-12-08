"""Private, frame-checked IPC to a PDM process using Garage's own provider."""
import json
import os
from pathlib import Path
import select
import socket
import subprocess
import time


class PdmWorkerClient:
    def __init__(self, python, worker, *, port, tm_port, episode_id, log_path):
        parent, child = socket.socketpair()
        self.fd, self.process, self.buffer = parent.detach(), None, b''
        self.log = Path(log_path).open('x')
        try:
            self.process = subprocess.Popen([str(python), str(worker), '--fd', str(child.fileno()),
                '--port', str(port), '--tm-port', str(tm_port)],
                pass_fds=(child.fileno(),), stdout=self.log, stderr=subprocess.STDOUT, env=os.environ.copy())
            child.close()
            response = self._receive()
            if response.get('status') != 'connected' or response.get('episode_id') != episode_id:
                raise RuntimeError('PDM worker connected to the wrong episode: {}'.format(response))
        except Exception:
            child.close()
            self.close()
            raise

    def initialize(self, *, ego_id, actor_ids, route, frame, align_route=False):
        if type(align_route) is not bool:
            raise ValueError('align_route must be a boolean')
        self._send({'initialize': True, 'ego_id': ego_id, 'actor_ids': actor_ids,
                    'route': str(route), 'frame': frame, 'align_route': align_route})
        response = self._receive()
        if response.get('status') != 'ready' or response.get('frame') != frame:
            raise RuntimeError('PDM worker did not initialize at the requested frame: {}'.format(response))
        self.provenance = response['provenance']

    def _receive(self):
        deadline = time.monotonic() + 180
        while b'\n' not in self.buffer:
            remaining = deadline - time.monotonic()
            if remaining <= 0 or not select.select([self.fd], [], [], remaining)[0]:
                raise TimeoutError('PDM worker response timed out')
            chunk = os.read(self.fd, 65536)
            if not chunk or len(self.buffer) + len(chunk) >= 1024 * 1024:
                raise RuntimeError('PDM worker disconnected or sent an oversized response')
            self.buffer += chunk
        line, self.buffer = self.buffer.split(b'\n', 1)
        response = json.loads(line)
        if response.get('status') == 'error':
            raise RuntimeError('PDM worker failed: {}'.format(response.get('message')))
        return response

    def step(self, frame, timestamp, imu):
        self._send({'frame': frame, 'timestamp': timestamp, 'imu': imu})
        response = self._receive()
        if response.get('status') != 'control' or response.get('frame') != frame:
            raise RuntimeError('PDM response frame differs from request')
        return response['control']

    def _send(self, value):
        data = (json.dumps(value, allow_nan=False) + '\n').encode()
        while data:
            written = os.write(self.fd, data)
            if written <= 0:
                raise RuntimeError('PDM worker disconnected during request')
            data = data[written:]

    def close(self):
        if self.process is not None and self.process.poll() is None:
            try:
                self._send({'stop': True})
                self.process.wait(timeout=10)
            except Exception:
                self.process.terminate()
                try:
                    self.process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait()
        os.close(self.fd)
        self.log.close()
