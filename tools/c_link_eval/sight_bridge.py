"""PC transport for Gazebo cameras and Pi-generated structured API requests."""
import base64
import hmac
from http.client import HTTPSConnection
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
import os
import secrets
from sight_io import Lines, write_frame
import subprocess
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from project_robot_interfaces.msg import RobotStatus
from robot_mission import onboard_inference as ai
from robot_mission.onboard_control import ros_local_only


ACTIVE_PHASES = frozenset(('pending', 'sent', 'moving', 'await_stop', 'receipt',
                           'loading', 'operator_wait', 'cancelling', 'halting',
                           'replacing', 'failed'))


def allowed(body):
    try:
        prompt = body['messages'][0]['content']
        facts = json.loads(prompt)
        keys = {'internet_ok', 'cctv_ok', 'at_base', 'has_mission', 'has_candidate'}
        return (set(facts) == keys | {'phase'} and all(type(facts[k]) is bool for k in keys)
                and (facts['phase'] in ACTIVE_PHASES if facts['has_mission']
                     else facts['phase'] == 'none')
                and prompt == json.dumps(facts)
                and body == {'model': ai.API_MODEL, 'max_tokens': 1024, 'system': ai.SYSTEM,
                             'output_config': {'effort': 'low', 'format': {
                                 'type': 'json_schema', 'schema': ai.SCHEMA}},
                             'messages': [{'role': 'user', 'content': prompt}]})
    except (KeyError, IndexError, TypeError, ValueError):
        return False


class Relay(BaseHTTPRequestHandler):
    def do_POST(self):
        self.connection.settimeout(3)
        if self.path != '/v1/messages' or not hmac.compare_digest(
                self.headers.get('x-api-key', ''), self.server.key):
            return self.send_error(403)
        try:
            size = int(self.headers['Content-Length'])
            if not 0 < size <= 16384:
                return self.send_error(400)
            data = self.rfile.read(size)
            if not allowed(json.loads(data)):
                return self.send_error(400)
            if time.monotonic() < self.server.due:
                self.send_response(429)
                self.send_header('Retry-After', '1')
                self.end_headers()
                return
            self.server.due = time.monotonic() + 1.0
            token = subprocess.run(['ant', 'auth', 'print-credentials', '--access-token'],
                                   capture_output=True, stdin=subprocess.DEVNULL,
                                   check=True, timeout=3).stdout.decode().strip()
            conn = HTTPSConnection(ai.API_HOST, timeout=5)
            try:
                conn.request('POST', '/v1/messages', data, {
                    'Content-Type': 'application/json', 'anthropic-version': ai.API_VERSION,
                    'Authorization': 'Bearer ' + token})
                response = conn.getresponse()
                result = response.read(ai.MAX_BODY + 1)
                self.send_response(response.status)
                if response.status == 429:
                    after = response.getheader('Retry-After', '')
                    if after.isascii() and after.isdecimal() and len(after) <= 6:
                        self.send_header('Retry-After', after)
                self.end_headers()
                self.wfile.write(result)
            finally:
                conn.close()
        except (OSError, subprocess.SubprocessError, ValueError, TypeError):
            self.send_error(502)


def encode(m):
    if m.encoding not in ('rgb8', 'bgr8') or (m.height, m.width, m.step) != (480, 640, 1920):
        raise ValueError((m.encoding, m.height, m.width, m.step))
    bgr = np.frombuffer(m.data, np.uint8).reshape(480, 640, 3)
    if m.encoding == 'rgb8':
        bgr = bgr[:, :, ::-1]
    ok, data = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 90])
    if not ok:
        raise ValueError('JPEG')
    return base64.b64encode(data).decode()


CAMERAS = ('cctv/image_raw', 'camera/image_raw')


def wait_for_cameras(node, samples):
    """Use the existing bridge startup deadline before opening the Pi observer."""
    end = time.monotonic() + 35
    while not all(k in samples for k in CAMERAS):
        if not rclpy.ok() or time.monotonic() >= end:
            missing = ', '.join(k for k in CAMERAS if k not in samples)
            raise TimeoutError('Missing Gazebo input: ' + missing)
        rclpy.spin_once(node, timeout_sec=.025)


def main():
    if not ros_local_only(os.environ) or os.getenv('ROS_DOMAIN_ID') != '214':
        sys.exit('local Gazebo only')
    rclpy.init(args=[])
    n = rclpy.create_node('c_gazebo_video_sender')
    samples = {}

    def receive(k, m):
        samples[k] = time.monotonic(), m

    for k, typ in [('cctv/image_raw', Image), ('camera/image_raw', Image), ('robot/status', RobotStatus)]:
        n.create_subscription(typ, '/'+k, lambda m, k=k: receive(k, m), qos_profile_sensor_data)
    relay = HTTPServer(('127.0.0.1', 18771), Relay)
    relay.key = secrets.token_hex(32)
    relay.due = 0
    threading.Thread(target=relay.serve_forever, daemon=True).start()
    try:
        wait_for_cameras(n, samples)
        with subprocess.Popen(sys.argv[1:], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              bufsize=0) as ssh:
            try:
                replies = Lines(ssh.stdout)
                last = time.monotonic()
                write_frame(ssh.stdin, (relay.key+'\n').encode(), last + 35)
                while rclpy.ok():
                    rclpy.spin_once(n, timeout_sec=.025)
                    if time.monotonic()-last > 35:
                        raise TimeoutError('Pi not responding')
                    if not replies.pending():
                        continue
                    line = replies.read(16384, last + 35)
                    if not line:
                        raise RuntimeError('Pi observer closed')
                    reply = json.loads(line)
                    last = time.monotonic()
                    if reply.get('finished') is True:
                        print(line.decode().strip(), flush=True)
                        ssh.stdin.close()
                        if ssh.wait(timeout=35) != 0:
                            raise RuntimeError('Pi observer shutdown failed')
                        break
                    if 'request' not in reply:
                        print(line.decode().strip(), flush=True)
                        continue
                    frames = [samples[k][1] for k in CAMERAS]
                    status = samples.get('robot/status')
                    xy = None
                    if status and last-status[0] < 1 and status[1].pose_valid:
                        p = status[1].pose.position
                        xy = [p.x, p.y]
                    packet = dict(seq=reply['request'], xy=xy, images=[encode(m) for m in frames],
                                  stamps=[m.header.stamp.sec*10**9+m.header.stamp.nanosec for m in frames])
                    data = memoryview((json.dumps(packet)+'\n').encode())
                    write_frame(ssh.stdin, data, last + 1.5)
            finally:
                ssh.stdin.close()
                try:
                    ssh.wait(4)
                except subprocess.TimeoutExpired:
                    ssh.terminate()
    finally:
        relay.shutdown()
        relay.server_close()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
