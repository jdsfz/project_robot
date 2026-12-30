"""Pi-only observer. No ROS graph, motor, camera device or navigation access."""
import base64
from http.client import HTTPConnection
import itertools
import json
import os
from pathlib import Path
from sight_io import Lines, write_frame
import subprocess
import sys
import time

import cv2
import numpy as np

from robot_mission import onboard_inference as ai
from robot_mission.decision_feed import DecisionFeed
from robot_mission.onboard_control import OnboardControl
from robot_perception.association import AssociationConfig, Detection, associate, NOT_WORN



def load(name):
    path = Path.home() / 'ppe_runs/pi' / (name + '_416x320_ncnn_model')
    import ncnn
    net = ncnn.Net()
    net.opt.num_threads = 1
    net.opt.use_vulkan_compute = False
    if net.load_param(str(path/'model.ncnn.param')) or net.load_model(str(path/'model.ncnn.bin')):
        raise RuntimeError('model load')
    return net


def detect(net, image, labels):
    with net.create_extractor() as x:
        if x.input('in0', image):
            raise RuntimeError('invalid input')
        code, output = x.extract('out0')
        if code:
            raise RuntimeError('NCNN failure')
        a = output.numpy()
        if a.shape != (84 if len(labels) == 1 else 6, 2730):
            raise ValueError('unexpected model')
        detections = []
        for i, label in enumerate(labels):
            boxes, scores = [], []
            for j in np.flatnonzero(a[4+i] >= .5):
                cx, cy, w, h = map(float, a[:4, j])
                boxes.append([cx-w/2, cy-h/2, w, h])
                scores.append(float(a[4+i, j]))
            for idx in cv2.dnn.NMSBoxes(boxes, scores, .5, .45):
                left, top, w, h = boxes[idx]
                detections.append(Detection(label, scores[idx], (left, top, left+w, top+h)))
        return detections


def inspect(data, models):
    raw = base64.b64decode(data, validate=True)
    frame = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
    if frame is None or frame.shape != (480, 640, 3):
        raise ValueError('camera format')
    rgb = cv2.cvtColor(cv2.resize(frame, (416, 312)), cv2.COLOR_BGR2RGB)
    padded = np.pad(rgb, ((4, 4), (0, 0), (0, 0)), constant_values=114)
    tensor = np.ascontiguousarray(padded.transpose(2, 0, 1), dtype=np.float32) / 255
    import ncnn
    image = ncnn.Mat(tensor)
    result = associate(detect(models[0], image, ['person']),
                       detect(models[1], image, ['head', 'helmet']), AssociationConfig())
    return [p.helmet.state for p in result.people]


class SimFrames:
    """A static Gazebo scene can yield identical JPEGs. Require both clocks to advance."""
    def __init__(self):
        self.stamps = [0, 0]
        self.updated = [None, None]

    def observe(self, stamps, now):
        if len(stamps) != 2 or any(type(t) is not int or t <= 0 for t in stamps):
            raise ValueError('camera timestamps')
        changes = []
        for i, stamp in enumerate(stamps):
            if stamp < self.stamps[i]:
                raise ValueError('rewound camera')
            changes.append(stamp > self.stamps[i])
            if changes[-1]:
                self.updated[i] = now
                self.stamps[i] = stamp
        return changes

    def state(self, mono):
        if None in self.updated:
            return 'none'
        return 'ok' if all(0 <= mono-t < 2_000_000_000 for t in self.updated) else 'silent'


def local_choice(facts, call, port):
    raw = ai.local_completion(facts, call, port, actions=True)
    verdict = ai.parse_choice(raw, ('proceed', 'hold', 'return_base'))
    expected, reason, _ = ai.CHOICES[ai.expected_choice(facts)]
    if verdict != expected:
        raise ai._Failed('규칙과 다른 로컬 행동을 거절함')
    return verdict, reason


def thermal():
    t = float(Path('/sys/class/thermal/thermal_zone0/temp').read_text()) / 1000
    if not 0 < t < 65 or subprocess.check_output(
            ['vcgencmd', 'get_throttled'], timeout=2).strip() != b'throttled=0x0':
        raise RuntimeError(('Pi board interlock', t))
    return t


class ComparisonFeed:
    def __init__(self):
        self.feed = DecisionFeed(url='http://127.0.0.1:18770', token='')

    def submit(self, event):
        self.feed.submit(dict(event, action='관찰 전용 · ' + event['action'],
                              reason='제어 미적용 · ' + event['reason']))

    def close(self):
        self.feed.close()


def send_report(record):
    data = (json.dumps(record, ensure_ascii=False) + '\n').encode()
    write_frame(sys.stdout.buffer, data, time.monotonic() + 1.5)


def main():
    duration = int(sys.argv[1])
    if duration <= 0:
        raise ValueError('duration_seconds')
    if not Path('/proc/device-tree/model').read_text().startswith('Raspberry Pi 5'):
        raise RuntimeError('Pi 5 only')
    thermal()
    cv2.setNumThreads(1)
    incoming = Lines(sys.stdin.buffer)
    key = incoming.read(128, time.monotonic() + 4).decode().strip()
    if len(key) != 64:
        raise ValueError('relay key missing')
    models = load('person'), load('helmet')
    port = int(os.environ['ONBOARD_LOCAL_PORT'])
    # Per-session relay capability, never the cloud credential.
    judge = ai.OnboardInference(environ={'ANTHROPIC_API_KEY': key, 'ONBOARD_LOCAL_PORT': str(port)},
                                api=lambda facts, call: ai.ask_api(
                                    facts, call, key, lambda t: HTTPConnection('127.0.0.1', 18771, timeout=t)),
                                local=lambda facts, call: local_choice(facts, call, port),
                                benchmark=True)
    control = OnboardControl(judge, ComparisonFeed(),
                             base_xy=(-1.6, 2.9), require_position=True, start_mono=time.monotonic_ns())
    control.cctv = SimFrames()
    states = [[], []]
    hits = 0
    try:
        end = time.monotonic() + duration
        for seq in itertools.count():
            if time.monotonic() >= end:
                send_report(dict(finished=True, samples=seq))
                break
            temp = thermal()
            send_report(dict(request=seq, temp=temp))
            start = time.monotonic()
            line = incoming.read(2_000_000, start + 1.5)
            if not line:
                break
            packet = json.loads(line)
            if packet['seq'] != seq or time.monotonic()-start > 1.5:
                raise ValueError('late response')
            stamps = packet['stamps']
            changes = control.cctv.observe(stamps, time.monotonic_ns())
            for i in range(2):
                if changes[i]:
                    states[i] = inspect(packet['images'][i], models)
            now = time.monotonic_ns()
            fresh = control.cctv.state(now) == 'ok'
            if not fresh:
                hits = 0
            elif changes[0]:
                hits = hits+1 if NOT_WORN in states[0] else 0
            event = control.update(now, robot_xy=packet['xy'],
                                   candidate_id='cctv-untracked' if hits >= 2 else '')
            send_report(dict(seq=seq, stamps=stamps, cctv=states[0], camera=states[1],
                             temp=temp, fresh=fresh, **event))
            time.sleep(max(0., .8-(time.monotonic()-start)))
    finally:
        control.close()


if __name__ == '__main__':
    main()
