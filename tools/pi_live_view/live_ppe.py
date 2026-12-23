"""Pi 카메라 실시간 사람·안전모 인식 보기 (A 확인용 도구, 12-22).

표준입력으로 들어오는 MJPEG(JPEG 연속)를 받아 B 파이프라인(tools/ppe_training/run_pipeline.py 와
같은 설정, 읽기만 함)으로 판정하고, 결과를 http://localhost:8090 에 보여 준다.
WSL2 PC 에서 Pi ROS 토픽이 안 보여서, 영상만 SSH 로 받는다. 실행은 같은 폴더의 pi_live.sh.

shortcut: 시험 확인용. 실제 시스템 경로(Pi /camera/image_raw/compressed → B perception_node)와 다름
"""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import sys
import threading
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools' / 'ppe_training'))
from run_pipeline import draw, PipelineConfig, PpePipeline  # noqa: E402

PORT = 8090
latest_in = None      # 가장 최근 카메라 JPEG
latest_out = None     # 가장 최근 판정 결과 JPEG
lock = threading.Lock()
stats = {'cam': 0, 'done': 0}


def read_stdin():
    global latest_in
    buf = b''
    src = sys.stdin.buffer
    while True:
        chunk = src.read1(65536)
        if not chunk:
            print('입력 끝남: Pi 영상이 안 옴 (비밀번호 미입력, 카메라 사용 중, 연결 끊김 중 하나)', flush=True)
            return
        buf += chunk
        while True:
            s = buf.find(b'\xff\xd8')
            e = buf.find(b'\xff\xd9', s + 2) if s >= 0 else -1
            if s < 0 or e < 0:
                buf = buf[s:] if s >= 0 else b''
                break
            with lock:
                latest_in = buf[s:e + 2]
            stats['cam'] += 1
            buf = buf[e + 2:]


def infer_loop():
    global latest_out
    # 첫 장이 올 때까지 모델을 안 불러옴: 로딩 글자가 ssh 비밀번호 줄을 가리지 않게
    while latest_in is None:
        time.sleep(0.1)
    print('영상 받기 시작. 모델 불러오는 중 (10~20초)...', flush=True)
    pipe = PpePipeline(PipelineConfig.from_yaml(ROOT / 'src/robot_perception/config/perception.yaml'))
    print(f'모델 준비 끝. 브라우저에서 http://localhost:{PORT} 를 여세요', flush=True)
    last = None
    t0 = time.monotonic()
    while True:
        with lock:
            jpg = latest_in
        if jpg is None or jpg is last:
            time.sleep(0.01)
            continue
        last = jpg
        bgr = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            continue
        result, dt = pipe.process(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
        draw(bgr, result)
        stats['done'] += 1
        fps = stats['done'] / max(1e-6, time.monotonic() - t0)
        cv2.putText(bgr, f'{dt * 1000:.0f} ms  {fps:.1f} fps', (8, 470),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
        ok, enc = cv2.imencode('.jpg', bgr)
        if ok:
            latest_out = enc.tobytes()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path.startswith('/frame.jpg'):
            data = latest_out or b''
            self.send_response(200 if data else 503)
            self.send_header('Content-Type', 'image/jpeg')
            self.end_headers()
            self.wfile.write(data)
            return
        if self.path != '/stream':
            # 기본 화면: 0.1 s 마다 /frame.jpg 를 다시 받음 (긴 스트림 연결이 끊겨도 스스로 이어짐)
            page = (b'<html><body style="margin:0;background:#000">'
                    b'<img id=i style="width:100%;max-width:960px">'
                    b'<script>const i=document.getElementById("i");'
                    b'function n(){const t=new Image();t.onload=()=>{i.src=t.src;setTimeout(n,100)};'
                    b't.onerror=()=>setTimeout(n,500);t.src="/frame.jpg?"+Date.now()}n()</script>')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html')
            self.end_headers()
            self.wfile.write(page)
            return
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=f')
        self.end_headers()
        sent = None
        try:
            while True:
                data = latest_out
                if data is None or data is sent:
                    time.sleep(0.02)
                    continue
                sent = data
                self.wfile.write(b'--f\r\nContent-Type: image/jpeg\r\n\r\n' + data + b'\r\n')
        except (BrokenPipeError, ConnectionResetError):
            pass


if __name__ == '__main__':
    threading.Thread(target=read_stdin, daemon=True).start()
    threading.Thread(target=infer_loop, daemon=True).start()
    try:
        srv = ThreadingHTTPServer(('127.0.0.1', PORT), Handler)
    except OSError:
        sys.exit(f'{PORT}번 포트를 이미 다른 화면 프로그램이 쓰고 있음. 그 창에서 Ctrl+C 로 끄고 다시 실행')
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print(f"\n끝. 받은 장 {stats['cam']}, 판정한 장 {stats['done']}")
