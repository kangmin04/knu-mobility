#!/usr/bin/env python3
"""
실차 카메라를 브라우저로 보는 도구 (대회 실행과 별개, 주행에 영향 없음)

실행 (Pi에서, run.sh를 띄운 다음 다른 터미널에서):
  cd ~/knu-mobility/competition/problem1_picarx/real/jazzy
  source /opt/ros/jazzy/setup.bash && source install/setup.bash
  export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-49} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST   # run.sh와 같은 식 (Pi는 .bashrc 때문에 5)
  python3 ~/knu-mobility/picar_tests/camera_viewer.py

맥 브라우저에서 http://<Pi IP>:8080  (맥과 Pi가 같은 Wi-Fi여야 함)

보여 주는 것:
  - 원본    /camera/image_raw               (camera_node)
  - 디버그  /race/lane_debug/compressed     (controller.py의 render_lane_debug 결과)

옵션:
  --port 8080     웹 포트
  --fps 8         브라우저로 보내는 최대 초당 장수 (Pi CPU 절약용)
  --width 320     브라우저로 보내는 원본 영상 가로 크기
  --no-debug      디버그 영상을 구독하지 않음. 구독하는 동안에는 race_student가
                  디버그 그림을 그리느라 CPU를 조금 더 쓴다 (node.py 참고)
"""
import argparse
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

PAGE = """<!doctype html>
<html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>PiCar 카메라</title>
<style>
  body { margin: 0; padding: 16px; background: #111; color: #ddd; font-family: sans-serif; }
  .row { display: flex; flex-wrap: wrap; gap: 16px; }
  figure { margin: 0; flex: 1 1 320px; max-width: 640px; }
  img { width: 100%; background: #222; }
  figcaption { font-size: 14px; padding: 4px 0; }
  .stat { color: #8c8; font-family: monospace; }
  .stale { color: #e66; }
</style></head>
<body>
<div class="row">
  <figure><figcaption>원본 <code>/camera/image_raw</code> <span class="stat" id="raw">-</span></figcaption>
    <img src="/raw.mjpg" alt="원본 영상"></figure>
  <figure><figcaption>차선 디버그 <code>/race/lane_debug/compressed</code> <span class="stat" id="debug">-</span></figcaption>
    <img src="/debug.mjpg" alt="디버그 영상"></figure>
</div>
<p style="font-size:13px;color:#888">스냅샷: <a href="/raw.jpg" style="color:#8af">원본</a> · <a href="/debug.jpg" style="color:#8af">디버그</a>
 (새 탭에서 열고 저장) · ROS_DOMAIN_ID <span id="domain">-</span></p>
<script>
async function poll() {
  try {
    const s = await (await fetch('/status')).json();
    document.getElementById('domain').textContent = s.domain;
    for (const k of ['raw', 'debug']) {
      const el = document.getElementById(k), v = s[k];
      if (!v.enabled) { el.textContent = '(꺼짐 --no-debug)'; el.className = 'stat'; continue; }
      if (v.age === null) { el.textContent = k === 'raw' ? '수신 없음 (터미널 경고 확인)' : '수신 없음 (컨트롤러가 결과를 낼 때만 나옴)'; el.className = 'stat stale'; continue; }
      el.textContent = v.fps.toFixed(1) + ' fps · 마지막 ' + v.age.toFixed(1) + '초 전';
      el.className = v.age > 1 ? 'stat stale' : 'stat';
    }
  } catch (e) {}
  setTimeout(poll, 1000);
}
poll();
</script>
</body></html>
"""


DOMAIN = '0'  # main()에서 환경변수로 채운다


class Stream:
    """토픽 하나의 최신 JPEG와 수신 통계."""

    def __init__(self, enabled=True):
        self.enabled = enabled
        self.cond = threading.Condition()
        self.jpeg = None          # 브라우저로 보낼 최신 JPEG
        self.seq = 0              # 새 JPEG가 생길 때마다 증가
        self.last_rx = None       # 마지막 수신 시각 (time.monotonic)
        self.rx_times = []        # 최근 수신 시각들 (fps 계산용)
        self.last_encode = 0.0
        self.viewers = 0          # 지금 이 스트림을 보는 브라우저 수

    def received(self):
        now = time.monotonic()
        self.last_rx = now
        self.rx_times = [t for t in self.rx_times if now - t < 2.0] + [now]

    def due(self, fps):
        return self.viewers > 0 and time.monotonic() - self.last_encode >= 1.0 / fps

    def put(self, jpeg):
        with self.cond:
            self.jpeg = jpeg
            self.seq += 1
            self.last_encode = time.monotonic()
            self.cond.notify_all()

    def status(self):
        now = time.monotonic()
        recent = [t for t in self.rx_times if now - t < 2.0]
        fps = (len(recent) - 1) / (recent[-1] - recent[0]) if len(recent) > 1 and recent[-1] > recent[0] else 0.0
        return {'enabled': self.enabled, 'fps': fps,
                'age': None if self.last_rx is None else now - self.last_rx}


class ViewerNode(Node):
    def __init__(self, args, raw, debug):
        super().__init__('camera_viewer')
        self.args, self.raw, self.debug = args, raw, debug
        self.bridge = CvBridge()
        self.create_subscription(Image, args.raw_topic, self.on_raw, qos_profile_sensor_data)
        self.started = time.monotonic()
        self.warned = False
        self.create_timer(1.0, self.check_input)
        if debug.enabled:
            self.create_subscription(CompressedImage, args.debug_topic, self.on_debug, qos_profile_sensor_data)

    def check_input(self):
        # 5초 넘게 원본 영상이 안 오면 흔한 원인을 한 번 알려 준다
        last = self.raw.last_rx
        idle = time.monotonic() - (last if last is not None else self.started)
        if idle > 5 and not self.warned:
            self.warned = True
            self.get_logger().warn(
                f'{idle:.0f}초째 {self.args.raw_topic} 수신 없음. 확인할 것: '
                f'(1) run.sh가 실행 중인지 '
                f'(2) run.sh 터미널과 ROS_DOMAIN_ID가 같은지 (지금 {DOMAIN}, 양쪽에서 echo $ROS_DOMAIN_ID) '
                f'(3) 이 터미널에서 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST를 export했는지')
        elif idle <= 5 and self.warned:
            self.warned = False
            self.get_logger().info('영상 수신 재개')

    def on_raw(self, msg):
        self.raw.received()
        if not self.raw.due(self.args.fps):
            return  # 보는 사람이 없거나 너무 자주 오면 변환하지 않는다
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        h, w = frame.shape[:2]
        if w > self.args.width:
            frame = cv2.resize(frame, (self.args.width, int(h * self.args.width / w)), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            self.raw.put(buf.tobytes())

    def on_debug(self, msg):
        self.debug.received()
        if self.debug.due(self.args.fps) and 'jp' in msg.format.lower():
            self.debug.put(bytes(msg.data))  # 이미 JPEG라 그대로 보낸다


def make_handler(streams):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass  # 요청마다 로그를 찍지 않는다

        def send(self, code, ctype, body):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split('?')[0]
            if path == '/':
                return self.send(200, 'text/html; charset=utf-8', PAGE.encode())
            if path == '/status':
                return self.send(200, 'application/json',
                                 json.dumps({'domain': DOMAIN,
                                             **{k: s.status() for k, s in streams.items()}}).encode())
            name, _, ext = path.lstrip('/').partition('.')
            stream = streams.get(name)
            if stream is None or ext not in ('mjpg', 'jpg'):
                return self.send(404, 'text/plain', b'not found')
            if ext == 'jpg':
                return self.snapshot(stream)
            self.mjpeg(stream)

        def snapshot(self, stream):
            with stream.cond:
                stream.viewers += 1
                stream.cond.wait_for(lambda: stream.jpeg is not None, timeout=3)
                stream.viewers -= 1
                jpeg = stream.jpeg
            if jpeg is None:
                return self.send(503, 'text/plain; charset=utf-8', '영상이 아직 없음'.encode())
            self.send(200, 'image/jpeg', jpeg)

        def mjpeg(self, stream):
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            with stream.cond:
                stream.viewers += 1
            seen = -1
            try:
                while True:
                    with stream.cond:
                        def fresh():
                            return stream.jpeg is not None and stream.seq != seen
                        if not stream.cond.wait_for(fresh, timeout=5):
                            continue  # 아직 영상이 없거나 5초 동안 새 영상 없음, 계속 기다린다
                        seen, jpeg = stream.seq, stream.jpeg
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                     + str(len(jpeg)).encode() + b'\r\n\r\n' + jpeg + b'\r\n')
            except (BrokenPipeError, ConnectionResetError):
                pass  # 브라우저 탭을 닫음
            finally:
                with stream.cond:
                    stream.viewers -= 1

    return Handler


def main():
    global DOMAIN
    DOMAIN = os.environ.get('ROS_DOMAIN_ID', '0(미설정)')
    p = argparse.ArgumentParser(description='실차 카메라 웹 뷰어')
    p.add_argument('--port', type=int, default=8080)
    p.add_argument('--fps', type=float, default=8.0)
    p.add_argument('--width', type=int, default=320)
    p.add_argument('--no-debug', action='store_true')
    p.add_argument('--raw-topic', default='/camera/image_raw')
    p.add_argument('--debug-topic', default='/race/lane_debug/compressed')
    args, ros_args = p.parse_known_args()
    if args.fps <= 0 or args.width < 16:
        p.error('--fps는 0보다 크고 --width는 16 이상이어야 함')

    streams = {'raw': Stream(), 'debug': Stream(enabled=not args.no_debug)}
    rclpy.init(args=ros_args)
    node = ViewerNode(args, streams['raw'], streams['debug'])
    try:
        server = ThreadingHTTPServer(('0.0.0.0', args.port), make_handler(streams))
    except OSError as e:
        node.get_logger().error(f'포트 {args.port}를 열 수 없음 ({e.strerror}). 뷰어가 이미 실행 중이면 '
                                f'그 터미널에서 Ctrl+C, 아니면 --port 8081처럼 다른 포트로 실행')
        node.destroy_node()
        rclpy.shutdown()
        return
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f'ROS_DOMAIN_ID={DOMAIN}, {args.raw_topic} 대기 중. '
                           f'브라우저: http://<Pi IP>:{args.port}  (Ctrl+C로 종료)')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
