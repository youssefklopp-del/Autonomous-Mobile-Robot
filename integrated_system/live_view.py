#!/usr/bin/env python3
"""live_view: shows the camera with the detected lane (/vision/overlay) in a laptop browser.
Run on the Pi: bash live_view.sh   then open  http://<pi-ip>:8080  on the laptop.  Ctrl+C to stop.
It only reads topics and asks the vision node for an overlay every 0.2 s (instead of every 1 s)."""
import json, threading, time, socket
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
import cv2, rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParameters
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge

PORT, PERIOD, VISION = 8080, 0.2, '/amr_vision'
lock = threading.Lock()
latest = {'jpg': None, 'n': 0, 'status': {}, 'lane': ''}

class View(Node):
    def __init__(self):
        super().__init__('live_view')
        self.br = CvBridge()
        self.create_subscription(Image, '/vision/overlay', self.on_image, 2)
        self.create_subscription(String, '/control/status', self.on_status, 10)
        self.cli = self.create_client(SetParameters, VISION + '/set_parameters')
        self.create_timer(2.0, self.keep_period)   # run1.sh/run2.sh restart the vision node: set it again

    def keep_period(self):
        if self.cli.service_is_ready():
            req = SetParameters.Request(); req.parameters = [Parameter('debug_period', value=PERIOD).to_parameter_msg()]
            self.cli.call_async(req)

    def on_status(self, m):
        try: d = json.loads(m.data)
        except ValueError: return
        if 'state' in d:
            with lock: latest['status'] = d

    def on_image(self, m):
        img = self.br.imgmsg_to_cv2(m, 'bgr8')
        with lock: st = dict(latest['status'])
        txt = '%s  %s   v=%.2f  changes=%s' % (st.get('state', '-'), st.get('reason', ''), st.get('v_mps', 0.0), st.get('lane_changes', '-'))
        cv2.rectangle(img, (0, 0), (img.shape[1], 30), (0, 0, 0), -1)
        cv2.putText(img, txt, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with lock: latest['jpg'] = jpg.tobytes(); latest['n'] += 1

PAGE = b"""<!doctype html><html><head><meta charset=utf-8><title>AMR live view</title>
<style>body{background:#111;color:#ddd;font-family:sans-serif;text-align:center;margin:0}img{width:min(100vw,960px);margin-top:10px}</style>
</head><body><h3>AMR camera + lane detection (live)</h3><img src="/stream"></body></html>"""

class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def do_GET(self):
        if self.path != '/stream':
            self.send_response(200); self.send_header('Content-Type', 'text/html'); self.end_headers(); self.wfile.write(PAGE); return
        self.send_response(200); self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame'); self.end_headers()
        seen = -1
        try:
            while True:
                with lock: n, jpg = latest['n'], latest['jpg']
                if jpg is None or n == seen: time.sleep(0.03); continue
                seen = n
                self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n' % len(jpg) + jpg + b'\r\n')
        except (BrokenPipeError, ConnectionResetError):
            pass

def main():
    rclpy.init(); node = View()
    srv = ThreadingHTTPServer(('0.0.0.0', PORT), Handler); srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    ip = socket.gethostbyname(socket.gethostname())
    print('live view ready: open  http://10.201.5.107:%d  on the laptop (Ctrl+C to stop)' % PORT, flush=True)
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        try:
            req = SetParameters.Request(); req.parameters = [Parameter('debug_period', value=1.0).to_parameter_msg()]
            if node.cli.service_is_ready(): rclpy.spin_until_future_complete(node, node.cli.call_async(req), timeout_sec=1.0)
        except Exception: pass
        srv.shutdown(); node.destroy_node(); rclpy.try_shutdown()

if __name__ == '__main__':
    main()
