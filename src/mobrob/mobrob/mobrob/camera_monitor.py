#! /usr/bin/python3
"""Live view of what the robot camera sees (annotated by blob_tracker or aruco).

Started automatically by blob_follow.launch.py and aruco_follow.launch.py
(image_topic /blob/image/compressed or /aruco/image/compressed). Two ways to watch:
  * Window: opens on the Pi's desktop (HDMI / VNC). Started from SSH / VS Code, where
    DISPLAY isn't set, it uses the Pi's own screen :0 if a desktop is running there.
    Press q in the window to close it.
  * Browser: http://<pi-ip>:8080 from any computer on the same network.

The image shows a circle + crosshair on the red ball (green = tracked, orange = at the
image edge, ignored), its x/y/z (camera frame, cm, z to the ball's surface), the red mask
(top right; white = counted as red, tune the RED_* constants in blob_tracker.py with it),
and the follower's mode and front-of-car gap (bottom).
"""
import os
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# Must be set before OpenCV starts Qt.
if not os.environ.get('DISPLAY') and os.path.exists('/tmp/.X11-unix/X0'):
    os.environ['DISPLAY'] = ':0'  # started over SSH: use the Pi's own desktop
# Qt's accessibility bridge talks to the desktop session over D-Bus, and from an SSH
# session that hangs forever inside cv2.namedWindow. This viewer needs neither.
os.environ['QT_ACCESSIBILITY'] = '0'
os.environ['DBUS_SESSION_BUS_ADDRESS'] = '/dev/null'
os.environ.setdefault('QT_X11_NO_MITSHM', '1')

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

PAGE = b"""<!doctype html><html><head><title>Robot camera</title>
<style>body{margin:0;background:#111;color:#ddd;font-family:sans-serif;text-align:center}
img{max-width:100%;height:auto;margin-top:8px}</style></head>
<body><div>Robot camera</div><img src="/stream"></body></html>"""


class FrameStore:
    """Latest JPEG frame, shared between the ROS callback and the HTTP threads."""
    def __init__(self):
        self.jpeg = None
        self.cond = threading.Condition()

    def put(self, jpeg):
        with self.cond:
            self.jpeg = jpeg
            self.cond.notify_all()

    def wait(self, timeout=2.0):
        with self.cond:
            self.cond.wait(timeout)
            return self.jpeg


def make_handler(frames):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == '/stream':
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-cache')
                self.end_headers()
                try:
                    while True:
                        jpeg = frames.wait()
                        if jpeg is None:
                            continue
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                         + str(len(jpeg)).encode() + b'\r\n\r\n' + jpeg + b'\r\n')
                except (BrokenPipeError, ConnectionResetError):
                    pass  # browser closed
            else:
                self.send_response(200)
                self.send_header('Content-Type', 'text/html')
                self.end_headers()
                self.wfile.write(PAGE)

        def log_message(self, *args):
            pass  # keep the terminal quiet
    return Handler


def local_ip():
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(('10.255.255.255', 1))  # no packet is sent
            return s.getsockname()[0]
    except OSError:
        return 'localhost'


class CameraMonitor(Node):
    def __init__(self):
        super().__init__('camera_monitor')
        topic = self.declare_parameter('image_topic', '/blob/image/compressed').value
        port = self.declare_parameter('port', 8080).value
        self.show_window = self.declare_parameter('show_window', True).value and bool(os.environ.get('DISPLAY'))
        self.frames = FrameStore()
        self.latest = None
        self.latest_time = None
        self.create_subscription(CompressedImage, topic, self.image_cb, 1)

        self.server = ThreadingHTTPServer(('0.0.0.0', port), make_handler(self.frames))
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.get_logger().info(f'Camera monitor: open http://{local_ip()}:{port} in a browser')
        if self.show_window:
            self.create_timer(1 / 30, self.show)
            self.get_logger().info(
                f'Also showing a window on display {os.environ["DISPLAY"]} (press q in it to close).')
        else:
            self.get_logger().info('No desktop found: no window, use the browser link.')

    def image_cb(self, msg):
        jpeg = bytes(msg.data)
        self.frames.put(jpeg)
        self.latest = jpeg
        self.latest_time = time.monotonic()

    def show(self):
        if not self.show_window:
            return
        img = None
        if self.latest is not None:
            img = cv2.imdecode(np.frombuffer(self.latest, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            img = np.zeros((480, 640, 3), np.uint8)
            cv2.putText(img, 'Waiting for camera images...', (120, 240),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        elif time.monotonic() - self.latest_time > 1.0:
            cv2.putText(img, 'NO NEW FRAMES', (200, 240), cv2.FONT_HERSHEY_SIMPLEX,
                        1.0, (0, 0, 255), 3)
        cv2.imshow('Robot camera', img)
        if cv2.waitKey(1) == ord('q'):
            cv2.destroyAllWindows()
            self.show_window = False


def main(args=None):
    rclpy.init(args=args)
    node = CameraMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.server.shutdown()
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
