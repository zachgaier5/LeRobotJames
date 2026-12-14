#! /usr/bin/python3
"""Detect 6x6 ArUco tags and publish camera-frame poses on /aruco.

Publishes
  /aruco                   String 'ID:5,x,y,z,rx,ry,rz ID:2,...' (camera frame: x right,
                           y down, z forward, meters; rotation vector in rad)
  /aruco/image/compressed  annotated JPEG for camera_monitor: tag outlines + axes, each
                           tag's id and x/y/z in cm, and the follower's status line.
Subscribes
  /aruco/enable            Bool; False pauses tag detection (the follower sends it while
                           driving blind) to free CPU. The image keeps coming at 1/3 rate.

Based on the tracker by Peter Adamczyk, University of Wisconsin–Madison.
"""
import pickle
import time
from pathlib import Path

import cv2
from cv2 import aruco
import rclpy
from example_interfaces.msg import Bool, String
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

WIDTH, HEIGHT = 640, 480


def calibration_directory():
    directory = Path(__file__).resolve().parent
    if (directory / 'cam_matrix.p').exists():
        return directory
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('mobrob')) / 'config'


class ARUCOTracker(Node):
    def __init__(self):
        super().__init__('aruco_tracker')
        device = self.declare_parameter('camera_device', '/dev/video0').value
        self.show_video = self.declare_parameter('show_video', True).value
        self.marker_side_length = self.declare_parameter('marker_side_length', 0.061).value
        self.target_id = self.declare_parameter('target_id', -1).value  # highlighted in the image
        self.jpeg_quality = self.declare_parameter('jpeg_quality', 70).value
        directory = calibration_directory()
        with (directory / 'cam_matrix.p').open('rb') as stream:
            self.cam_matrix = pickle.load(stream, encoding='bytes')
        with (directory / 'dist_matrix.p').open('rb') as stream:
            self.dist_matrix = pickle.load(stream, encoding='bytes')
        # Original workspace calibration was used at 1280 x 960.
        self.cam_matrix[:2, :] *= 0.5
        # Ruler check (blob work, 2026-12-09): this calibration reads distances ~10% short.
        focal_correction = self.declare_parameter('focal_correction', 1.0).value
        self.cam_matrix[0, 0] *= focal_correction
        self.cam_matrix[1, 1] *= focal_correction
        self.dictionary = aruco.getPredefinedDictionary(aruco.DICT_6X6_250)
        self.pub_aruco = self.create_publisher(String, '/aruco', 1)
        self.pub_image = self.create_publisher(CompressedImage, '/aruco/image/compressed', 1)
        self.follower_status, self.follower_status_time = '', -1e9
        self.create_subscription(String, '/aruco_follower/status', self.status_cb, 1)
        self.detect_enabled = True
        self.frame_count = 0
        self.create_subscription(Bool, '/aruco/enable', self.enable_cb, 1)
        self.camera = cv2.VideoCapture(device, cv2.CAP_V4L2)
        if not self.camera.isOpened():
            raise RuntimeError(f'Cannot open {device}. Check the C270 capture device and camera permissions.')
        self.camera.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        self.camera.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        self.camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # always use the freshest frame
        self.last_frame_time = time.monotonic()
        self.fps = 0.0
        self.create_timer(1 / 30, self.stream_aruco)

    def enable_cb(self, msg):
        self.detect_enabled = bool(msg.data)

    def status_cb(self, msg):
        self.follower_status, self.follower_status_time = msg.data, time.monotonic()

    def stream_aruco(self):
        success, frame = self.camera.read()
        if not success or frame is None or frame.shape[:2] != (HEIGHT, WIDTH):
            self.get_logger().warn('Bad camera frame, skipping.', throttle_duration_sec=2.0)
            return
        now = time.monotonic()
        self.fps += 0.1 * (1.0 / max(now - self.last_frame_time, 1e-3) - self.fps)
        self.last_frame_time = now
        self.frame_count += 1
        if not self.detect_enabled:
            # Driving blind: skip detection; keep the monitor alive at a third of the rate.
            if self.frame_count % 3 == 0 and self.pub_image.get_subscription_count() > 0:
                self.publish_annotated(frame, 'DETECTION PAUSED (driving blind)', (0, 255, 255))
            return
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = aruco.detectMarkers(gray, self.dictionary)
        status, color = 'NO TAG', (0, 0, 255)
        if ids is not None:
            rot_vec, trans_vec, _ = aruco.estimatePoseSingleMarkers(
                corners, self.marker_side_length, self.cam_matrix, self.dist_matrix)
            records = []
            labels = []
            for marker_id, translation, rotation in zip(ids.flat, trans_vec, rot_vec):
                values = [*translation.flat, *rotation.flat]
                records.append(f'ID:{marker_id},' + ','.join(f'{v:.3f}' for v in values))
                cv2.drawFrameAxes(frame, self.cam_matrix, self.dist_matrix,
                                  rotation, translation, self.marker_side_length)
                x, y, z = (v * 100 for v in translation.flat)
                labels.append((marker_id, f'ID {marker_id}: x {x:+.1f} y {y:+.1f} z {z:.1f} cm'))
            self.pub_aruco.publish(String(data=' '.join(records)))
            aruco.drawDetectedMarkers(frame, corners, ids)
            target = [text for marker_id, text in labels if marker_id == self.target_id]
            if target:
                status, color = target[0], (0, 255, 0)
            else:
                status, color = '  '.join(text for _, text in labels), (0, 165, 255)
                if self.target_id >= 0:
                    status += '  (not the target)'
        if self.pub_image.get_subscription_count() > 0:
            self.publish_annotated(frame, status, color)
        if self.show_video:
            cv2.imshow('ArUco tracker', frame)
            if cv2.waitKey(1) == ord('q'):
                rclpy.try_shutdown()

    def publish_annotated(self, frame, status, color):
        cv2.line(frame, (int(self.cam_matrix[0, 2]), 0), (int(self.cam_matrix[0, 2]), HEIGHT),
                 (255, 255, 0), 1)  # optical center
        cv2.putText(frame, status, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        if time.monotonic() - self.follower_status_time < 1.0:
            cv2.putText(frame, self.follower_status, (10, HEIGHT - 35), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, (255, 255, 0), 2)
        cv2.putText(frame, f'{self.fps:.0f} fps', (10, HEIGHT - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        ok, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        if ok:
            msg = CompressedImage()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.format = 'jpeg'
            msg.data = jpeg.tobytes()
            self.pub_image.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ARUCOTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.camera.release()
        if node.show_video:
            cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
