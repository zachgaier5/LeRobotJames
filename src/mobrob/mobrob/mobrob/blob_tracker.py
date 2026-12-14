#! /usr/bin/python3
"""Find the colored ball (BALL_COLOR, on its white stand) in the camera image and publish where it is.

Publishes
---------
/blob                  geometry_msgs/PointStamped, camera frame (x = right, y = down,
                       z = forward out of the lens), meters: the point on the ball's NEAR
                       surface on the line of sight to its center. Only published while the
                       ball is in view, so silence means "nothing seen".
/blob/image/compressed sensor_msgs/CompressedImage (JPEG) of the annotated camera view,
                       with the color mask in the corner - watch it with camera_monitor.

Distance comes from the pinhole model: Z = fx * BALL_DIAMETER / diameter_in_pixels, with fx
from the existing camera calibration (cam_matrix.p). All detection thresholds are the
constants below - tune them while watching the mask in camera_monitor.
"""
import pickle
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from example_interfaces.msg import String
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

WIDTH, HEIGHT = 640, 480

# ---------------------------------------------------------------- target object
BALL_DIAMETER = 0.0465  # m: 1.75 in lattice ball + ~2 mm of blue tape. Overridable with
                        # the object_width parameter (the launch file passes its own default).

# ---------------------------------------------------------------- distance calibration
# Multiplies fx from cam_matrix.p (720.6 px at 640x480) for distance. Measured 2026-12-09
# with a ruler from the lens to the ball CENTER: 43.0 cm -> 81.9 px, 52.5 cm -> 67.0 px.
# Both give fx = 791 px (ratio 1.098 / 1.097), fixed offset ~0.3 cm -> a pure scale error.
# To recheck: ruler lens -> ball center = C_true, read the logged z (to surface), then
# FOCAL_CORRECTION *= C_true / (z + 0.022). Check at two distances: a constant error
# (not a %) means the ruler started somewhere other than the lens.
FOCAL_CORRECTION = 1.10

# ---------------------------------------------------------------- color (OpenCV HSV: H 0..179)
# Pick the ball with BALL_COLOR. Each preset is a list of (lower, upper) HSV ranges; a pixel
# counts if it is in ANY of them.
BALL_COLOR = 'blue'

# BLUE (tape-wrapped ball, measured 2026-12-09 over three captures): ball H 97-111,
#   S 107-216 (5th-95th pct), V 52-255 (shadowed side ~55-90). The camera's auto exposure /
#   white balance changes with what is in view, so the same scene measures differently.
#   Room: maroon wall H 5-8 / 170-175, table H 10-35. A WHITE monitor screen picks up a blue
#   tint (H 101-109, S 71-115) -> S floor 110. A BLUE monitor window is the same color as
#   the ball (S 146-179) and can't be separated: never have one right behind the ball.
BLUE_RANGES = [((100, 110, 50), (120, 255, 255))]

# RED (lattice ball): ball H 170-179, S median 155-210; maroon wall H 158-178 S 70-120;
#   red chairs H 171-5 S 120-210. Red wraps around hue 0/180, so it needs two ranges
#   (166-179 and 0-3); the 0-3 range mostly adds wall and chairs, so it is left out.
#   SATURATION >= 150 is what separates the red ball from the wall.
RED_RANGES = [((166, 150, 90), (179, 255, 255))]   # add ((0, 150, 90), (3, 255, 255)) if needed

COLOR_RANGES = {'blue': BLUE_RANGES, 'red': RED_RANGES}[BALL_COLOR]

# ---------------------------------------------------------------- morphology (pixels)
CLOSE_KERNEL = 9        # closing (dilate then erode) bridges the lattice holes into one blob
CLOSE_ITERATIONS = 2
OPEN_KERNEL = 3         # small opening afterwards removes isolated colored speckles

# ---------------------------------------------------------------- blob filters
MIN_AREA = 60           # px^2 of the blob's convex hull (ball ~2.5 m away); smaller = noise
MAX_AREA = WIDTH * HEIGHT * 0.9
MIN_CIRCULARITY = 0.80  # 4*pi*A/P^2 of the convex hull; circle 1.0, square 0.785
MIN_FILL = 0.55         # hull area / min-enclosing-circle area; the stand's cup hides the
                        # ball's bottom, so a real ball scores only ~0.65
EDGE_MARGIN = 2         # px; a ball cut off by the image edge looks too small -> ignore it

# ---------------------------------------------------------------- white stand check
# The ball sits in a white stand, so right below a real ball there is white. The wall and
# chairs have none. Set REQUIRE_STAND = False if the ball is used without its stand.
REQUIRE_STAND = True
STAND_MAX_S = 130       # "white" = not strongly colored (auto white balance makes the
                        # stand look cream: S 0-35 in one capture, 75-124 in others) ...
STAND_MIN_V = 100       # ... and fairly bright: stand V 125-188 depending on exposure,
                        # dark maroon wall ~70
STAND_MIN_WHITE = 0.5   # fraction of white pixels required in the patch below the ball
STAND_DEPTH = 0.8       # patch height below the ball, in ball widths (stand is ~1.4 tall):
                        # a thin white line (table edge, a box) under a colored thing fails

# ---------------------------------------------------------------- confirmation over frames
# A new ball must be seen in CONFIRM_FRAMES consecutive frames at about the same place and
# size before anything is published (rejects one-frame glitches). Once LOCKED, the gate is
# much looser: when the car turns at 0.5-1 rad/s the ball moves 25-50 px per frame at ~16 fps,
# and a strict gate made the tracker go silent on every turn (car stopped, re-acquired,
# turned, lost it again...).
CONFIRM_FRAMES = 3      # consecutive consistent detections needed to lock on
MAX_JUMP = 0.5          # acquiring: max center move between frames, fraction of diameter
MAX_SIZE_CHANGE = 0.25  # acquiring: max relative diameter change between frames
TRACK_MAX_JUMP_PX = 160  # locked: max center move between frames, pixels
TRACK_MAX_SIZE_CHANGE = 0.35  # locked: max relative diameter change between frames
MAX_MISSED_FRAMES = 2   # locked: frames without a ball (blur) before the lock is dropped


def has_stand_below(hsv, x, y, w, h):
    """True if a white column (the stand's neck) runs down from just below the blob."""
    depth = max(6, int(STAND_DEPTH * w))
    top = y + h + 1
    patch = hsv[top:top + depth, max(x + int(0.35 * w), 0):x + int(0.65 * w) + 1]
    if patch.size == 0 or patch.shape[0] < 0.8 * depth:
        return False  # stand not (fully) in view below the ball
    white = (patch[..., 1] <= STAND_MAX_S) & (patch[..., 2] >= STAND_MIN_V)
    return white.mean() >= STAND_MIN_WHITE


def find_ball(frame):
    """Return (mask, ball or None), ball = (u, v, diameter_px) in pixels.

    Plain function (no ROS) so it can be unit-tested on saved images.
    """
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lower, upper in COLOR_RANGES:
        mask |= cv2.inRange(hsv, np.array(lower), np.array(upper))
    # Close FIRST: an opening first would erase the thin lattice struts at a distance.
    close_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (CLOSE_KERNEL, CLOSE_KERNEL))
    open_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (OPEN_KERNEL, OPEN_KERNEL))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, close_k, iterations=CLOSE_ITERATIONS)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, open_k)

    best, best_area = None, 0.0
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for contour in contours:
        # The convex hull of the lattice outline is the ball's disk: holes and the ragged
        # rim of open cells don't matter. (Closing doesn't grow the blob, so size is kept.)
        hull = cv2.convexHull(contour)
        area = cv2.contourArea(hull)
        if not MIN_AREA <= area <= MAX_AREA or area <= best_area:
            continue
        perimeter = cv2.arcLength(hull, True)
        circularity = 4 * np.pi * area / (perimeter * perimeter) if perimeter > 0 else 0.0
        _, radius = cv2.minEnclosingCircle(hull)
        fill = area / (np.pi * radius * radius) if radius > 0 else 0.0
        if circularity < MIN_CIRCULARITY or fill < MIN_FILL:
            continue
        x, y, w, h = cv2.boundingRect(hull)
        if (x <= EDGE_MARGIN or y <= EDGE_MARGIN or x + w >= WIDTH - 1 - EDGE_MARGIN
                or y + h >= HEIGHT - 1 - EDGE_MARGIN):
            continue  # cut off by the image edge: wrong size, and often a screen corner
        if REQUIRE_STAND and not has_stand_below(hsv, x, y, w, h):
            continue
        # Diameter = blob WIDTH: the stand's cup hides the bottom of the ball, so height and
        # the enclosing circle are unreliable; the width is the full equator. The center is
        # half a width below the top (the top edge is never hidden).
        best, best_area = (x + w / 2, y + w / 2, float(w)), area
    return mask, best


def load_calibration():
    """Camera matrix + distortion, scaled from the 1280x960 calibration to 640x480."""
    directory = Path(__file__).resolve().parent
    if not (directory / 'cam_matrix.p').exists():
        from ament_index_python.packages import get_package_share_directory
        directory = Path(get_package_share_directory('mobrob')) / 'config'
    with (directory / 'cam_matrix.p').open('rb') as stream:
        cam_matrix = pickle.load(stream, encoding='bytes').astype(float)
    with (directory / 'dist_matrix.p').open('rb') as stream:
        dist_matrix = pickle.load(stream, encoding='bytes')
    cam_matrix[:2, :] *= 0.5
    return cam_matrix, dist_matrix


def consistent(prev, ball, locked=False):
    """True if two detections (u, v, d) plausibly are the same ball in consecutive frames."""
    (u0, v0, d0), (u1, v1, d1) = prev, ball
    jump = np.hypot(u1 - u0, v1 - v0)
    if locked:
        return jump <= TRACK_MAX_JUMP_PX and abs(d1 - d0) <= TRACK_MAX_SIZE_CHANGE * max(d0, d1)
    return jump <= MAX_JUMP * max(d0, d1) and abs(d1 - d0) <= MAX_SIZE_CHANGE * max(d0, d1)


class BallGate:
    """Decide per frame whether a detection is trustworthy enough to publish (no ROS)."""

    def __init__(self):
        self.last, self.streak, self.misses, self.locked = None, 0, 0, False

    def update(self, ball):
        """Feed one frame's detection (or None); return True if it should be published."""
        if ball is None:
            self.misses += 1
            if not self.locked or self.misses > MAX_MISSED_FRAMES:
                self.last, self.streak, self.locked = None, 0, False
            return False
        if self.last is not None and consistent(self.last, ball, self.locked):
            self.streak += 1
        else:
            self.streak, self.locked = 1, False  # something else: start confirming again
        self.last, self.misses = ball, 0
        self.locked = self.locked or self.streak >= CONFIRM_FRAMES
        return self.locked


class BlobTracker(Node):
    def __init__(self):
        super().__init__('blob_tracker')
        p = lambda name, default: self.declare_parameter(name, default).value
        device = p('camera_device', '/dev/video0')
        self.object_width = p('object_width', BALL_DIAMETER)  # m, real ball diameter
        self.publish_image = p('publish_image', True)
        self.jpeg_quality = p('jpeg_quality', 70)

        self.cam_matrix, self.dist_matrix = load_calibration()
        # Effective focal length for distance; the lateral x/y below use the same values,
        # so they stay consistent (x = (u - cx) * diameter / pixel diameter either way).
        self.fx = self.cam_matrix[0, 0] * FOCAL_CORRECTION
        self.fy = self.cam_matrix[1, 1] * FOCAL_CORRECTION
        self.cx, self.cy = self.cam_matrix[0, 2], self.cam_matrix[1, 2]

        self.pub_blob = self.create_publisher(PointStamped, '/blob', 1)
        self.pub_image = self.create_publisher(CompressedImage, '/blob/image/compressed', 1)
        # Follower status (mode, gap) is drawn into the monitor image.
        self.follower_status, self.follower_status_time = '', -1e9
        self.create_subscription(String, '/blob_follower/status', self.status_cb, 1)

        self.camera = cv2.VideoCapture(device, cv2.CAP_V4L2)
        if not self.camera.isOpened():
            raise RuntimeError(f'Cannot open {device}. Check the camera and its permissions.')
        self.camera.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        self.camera.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        self.camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # always use the freshest frame
        self.last_frame_time = time.monotonic()
        self.fps = 0.0
        self.gate = BallGate()
        self.create_timer(1 / 30, self.process_frame)
        self.get_logger().info(
            f'Looking for {BALL_COLOR} ball, diameter {self.object_width} m, fx {self.fx:.1f} px '
            f'(calibration x {FOCAL_CORRECTION}).')

    def status_cb(self, msg):
        self.follower_status, self.follower_status_time = msg.data, time.monotonic()

    def process_frame(self):
        success, frame = self.camera.read()
        stamp = self.get_clock().now().to_msg()
        if not success or frame is None or frame.shape[:2] != (HEIGHT, WIDTH):
            self.get_logger().warn('Bad camera frame, skipping.', throttle_duration_sec=2.0)
            return
        now = time.monotonic()
        self.fps += 0.1 * (1.0 / max(now - self.last_frame_time, 1e-3) - self.fps)
        self.last_frame_time = now

        mask, ball = find_ball(frame)
        trusted = self.gate.update(ball)
        status, color = f'NO {BALL_COLOR.upper()} BALL', (0, 0, 255)
        if ball is not None and not trusted:
            u, v, d = ball
            status, color = f'CONFIRMING {self.gate.streak}/{CONFIRM_FRAMES}', (0, 255, 255)
            cv2.circle(frame, (int(u), int(v)), int(d / 2), color, 2)
        elif ball is not None:
            u, v, d = ball
            # A ball cut off by the image edge looks smaller -> too far away. Don't trust it
            # (the follower stops, or finishes blind, when sightings stop).
            if (u - d / 2 <= EDGE_MARGIN or u + d / 2 >= WIDTH - 1 - EDGE_MARGIN
                    or v - d / 2 <= EDGE_MARGIN or v + d / 2 >= HEIGHT - 1 - EDGE_MARGIN):
                status, color = 'BALL AT IMAGE EDGE (ignored)', (0, 165, 255)
            else:
                # Pinhole model: depth of the ball's center from its apparent diameter.
                z_center = self.fx * self.object_width / d
                # The follower's stop distance is to the object's surface, not its center.
                z = z_center - self.object_width / 2
                msg = PointStamped()
                msg.header.stamp = stamp
                msg.header.frame_id = 'camera'
                msg.point.x = float((u - self.cx) * z / self.fx)
                msg.point.y = float((v - self.cy) * z / self.fy)
                msg.point.z = float(z)
                self.pub_blob.publish(msg)
                status, color = (f'x {msg.point.x * 100:+.1f}  y {msg.point.y * 100:+.1f}  '
                                 f'z {z * 100:.1f} cm (surface)', (0, 255, 0))
                self.get_logger().info(
                    f'{BALL_COLOR} ball at x={msg.point.x:+.3f} y={msg.point.y:+.3f} z={z:.3f} m to surface '
                    f'(pixel {u:.0f},{v:.0f}, {d:.0f}px diameter)', throttle_duration_sec=1.0)
                cv2.drawMarker(frame, (int(u), int(v)), color, cv2.MARKER_CROSS, 20, 2)
            cv2.circle(frame, (int(u), int(v)), int(d / 2), color, 2)

        if self.publish_image and self.pub_image.get_subscription_count() > 0:
            self.publish_annotated(frame, mask, status, color)

    def publish_annotated(self, frame, mask, status, color):
        # Mask thumbnail in the top-right corner (white = counted as the ball's color).
        thumb = cv2.resize(cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR), (WIDTH // 4, HEIGHT // 4))
        frame[0:HEIGHT // 4, WIDTH - WIDTH // 4:WIDTH] = thumb
        cv2.rectangle(frame, (WIDTH - WIDTH // 4, 0), (WIDTH - 1, HEIGHT // 4), (255, 255, 255), 1)
        cv2.line(frame, (int(self.cx), 0), (int(self.cx), HEIGHT), (255, 255, 0), 1)  # optical center
        cv2.putText(frame, status, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
        if time.monotonic() - self.follower_status_time < 1.0:
            cv2.putText(frame, self.follower_status, (10, HEIGHT - 35), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (255, 255, 0), 2)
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
    node = BlobTracker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.camera.release()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
