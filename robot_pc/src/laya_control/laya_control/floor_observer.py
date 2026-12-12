"""Visualize candidate floor contacts from a forward-facing camera."""
from math import isfinite

import cv2
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Header


def locate(frame):
    """Compare the lower scene to the visible floor at the foot of the image."""
    h, w = frame.shape[:2]
    # Visible corridor on the operator's 320x240 reference image. Both side
    # lines leave the field of view before reaching the bottom of the frame.
    reference_outline = np.array([(0, 154), (119, 119), (220, 121),
                                  (319, 162), (319, 239), (0, 239)])
    polygon = np.rint(reference_outline * [(w-1)/319, (h-1)/239]).astype(np.int32)
    far_y = polygon[:, 1].min()
    lab = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2LAB)
    reference = np.median(lab[round(.91*h):], axis=(0, 1))
    mask = np.uint8(np.linalg.norm(lab - reference, axis=2) > 40)
    # A cast shadow can merge with the object in the colour-distance mask.
    # Trace downwards only after a distinct dark-object / lighter-floor edge.
    light = lab[:, :, 0].astype(np.int16)
    floor_colour = np.linalg.norm(lab[:, :, 1:] - reference[1:], axis=2) <= 12
    floor_tone = floor_colour & (light >= 0.42 * reference[0]) & (light < reference[0])
    span = max(2, round(.015*h))
    shadow_start = np.zeros_like(floor_tone)
    shadow_start[span:] = (floor_tone[span:] & (light[:-span] < 0.40 * reference[0])
                           & (light[span:] - light[:-span] >= 22))
    rows = np.arange(h)[:, None]
    last_edge = np.maximum.accumulate(np.where(shadow_start, rows, -1), axis=0)
    # A bright floor seam can separate two parts of the same shadow. Follow
    # floor-coloured pixels across it, but stop at a new dark leading edge.
    continuation = floor_colour & (light >= 0.42 * reference[0])
    smooth_light = cv2.morphologyEx(light, cv2.MORPH_OPEN,
                                    np.ones((2*span+1, 1), np.uint8))
    continuation[span:] &= smooth_light[:-span] - smooth_light[span:] < 28
    last_break = np.maximum.accumulate(np.where(continuation, -1, rows), axis=0)
    mask[(last_edge > last_break) & (rows - last_edge <= round(.16*h))] = 0
    mask[:far_y] = 0
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    contacts = []
    for contour in contours:
        if cv2.contourArea(contour) < .003*w*h:
            continue
        x, y, width, height = cv2.boundingRect(contour)
        bottom = contour[:, 0, :]
        # Use the bottom silhouette across the object rather than its box centre.
        edge = [(int(col), int(bottom[bottom[:, 0] == col, 1].max()))
                for col in np.unique(bottom[:, 0])]
        # A smooth reflection can cross the colour threshold without a physical
        # lower edge. Require local image contrast across the proposed contact.
        cols, ys = np.array(edge).T
        radius = max(1, span//2)
        above = lab[np.maximum(0, ys-radius), cols].astype(np.int16)
        below = lab[np.minimum(h-1, ys+radius), cols].astype(np.int16)
        supported = (np.linalg.norm(above - below, axis=1) >= 18) | (ys+radius >= h)
        edge = [pt for pt, valid in zip(edge, supported) if valid]
        if len(edge) < max(2, round(.02*w)):
            continue
        inside = [pt for pt in edge if cv2.pointPolygonTest(polygon, pt, False) >= 0]
        hit = len(inside) >= max(2, round(.02*w))
        point = max(inside if hit else edge, key=lambda pt: pt[1])
        contacts.append((hit, point, (x, y, width, height)))
    return polygon, contacts


class FloorObserver(Node):
    """Publish a stamped diagnostic overlay without commanding the robot."""

    def __init__(self):
        super().__init__('floor_observer')
        topic = self.declare_parameter('image_topic', '/camera/image_raw/compressed').value
        max_age = self.declare_parameter('max_frame_age_s', 1.0).value
        if not isfinite(max_age) or max_age <= 0:
            raise ValueError('max_frame_age_s must be finite and positive')
        self.max_age_ns = round(max_age * 1e9)
        self.last_header = None
        self.status_pub = self.create_publisher(DiagnosticArray, '/laya/floor_status', 1)
        self.create_timer(0.25, self.check_camera)
        self.pub = self.create_publisher(CompressedImage, '/laya/floor_overlay', 1)
        self.create_subscription(CompressedImage, topic, self.on_image,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def report(self, level, state):
        header = self.last_header if self.last_header is not None else Header()
        status = DiagnosticStatus(level=level, name='floor_observer/forward_path', message=state)
        self.status_pub.publish(DiagnosticArray(header=header, status=[status]))

    def fresh(self):
        stamp = self.last_header.stamp
        stamp_ns = stamp.sec * 10**9 + stamp.nanosec
        age = self.get_clock().now().nanoseconds - stamp_ns
        return stamp_ns > 0 and 0 <= age <= self.max_age_ns

    def check_camera(self):
        if self.last_header is None:
            self.report(DiagnosticStatus.STALE, 'waiting_for_camera')
        elif not self.fresh():
            self.report(DiagnosticStatus.STALE, 'stale_frame')

    def on_image(self, msg):
        self.last_header = msg.header
        frame = None
        if msg.data:
            try:
                frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            except cv2.error:
                pass
        if frame is None:
            self.report(DiagnosticStatus.ERROR, 'invalid_image')
            return
        polygon, contacts = locate(frame)
        if not self.fresh():
            self.report(DiagnosticStatus.STALE, 'stale_frame')
        elif any(hit for hit, _, _ in contacts):
            self.report(DiagnosticStatus.WARN, 'blocked')
        else:
            self.report(DiagnosticStatus.OK, 'clear')
        cv2.polylines(frame, [polygon], True, (255, 220, 0), 1)
        right_x, right_y = map(int, polygon[2])
        cv2.putText(frame, '~60 cm', (right_x, right_y-4), cv2.FONT_HERSHEY_SIMPLEX,
                    0.4, (255, 220, 0), 1, cv2.LINE_AA)
        for hit, point, (x, y, w, h) in contacts:
            color = (0, 0, 255) if hit else (0, 200, 255)
            cv2.rectangle(frame, (x, y), (x+w-1, y+h-1), color, 1)
            cv2.circle(frame, point, 4, color, -1)
        ok, data = cv2.imencode('.jpg', frame)
        if ok:
            overlay = CompressedImage(header=msg.header, format='jpeg', data=data.tobytes())
            self.pub.publish(overlay)


def main(args=None):
    """Run the floor observer."""
    rclpy.init(args=args)
    node = FloorObserver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
