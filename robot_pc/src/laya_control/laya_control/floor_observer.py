"""Visualize candidate floor contacts from a forward-facing camera."""
from math import isfinite
from time import monotonic_ns

import cv2
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Header


def contact_scale(points, shape):
    """Estimate a preview speed fraction from supported ground-contact pixels."""
    h, w = shape[:2]
    x, y = np.asarray(points, dtype=float).T * np.array([[319/(w-1)], [239/(h-1)]])
    # Reference tape centres, corrected for the slight camera roll (px at x=160).
    row = y - 0.023*(x-160)
    distance = np.interp(row, [120, 132, 140, 158], [60, 40, 30, 20])
    forward_scale = np.clip((distance-20)/40, 0, 1)
    # Extrapolate the full corridor beyond the image edges before removing
    # its 15 mm margins. The Nav2 footprint is 240 mm wide.
    left = 119*(154-y)/35
    right = 220 + 99*(y-121)/41
    margin = (right-left)*15/270
    core = (x >= left+margin) & (x <= right-margin)
    return float(np.min(np.where(core, forward_scale, np.maximum(0.5, forward_scale))))


def locate(frame, *, speed_scales=None, hit_contours=None):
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
        if hit and speed_scales is not None:
            speed_scales.append(contact_scale(inside, frame.shape))
        if hit and hit_contours is not None:
            hit_contours.append(contour)
        point = max(inside if hit else edge, key=lambda pt: pt[1])
        contacts.append((hit, point, (x, y, width, height)))
    return polygon, contacts


def draw_overlay(frame, polygon, contacts, scale):
    """Draw detections in camera pixels, retaining the original image detail."""
    thickness = max(1, round(scale))
    cyan = (255, 220, 0)
    outline = np.rint(polygon * scale).astype(np.int32)
    cv2.polylines(frame, [outline], True, cyan, thickness, cv2.LINE_AA)
    right_x, right_y = map(int, outline[2])
    cv2.putText(frame, '~60 cm', (right_x, right_y - round(4 * scale)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4 * scale, cyan, thickness, cv2.LINE_AA)
    for hit, (px, py), (x, y, w, h) in contacts:
        color = (0, 0, 255) if hit else (0, 200, 255)
        start = (round(x * scale), round(y * scale))
        end = (round((x + w) * scale) - 1, round((y + h) * scale) - 1)
        cv2.rectangle(frame, start, end, color, thickness, cv2.LINE_AA)
        cv2.circle(frame, (round(px * scale), round(py * scale)),
                   round(4 * scale), color, -1, cv2.LINE_AA)


class StopPreview:
    """Preview a forward stop immediately and release after three fresh clear frames."""

    def __init__(self):
        self.last_stamp = None
        self.clear_count = 0

    def update(self, state, stamp, max_gap):
        if state != 'clear':
            self.clear_count = 0
            self.last_stamp = stamp
            return 'stop' if state == 'blocked' else 'unknown'
        if self.last_stamp is not None:
            gap = stamp - self.last_stamp
            if gap < 0 or gap > max_gap:
                self.clear_count = 0
            if gap <= 0:
                return 'pass' if self.clear_count == 3 else 'hold'
        self.last_stamp = stamp
        self.clear_count = min(3, self.clear_count + 1)
        return 'pass' if self.clear_count == 3 else 'hold'


class FloorObserver(Node):
    """Publish a stamped diagnostic overlay without commanding the robot."""

    def __init__(self):
        super().__init__('floor_observer')
        topic = self.declare_parameter('image_topic', '/camera/image_raw/compressed').value
        max_age = self.declare_parameter('max_frame_age_s', 1.0).value
        if not isfinite(max_age) or max_age <= 0:
            raise ValueError('max_frame_age_s must be finite and positive')
        lead = self.declare_parameter('max_stamp_lead_s', 0.5).value
        if not isfinite(lead) or lead < 0:
            raise ValueError('max_stamp_lead_s must be finite and nonnegative')
        self.max_lead_ns = round(lead * 1e9)
        self.last_new_ns = None
        self.max_age_ns = round(max_age * 1e9)
        self.last_header = None
        self.frame_detection = None
        self.preview = StopPreview()
        self.status_pub = self.create_publisher(DiagnosticArray, '/laya/floor_status', 1)
        self.create_timer(0.25, self.check_camera, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.pub = self.create_publisher(CompressedImage, '/laya/floor_overlay', 1)
        self.create_subscription(CompressedImage, topic, self.on_image,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def report(self, level, state):
        header = self.last_header if self.last_header is not None else Header()
        stamp = header.stamp.sec * 10**9 + header.stamp.nanosec
        fields = []
        if self.last_header is not None:
            age = self.get_clock().now().nanoseconds - stamp
            if stamp > 0:
                fields.append(KeyValue(key='frame_age_ms', value=f'{age / 1e6:.1f}'))
            if self.frame_detection is not None:
                fields.append(KeyValue(key='frame_detection', value=self.frame_detection))
            if state in ('clear', 'blocked', 'stale_frame'):
                reason = None
                if stamp <= 0:
                    reason = 'missing_stamp'
                elif monotonic_ns() - self.last_new_ns > self.max_age_ns:
                    reason = 'stream_timeout'
                elif age < -self.max_lead_ns:
                    reason = 'future_stamp'
                elif age > self.max_age_ns:
                    reason = 'too_old'
                if reason:
                    level, state = DiagnosticStatus.STALE, 'stale_frame'
                    fields.append(KeyValue(key='time_issue', value=reason))
                elif state == 'stale_frame':
                    return  # Watchdog tick while the latest frame is still fresh.
        scale = self.speed_scale if state == 'blocked' else float(state == 'clear')
        decision = self.preview.update('clear' if scale > 0 else state, stamp, self.max_age_ns)
        if decision == 'pass' and scale < 1:
            decision = 'slow'
        if state in ('clear', 'blocked'):
            fields.append(KeyValue(key='speed_scale', value=f'{scale:.4f}'))
        status = DiagnosticStatus(level=level, name='floor_observer/forward_path', message=state,
                                  values=[KeyValue(key='stop_preview', value=decision), *fields])
        self.status_pub.publish(DiagnosticArray(header=header, status=[status]))

    def check_camera(self):
        state = 'waiting_for_camera' if self.last_header is None else 'stale_frame'
        self.report(DiagnosticStatus.STALE, state)

    def on_image(self, msg):
        if self.last_header is None or self.last_header.stamp != msg.header.stamp:
            self.last_new_ns = monotonic_ns()
        self.last_header = msg.header
        self.frame_detection = None
        frame = None
        if msg.data:
            try:
                frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            except cv2.error:
                pass
        if frame is None:
            self.report(DiagnosticStatus.ERROR, 'invalid_image')
            return
        # Keep the calibrated filter sizes for the Pi's full-resolution 4:3 stream.
        height, width = frame.shape[:2]
        analysis = frame
        if width > 320 and width * 3 == height * 4:
            analysis = cv2.resize(frame, (320, 240), interpolation=cv2.INTER_AREA)
        scales = []
        polygon, contacts = locate(analysis, speed_scales=scales)
        self.speed_scale = min(scales, default=1.0)
        blocked = any(hit for hit, _, _ in contacts)
        self.frame_detection = 'blocked' if blocked else 'clear'
        level = DiagnosticStatus.WARN if blocked else DiagnosticStatus.OK
        self.report(level, self.frame_detection)
        draw_overlay(frame, polygon, contacts, width / analysis.shape[1])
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
