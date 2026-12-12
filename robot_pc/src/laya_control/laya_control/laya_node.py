"""Observe the floor in front of the robot using Laya Vision."""
from io import BytesIO
from pathlib import Path
from time import monotonic

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from PIL import Image as PILImage
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Header


QUESTION = {
    'path': {
        'type': 'choice',
        'instructions': 'Look at the floor immediately ahead in the width of the robot. '
                        'Is an object blocking forward travel? Ignore objects beside the path.',
        'criteria': {
            'blocked': 'An object such as a cable, slipper or box lies in the forward path.',
            'clear': 'The visible floor in the forward path is clear.',
            'uncertain': 'The path is hidden or the image is too ambiguous to tell.',
        },
    },
}


def classify(agent, msg):
    """Use RGB for either camera transport and preserve the source message."""
    if isinstance(msg, CompressedImage):
        with PILImage.open(BytesIO(bytes(msg.data))) as source:
            image = source.convert('RGB')
    elif msg.encoding in ('rgb8', 'bgr8', 'mono8'):
        mode, decoder = {'rgb8': ('RGB', 'RGB'), 'bgr8': ('RGB', 'BGR'),
                         'mono8': ('L', 'L')}[msg.encoding]
        image = PILImage.frombytes(mode, (msg.width, msg.height), bytes(msg.data),
                                   'raw', decoder, msg.step).convert('RGB')
    else:
        from cv_bridge import CvBridge
        image = PILImage.fromarray(CvBridge().imgmsg_to_cv2(msg, desired_encoding='rgb8'))

    result = agent.predict({'image': image, 'note': 'Forward camera 5 cm above the floor.'},
                           QUESTION)
    answer = result['answers']['path']
    choice = answer['choice']
    if choice not in QUESTION['path']['criteria']:
        raise ValueError(f'Unexpected Laya response: {choice!r}')
    probabilities = answer['probabilities']
    return choice, {f'p_{label}': probabilities[label] for label in QUESTION['path']['criteria']}


class LayaNode(Node):
    """Report observations and their source frames for inspection in Foxglove."""

    def __init__(self):
        super().__init__('laya_node')
        compressed = self.declare_parameter('use_compressed', True).value
        default_topic = '/camera/image_raw/compressed' if compressed else '/camera/image_raw'
        topic = self.declare_parameter('image_topic', default_topic).value
        checkpoint = Path(self.declare_parameter(
            'model_path', '~/llm/global_models/laya-vision').value).expanduser()
        if not checkpoint.is_dir():
            raise ValueError(f'Laya model_path directory does not exist: {checkpoint}')
        self.max_age = self.declare_parameter('max_frame_age_s', 1.0).value
        if not 0 < self.max_age < float('inf'):
            raise ValueError('max_frame_age_s must be finite and positive')

        import laya
        self.get_logger().info(f'Loading Laya from {checkpoint}')
        self.agent = laya.load_vlm(str(checkpoint))
        msg_type = CompressedImage if compressed else Image
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(msg_type, topic, self.on_image, qos)
        self.status_pub = self.create_publisher(DiagnosticArray, '/laya/observation', 1)
        self.image_pub = self.create_publisher(msg_type, '/laya/evaluated_image', 1)
        self.latest = None
        self.last_stamp = None
        # Keep receiving the latest frame even while inference occupies a timer tick.
        self.inference_group = MutuallyExclusiveCallbackGroup()
        self.create_timer(0.5, self.inspect_latest, callback_group=self.inference_group)
        self.get_logger().info(f'Laya ready, observing {topic}')

    def on_image(self, msg):
        self.latest = msg

    def report(self, header, level, decision, **metrics):
        status = DiagnosticStatus(level=level, name='laya/forward_path', message=decision)
        status.values = [KeyValue(key=k, value=str(v)) for k, v in metrics.items()]
        self.status_pub.publish(DiagnosticArray(header=header, status=[status]))

    def inspect_latest(self):
        msg = self.latest
        if msg is None:
            self.report(Header(), DiagnosticStatus.STALE, 'waiting_for_camera')
            return
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if not stamp or not 0 <= age <= self.max_age:
            self.report(msg.header, DiagnosticStatus.STALE, 'stale_frame',
                        frame_age_ms=round(age * 1000, 1))
            return
        if stamp == self.last_stamp:
            return
        self.last_stamp = stamp
        start = monotonic()
        try:
            choice, probabilities = classify(self.agent, msg)
        except Exception as exc:
            self.report(msg.header, DiagnosticStatus.ERROR, 'observation_error', detail=str(exc))
            self.get_logger().warning(f'Cannot evaluate camera frame: {exc}',
                                      throttle_duration_sec=5)
            return

        processing_ms = round((monotonic() - start) * 1000, 1)
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        level = DiagnosticStatus.OK if choice == 'clear' else DiagnosticStatus.WARN
        state = choice
        if not 0 <= age <= self.max_age:
            level, state = DiagnosticStatus.STALE, 'stale_result'
        self.image_pub.publish(msg)
        self.report(msg.header, level, state, model_choice=choice, processing_ms=processing_ms,
                    frame_age_ms=round(age * 1000, 1), **probabilities)


def main(args=None):
    """Run the PC observer."""
    rclpy.init(args=args)
    try:
        node = LayaNode()
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        try:
            executor.spin()
        finally:
            executor.shutdown()
            node.destroy_node()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
