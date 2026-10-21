from openai import OpenAI
import base64
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from PIL import Image as Im
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage
import cv2
import numpy as np
import cv_bridge

_bridge = cv_bridge.CvBridge()

class VlmNode(Node):
    def __init__(self) -> None:
        super().__init__('laya_node')

        self.declare_parameter('use_compressed', False)      # True если подписка на CompressedImage
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_safety')
        
        p = self.get_parameter
        self.use_compressed  = bool(p('use_compressed').value)
        self.image_topic     = p('image_topic').value
        self.cmd_vel_topic   = p('cmd_vel_topic').value


        if self.use_compressed:
            self.sub = self.create_subscription(CompressedImage, self.image_topic,
                                            self.on_image_compressed, qos_profile_sensor_data)
            self.get_logger().info(f"Subscribing (compressed): {self.image_topic}")
        else:
            self.sub = self.create_subscription(Image, self.image_topic,
                                            self.on_image_raw, qos_profile_sensor_data)
            self.get_logger().info(f"Subscribing (raw): {self.image_topic}")

        self.pub_cmd = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        
        self.timer = self.create_timer(1, self.on_timer)
        
        self._last_img = None

        self.get_logger().info(f"Loading vlm model...")
        self.client = OpenAI(base_url="http://localhost:9931/v1", api_key="required-but-ignored")

    def on_timer(self):
        if self._last_img is None:
            return
        base64_image = self.encode_image(self._last_img)
        # img=Im.open("photo.jpg")
        completion = client.chat.completions.create(
            model="qwen3-vl-8b-instruct", # llama-server ignores this and uses the loaded model anyway
            messages=[
                    {
                        "role": "system",
                        "content": "Give a simple 1-2 words answer without explanations."
                    },
                    {
                    "role": "user", 
                    "content": [
                        {
                            "type": "image_url",
                            # Fix: Wrap the data URI string inside a dictionary with the 'url' key
                            "image_url": {
                                "url": f"data:image/jpeg;base64,{base64_image}"
                            }
                        },
                        {
                            "type": "text", 
                            "text": "What is this?"
                        },
                    ]
                }]
        )
        print(completion.choices[0].message.content)

    # ---- входные изображения ----
    def on_image_compressed(self, msg: CompressedImage):
        buff = np.frombuffer(msg.data, dtype=np.uint8)
        frame = cv2.imdecode(buff, cv2.IMREAD_COLOR)
        if frame is not None:
            self._last_img = frame

    def on_image_raw(self, msg: Image):
        self._last_img = _bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def encode_image(self, image_path):
        with open(image_path, "rb") as image_file:
            return base64.b64encode(image_file.read()).decode("utf-8")

def main(args=None):
    rclpy.init()
    node = VlmNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()