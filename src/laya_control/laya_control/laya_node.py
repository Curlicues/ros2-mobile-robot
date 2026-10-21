#!/home/delchik/robot_pc/.venv/bin/python
import rclpy
from rclpy.node import Node
import laya
from geometry_msgs.msg import Twist
from PIL import Image as Im
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage
import cv2
import numpy as np
import cv_bridge

_bridge = cv_bridge.CvBridge()

class LayaNode(Node):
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
        
        self.timer = self.create_timer(0.5, self.on_timer)
        
        self._last_img = None

        self.get_logger().info(f"Loading vlm model...")
        self.agent = laya.load_vlm("/home/delchik/llm/global_models/laya-vision")

    def on_timer(self):
        # if self._last_img is None:
        #     return
        img = self._last_img
        # img=Im.open("photo.jpg")
        result = self.agent.predict(
                {"image": img, "note": "You receive images from the forward-facing camera of an autonomous ground delivery robot."},
                {
                    "category": {
                        "type": "choice",
                        "instructions": "Is there any obstacle (e.g., human, wall, vehicle, debris) blocking the robot's immediate path within half meter that forces a slowdown or emergency stop?",
                        "criteria": ["collision_imminent", "path_clear", "potential_hazard_moving"]
                    }
                },
        )
        print(result)
        # self.get_logger().info(result)

    # ---- входные изображения ----
    def on_image_compressed(self, msg: CompressedImage):
        buff = np.frombuffer(msg.data, dtype=np.uint8)
        frame = cv2.imdecode(buff, cv2.IMREAD_COLOR)
        if frame is not None:
            self._last_img = frame

    def on_image_raw(self, msg: Image):
        self._last_img = _bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

def main(args=None):
    rclpy.init()
    node = LayaNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

# You receive images from the camera of an autonomous ground robot. Your task is to anticipate collisions with objects and slow down the movement to a minimum.
# {"image": img, "note": "You receive images from the camera of an autonomous ground robot."},
# {
#     "category": {
#         "type": "noul",
#         "instructions": "Is the robot at risk of a collision?"
#     }
# },