# llama-server \
#   -m ~/llm/global_models/Qwen3-VL-8B-Instruct-GGUF/Qwen3VL-8B-Instruct-Q8_0.gguf \
#   --mmproj ~/llm/global_models/Qwen3-VL-8B-Instruct-GGUF/mmproj-Qwen3VL-8B-Instruct-Q8_0.gguf \
#   -ngl 99 \
#   -np 1 \
#   --load-mode none \
#   --image-min-tokens 1024
from openai import OpenAI
import base64
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import String, Float32, Float32MultiArray
import cv2
import numpy as np
import cv_bridge
import threading
import time
from functions.json_parse import extractJSON
import json
from jsonschema import validate

_bridge = cv_bridge.CvBridge()

with open('messages.txt', 'w') as f:
    pass

class VlmNode(Node):
    def __init__(self) -> None:
        super().__init__('vlm_node')

        self.declare_parameter('use_compressed', True)      # True если подписка на CompressedImage
        self.declare_parameter('image_topic', '/camera/image_raw/compressed')
        self.declare_parameter('goal', 'Leave the room through the doorway and go over to the Flux can.')
        
        p = self.get_parameter
        self.use_compressed  = bool(p('use_compressed').value)
        self.image_topic     = p('image_topic').value
        self.goal = p('goal').value
        self.directions = ['RIGHT', 'FRONT_RIGHT', 'FRONT', 'FRONT_LEFT', 'LEFT', 'BACK_LEFT', 'BACK', 'BACK_RIGHT']

        self.lock = threading.Lock()
        self._last_img = None
        self.caution = None
        self.lidar_sectors = []
        self.commands_topic = 'control_commands'
        self.responseSchema = {
            "type": "object",
            "properties": {
                "goal": { "type": "string" },
                "scene_description": { "type": "string" },
                "reasoning": { "type": "string" },
                "action": {
                    "type": "object",
                    "properties": {
                        "command": { "type": "string" },
                        "parameters": { "type": "number" },
                    },
                    "required": ["command", "parameters"],
                }
            },
            "required": ["goal", "scene_description", "reasoning", "action"],
        }

        self.file_path = "/home/delchik/robot_project/robot_pc/config/system_prompt.txt"
        with open(self.file_path, "r", encoding="utf-8") as file:
            self.system_prompt = file.read().strip()
        self.reset_context()
        self.max_history_turns = 1
        self.speed=1
        self.sector_degre=45

        self.get_logger().info(f"Loading vlm model...")
        self.client = OpenAI(base_url="http://localhost:9931/v1", api_key="required-but-ignored")

        if self.use_compressed:
            self.sub = self.create_subscription(CompressedImage, self.image_topic,
                                            self.on_image_compressed, qos_profile_sensor_data)
            self.get_logger().info(f"Subscribing (compressed): {self.image_topic}")
        else:
            self.sub = self.create_subscription(Image, self.image_topic,
                                            self.on_image_raw, qos_profile_sensor_data)
            self.get_logger().info(f"Subscribing (raw): {self.image_topic}")

        self.pub_commands = self.create_publisher(String, self.commands_topic, 10)
        self.speed_sub = self.create_subscription(Float32, '/speed', self.speed_callback, 10)
        self.sectors_sub = self.create_subscription(Float32MultiArray, '/lidar_sectors', self.lidar_callback, 10)

        
        # Запускаем фоновый поток-обработчик (Worker), который крутится независимо от ROS-таймеров
        self.worker_thread = threading.Thread(target=self.vlm_worker, daemon=True)
        self.worker_thread.start()

    def vlm_worker(self):
        self.get_logger().info("VLM Worker thread started.")
        
        while rclpy.ok():
            if (self.speed == 0):
                local_img = None
                
                # Безопасно забираем копию последнего кадра под блокировкой
                with self.lock:
                    if self._last_img is not None:
                        self.get_logger().info("Lock")
                        local_img = self._last_img.copy()
                
                # Если кадра ещё нет — ждем и пропускаем итерацию
                if local_img is None:
                    self.get_logger().info("Нет кадра")
                    time.sleep(0.1)
                    continue
                self.user_prompt = []
                try:
                    # Кодируем матрицу OpenCV (numpy array) в Base64 JPEG
                    base64_image = self.encode_cv_image_to_base64(local_img)
                    self.user_prompt.append(self.goal)
                    self.user_prompt.append('Lidar Obstacle Map:')
                    for idx, sector_value in enumerate(self.lidar_sectors): 
                        self.user_prompt.append(
                            f" - {self.directions[idx]}: {sector_value:.2f}m"
                        )
                    print(self.lidar_sectors)
                    if self.caution is not None:
                        self.user_prompt.append(self.caution)
                    self.caution = None
                    user_content = [
                        {
                            "type": "image_url",
                            "image_url": {
                                "url": f"data:image/jpeg;base64,{base64_image}"
                            }
                        },
                        {
                            "type": "text", 
                            "text": "\n".join(self.user_prompt)
                        }
                    ]
                    self.messages.append({"role": "user", "content": user_content})
                    self.get_logger().info("Отправляем запрос в локальный llama-server")
                    # Отправляем запрос в локальный llama-server
                    completion = self.client.chat.completions.create(
                        model="qwen3-vl-8b-instruct",
                        messages=self.messages,
                        # temperature=0.1,  # Для робототехники лучше ставить низкую температуру
                        # max_tokens=300
                    )
                    self.response = completion.choices[0].message.content
                    # print("ANSWER:")
                    # print(self.response)
                    
                except Exception as e:
                    self.get_logger().error(f"Ошибка в vlm_worker: {e}")
                    # Если произошла ошибка запроса, откатываем последнее сообщение пользователя,
                    # чтобы структура диалога (user -> assistant) не нарушилась
                    if len(self.messages) > 1 and self.messages[-1]["role"] == "user":
                        self.messages.pop()
                        
                try:
                    extracted = extractJSON(self.response)
                    action_obj = json.loads(extracted)
                except Exception as e:
                    self.get_logger().error("Failed to extract/parse JSON from response")
                    continue

                # Validate against schema
                try:
                    validate(action_obj, self.responseSchema)
                except Exception as e:
                    self.get_logger().error("Schema validation failed")
                    continue

                self.messages.append({"role": "assistant", "content": extracted})
                max_allowed_length = 1 + (self.max_history_turns * 2)
                while len(self.messages) > max_allowed_length:
                    # Удаляем самую старую пару (индексы 1 и 2), сохраняя system prompt на индексе 0
                    self.messages.pop(1)
                    self.messages.pop(1)
                
                
                #print(self.messages)
                #print(extracted)
                print(str(self.messages[-1]['content']))
                with open('messages.txt', 'a', encoding='utf-8') as file:
                    file.write(str(self.messages[-2]['content'][-1]['text'])+'\n')
                    file.write(str(self.messages[-1]['content']))
                    file.write('\n------------------------------------------------------------\n')


                if (action_obj['action']['command']=='FRONT' and action_obj['action']['parameters']>=self.lidar_sectors[2]):
                    self.caution = f"The action: {action_obj['action']['command']} with parameter {action_obj['action']['parameters']} is considered dangerous as it may lead to a collision. Please provide a different action that is safe to execute or reduce the value of the parameter."
                else:
                    msg_text = action_obj['action']['command']+' '+str(action_obj['action']['parameters'])
                    ros_msg = String()
                    ros_msg.data = msg_text
                    self.pub_commands.publish(ros_msg)
                    if (action_obj['action']['command'] == 'COMPLETE'):
                        print('COMMAND IS COMPLETE')
                        self.goal = input("Enter new goal:")
                        continue
                # Небольшая пауза, чтобы не спамить запросами (настройте под свои задачи)
                time.sleep(2)

    # ---- Входные изображения (с потокобезопасной записью) ----
    def on_image_compressed(self, msg: CompressedImage):
        buff = np.frombuffer(msg.data, dtype=np.uint8)
        frame = cv2.imdecode(buff, cv2.IMREAD_COLOR)
        if frame is not None:
            with self.lock:
                self._last_img = frame

    def on_image_raw(self, msg: Image):
        self.get_logger().info("Получен сырой кадр!", throttle_duration_sec=2.0)
        try:
            cv_img = _bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            with self.lock:
                self._last_img = cv_img
        except Exception as e:
            self.get_logger().error(f"Ошибка CvBridge: {e}")

    def encode_cv_image_to_base64(self, cv_img):
        self.get_logger().info("Получен сжатый кадр!", throttle_duration_sec=2.0)
        """Кодирует матрицу изображения OpenCV напрямую в формат Base64."""
        _, buffer = cv2.imencode('.jpg', cv_img)
        return base64.b64encode(buffer).decode('utf-8')
    
    def speed_callback(self, msg: Float32):
        self.speed = msg.data

    def lidar_callback(self, msg: Float32MultiArray):
        self.lidar_sectors = msg.data

    def reset_context(self):
        self.user_prompt = list()
        self.messages = [
            {"role": "system", "content": self.system_prompt}
        ]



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