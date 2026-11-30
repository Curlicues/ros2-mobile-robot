import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray
import numpy as np
# Сюда в будущем добавите импорт лазерного сканера:
# from sensor_msgs.msg import LaserScan 

class SafetyHighLevelNode(Node):
    def __init__(self):
        super().__init__('safety_high_level_node')
        
        # Публикуем в топик безопасности с максимальным приоритетом
        self.safety_pub = self.create_publisher(Twist, 'cmd_vel_safety', 10)
        self.sectors_sub = self.create_subscription(Float32MultiArray, '/lidar_sectors', self.lidar_callback, 10)
        
        # Таймер для отправки команд торможения (например, 20 Гц / каждые 0.05 сек)
        self.timer = self.create_timer(0.05, self.safety_loop)
        
        # Переменная состояния (триггер опасности)
        self.collision_danger = False 

    def safety_loop(self):
        # ТОЧКА РАСШИРЕНИЯ: Здесь в будущем будет логика анализа Лидара/Камеры.
        # Например: if self.min_distance_to_wall < 0.3: self.collision_danger = True
        if self.lidar_sectors.any() < 0.15:
            self.collision_danger = True

        
        if self.collision_danger:
            stop_msg = Twist()
            stop_msg.linear.x = 0.0
            stop_msg.linear.y = 0.0
            stop_msg.angular.z = 0.0
            
            # twist_mux увидит сообщение в cmd_vel_safety и заблокирует джойстик!
            self.safety_pub.publish(stop_msg)
            self.get_logger().warn("ОБНАРУЖЕНА УГРОЗА! Робот заблокирован высокоуровневой системой.")
        else:
            # Если опасности нет — узел просто МОЛЧИТ. 
            # Благодаря этому twist_mux пропускает команды от джойстика/навигации.
            pass

    def lidar_callback(self, msg: Float32MultiArray):
        self.lidar_sectors = np.array(msg.data)

def main(args=None):
    rclpy.init(args=args)
    node = SafetyHighLevelNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
