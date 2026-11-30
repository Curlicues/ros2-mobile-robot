import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray
import math
import numpy as np

class ScanValues(Node):
    def __init__(self):
        super().__init__('scan_values')
        # Публикуем в топик безопасности с максимальным приоритетом
        self.lidar_sub = self.create_subscription(LaserScan, '/ldlidar_node/scan', self.process_lidar, 10)
        self.sectors_pub = self.create_publisher(Float32MultiArray, '/lidar_sectors', 10)

    def process_lidar(self, msg: LaserScan):
        # 1. Инициализируем 12 пустых секторов (списков)
        self.num_sectors = 8
        self.sector_angle = 360 / self.num_sectors
        sectors = [[] for _ in range(self.num_sectors)]

        # 2. Проходим по каждому лучу лидара и определяем его физический угол
        for idx, r in enumerate(msg.ranges):
            # Вычисляем угол текущего луча в радианах
            angle_rad = msg.angle_min + idx * msg.angle_increment

            # Переводим в градусы и нормализуем в диапазон [0, 360)
            angle_deg = math.degrees(angle_rad) % 360
            #print('sector angle', self.sector_angle)
            # СМЕЩЕНИЕ НА 15 ГРАДУСОВ ДЛЯ ЦЕНТРИРОВАНИЯ
            # Благодаря этому луч 90° (Вперед) окажется ровно в центре 4-го сектора
            shifted_angle = (angle_deg + self.sector_angle/2) % 360
            #print('для центрирования', self.sector_angle/2)

            # Находим индекс сектора (каждый сектор по 30 градусов)
            sector_idx = int(shifted_angle // self.sector_angle)

            # Записываем значение расстояния в соответствующий сектор
            sectors[sector_idx].append(r)

        # 3. Считаем минимум для каждого сектора с защитой от пустых секторов и NaN
        min_each_sector = []
        for sector in sectors:
            if np.isnan(sector).all():
                min_each_sector.append(0.1)  # Объект вплотную (слепая зона), раз все лучи NaN
            else:
                min_each_sector.append(np.nanmin(sector))
        #print([len(sec) for sec in sectors])
        #print([f"{x:.2f}" for x in min_each_sector])
        ros_msg = Float32MultiArray()
        ros_msg.data = min_each_sector
        # print('----------------------------------')
        # for val in ros_msg.data[:-len(ros_msg.data)//2]:
        #     print(val)
        self.sectors_pub.publish(ros_msg)

def main(args=None):
    rclpy.init(args=args)
    node = ScanValues()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


# def lidar_callback(self, msg: LaserScan):
        
#     k, m = divmod(len(msg.ranges), self.num_sectors)
#     sectors = [msg.ranges[i * k + min(i, m) : (i + 1) * k + min(i + 1, m)] for i in range(self.num_sectors)]
#     min_each_sector = [np.nanmin(sector) for sector in sectors]
#     #print([len(sec) for sec in sectors])
#     print([f"{x:.2f}" for x in min_each_sector])