# Robot Project

## Симуляция квартиры

Пакет `robot_sim` в workspace `robot_pc` запускает Gazebo, мост ROS, AMCL, Nav2 и поиск зелёного куба. Робот стартует в коридоре и едет в комнату через проём шириной 80 см. Две позы обзора направляют камеру к южной и восточной стенам. Поиск анализирует цвет и форму на свежем изображении после прибытия. При обнаружении он сохраняет JPEG с рамкой и выводит его путь.

Сборка и запуск из отдельного терминала с ROS 2 Jazzy

```bash
cd /home/delchik/robot_project_codex/robot_pc
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot_sim
source install/local_setup.bash
ros2 launch robot_sim sim.launch.py scenario:=found
```

| Вариант запуска | Ожидаемый результат |
|---|---|
| `scenario:=found` | `RESULT FOUND east_wall` и путь к кадру |
| `scenario:=empty` | `RESULT NOT_FOUND` после осмотра обеих точек |
| `scenario:=blocked` | Лидар обнаруживает закрытый вход. Планировщик сообщает об отсутствии пути, поиск возвращает `RESULT UNREACHABLE`. |

Каждый сценарий начинают с нового запуска. После результата Gazebo остаётся открыт для осмотра, Ctrl+C завершает launch. По умолчанию сервер работает без окна. Параметр `gui:=true` включает окно Gazebo, `search:=false` запускает стенд без задания. Зависимости пакета указаны в `robot_pc/src/robot_sim/package.xml`. В WSL для камеры и лидара нужен рабочий рендерер OGRE2, включая headless-режим.

**Геометрия.** Колея 187 мм, диаметр колёс 67 мм, оптический центр фронтальной камеры на высоте 50 мм. Для демонстрации приняты горизонтальное направление камеры, горизонтальный угол обзора 1,20 рад, сторона куба 50 мм и высота плинтуса 80 мм. Куб стоит на полу. Карта строится по геометрии стен тестового мира. Дверь и предмет исключены из статической карты. Лидар расположен на высоте 140 мм и видит закрытую дверь. Куб ниже плоскости сканирования, поэтому точки осмотра находятся на расстоянии от него.

**Подключение в симуляции.** Все узлы запускаются локально с симуляционным временем, в ROS-домене 71 по умолчанию и отдельном разделе Gazebo Transport. Аппаратные launch-файлы Pi для этого сценария не нужны. Чтобы смотреть данные из второго терминала на том же PC, подключите тот же overlay и задайте параметры связи.

```bash
export ROS_DOMAIN_ID=71 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>'
unset ROS_STATIC_PEERS
ros2 topic list --no-daemon
```

| Интерфейс | Содержание |
|---|---|
| `/cmd_vel` | Nav2 → мост → Gazebo DiffDrive, `geometry_msgs/Twist`, линейная скорость в м/с и угловая в рад/с в системе базы, reliable. |
| `/odom` | DiffDrive → ROS, `nav_msgs/Odometry`, 30 Гц, поза в `odom` и скорость базы, reliable. |
| `/ldlidar_node/scan` | Gazebo → ROS, `sensor_msgs/LaserScan`, дальности в метрах, `ldlidar_base`, 10 Гц, sensor-data QoS. |
| `/camera/image_raw` | Gazebo → ROS, `sensor_msgs/Image`, 640×480, `camera_optical_frame`, 10 Гц, sensor-data QoS. Поиск ждёт кадр как минимум через 0,3 с после прибытия и возрастом меньше 0,5 с по `/clock`. |

AMCL публикует `map → odom`, Gazebo DiffDrive через мост публикует `odom → base_link`. Два статических издателя задают `base_link → ldlidar_base` и `base_link → camera_optical_frame`. Источник времени — часы мира Gazebo. Для этой первой задачи распознавание выполняется локально средствами OpenCV.
