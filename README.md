# Robot Project

## Nav2 и UART-драйвер

На PC соберите пакет `launchers` из workspace `robot_pc`. Для навигации по сохранённой карте второго этажа выполните в этом же терминале

```bash
cd /home/delchik/robot_project_codex/robot_pc
source /opt/ros/jazzy/setup.bash
colcon build --packages-select launchers
source install/local_setup.bash
ros2 launch launchers base_pc.launch.py slam_loc:=true
```

Этот запуск включает локализацию `slam_toolbox`, RViz и `nav2_bringup/navigation_launch.py` с `autostart:=true` и `use_sim_time:=false`. Без аргументов `base_pc` строит карту. Флаг `nav:=true` позволяет включить Nav2 при картографировании, а `slam_loc:=true nav:=false` запускает только локализацию и визуализацию. Для собственного YAML передайте `nav_params_file:=/путь/nav_param.yaml`. Для другого графа укажите `map_file:=/путь/имя` без расширения рядом с файлами `.posegraph` и `.data`.

На Pi требуются обновлённый `robot_driver` и базовый launch с лидаром из workspace `robot_pi`. В каждом терминале подключается overlay соответствующего устройства. Локализация или SLAM на PC публикует `map → odom`, драйвер на Pi — `odom → base_link` со временем получения телеметрии, а базовый launch Pi задаёт статическое `base_link → ldlidar_base`. Для сопоставления сканов и TF нужны согласованные часы PC и Pi.

Контроллер Nav2 выдаёт `/cmd_vel_nav`, сглаживатель — `/cmd_vel_smoothed`, а `collision_monitor` — `/cmd_vel`. Драйвер принимает `geometry_msgs/Twist` (reliable, глубина 10) в системе базы и отправляет ESP32 строку `SET_VELOCITY` с линейной скоростью в мм/с, угловой в рад/с и окончанием LF. В поставляемом YAML зона `FootprintApproach` выключена. Перед ходовым испытанием отдельно проверьте остановку привода при потере связи или свежих данных, независимую остановку и отклонение недопустимой команды.

На одной строке `POS … ENC … SPD …` драйвер выдаёт `/odom` (`nav_msgs/Odometry`, reliable, глубина 10) с позой в `odom` и скоростью в `base_link`. Продольная скорость — среднее двух колёс в м/с, угловая — разность правой и левой скоростей в м/с, делённая на колею 0,187 м. Для старой строки только с `POS` публикуются поза и TF, поля скорости остаются нулевыми. Отдельная строка `SPD` обновляет `/speed` (сумма в мм/с). Драйвер использует скорости из того же отчёта, что и поза.

## Симуляция квартиры

Робот стартует в коридоре между кухней и мастерской. Проём каждой двери имеет ширину 80 см. Диспетчер сопоставляет название комнаты с каталогом `robot_pc/src/robot_sim/config/rooms.yaml`. Для поездки Nav2 получает первую позу комнаты, для поиска — по очереди две позы обзора. После прибытия OpenCV проверяет свежий кадр и при обнаружении зелёного куба сохраняет JPEG с рамкой.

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

Параметр `scenario` задаёт обстановку при запуске. Куб находится в мастерской в варианте `found`, а `blocked` закрывает дверь мастерской. Параметр `mission` выбирает стартовое задание:

- `workshop` (по умолчанию) ищет куб в мастерской.
- `two_rooms` выполняет «Поезжай на кухню и найди зелёный куб», затем «Теперь проверь мастерскую». В мире `found` ожидаются `NOT_FOUND kitchen` и `FOUND east_wall workshop`. Вторая поездка начинается на кухне.
- `interactive` ждёт текстовую команду. После завершения автоматических заданий диспетчер тоже принимает команды в том же мире.

Запуск демонстрации

```bash
ros2 launch robot_sim sim.launch.py mission:=two_rooms scenario:=found gui:=true
```

По умолчанию включён разбор известных фраз (`interpreter:=phrases`). Поддерживаются «поезжай в мастерскую», «найди зелёный куб на кухне», «поезжай на кухню и найди зелёный куб» и продолжение поиска «теперь проверь мастерскую». Для свободных формулировок запустите `mission:=interactive interpreter:=llm` с работающим OpenAI-совместимым сервером. Параметры `model_url` и `model_name` по умолчанию равны `http://localhost:9931/v1` и `qwen3-vl-8b-instruct`. Серверу передаются фраза, названия комнат и вид предыдущего задания. Диспетчер принимает только известные ключи комнаты и действия. При ошибке соединения он сообщает `MODEL_ERROR` и ждёт следующую команду. Координаты берутся из каталога.

После результата Gazebo остаётся открыт для осмотра, Ctrl+C завершает launch. По умолчанию сервер работает без окна. Параметр `gui:=true` включает окно Gazebo, `search:=false` запускает стенд без задания. Зависимости пакета указаны в `robot_pc/src/robot_sim/package.xml`. В WSL для камеры и лидара нужен рабочий рендерер OGRE2, включая headless-режим.

**Геометрия.** Колея 187 мм, диаметр колёс 67 мм, оптический центр фронтальной камеры на высоте 50 мм. Для демонстрации приняты горизонтальное направление камеры, горизонтальный угол обзора 1,20 рад, сторона куба 50 мм и высота плинтуса 80 мм. Куб стоит на полу. Карта строится по геометрии стен тестового мира. Дверь и предмет исключены из статической карты. Лидар расположен на высоте 140 мм и видит закрытую дверь. Куб ниже плоскости сканирования, поэтому точки осмотра находятся на расстоянии от него.

**Подключение в симуляции.** Все узлы запускаются локально с симуляционным временем, в ROS-домене 71 по умолчанию и отдельном разделе Gazebo Transport. Аппаратные launch-файлы Pi для этого сценария не нужны. Чтобы смотреть данные из второго терминала на том же PC, подключите тот же overlay и задайте параметры связи.

```bash
export ROS_DOMAIN_ID=71 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>'
unset ROS_STATIC_PEERS
ros2 topic list --no-daemon
```

В этом же терминале можно отправлять задания. Дождитесь сообщения о готовности диспетчера или результата предыдущего задания в окне запуска.

```bash
ros2 topic pub --once /mission/command std_msgs/msg/String "{data: 'Найди зелёный куб на кухне'}"
# После NOT_FOUND kitchen
ros2 topic pub --once /mission/command std_msgs/msg/String "{data: 'Теперь проверь мастерскую'}"
```

| Интерфейс | Содержание |
|---|---|
| `/mission/command` | ROS-клиент → диспетчер, `std_msgs/String`, русская команда, reliable/volatile, глубина 10. Пока выполняется задание, новая команда получает `BUSY`. |
| `/mission/result` | Диспетчер → ROS-клиент, `std_msgs/String`, текстовый статус, reliable/volatile, глубина 10. Результат также виден в журнале launch. `CLARIFY` запрашивает уточнение до отправки цели в Nav2. |
| `/cmd_vel` | Nav2 → мост → Gazebo DiffDrive, `geometry_msgs/Twist`, линейная скорость в м/с и угловая в рад/с в системе базы, reliable. |
| `/odom` | DiffDrive → ROS, `nav_msgs/Odometry`, 30 Гц, поза в `odom` и скорость базы, reliable. |
| `/ldlidar_node/scan` | Gazebo → ROS, `sensor_msgs/LaserScan`, дальности в метрах, `ldlidar_base`, 10 Гц, sensor-data QoS. |
| `/camera/image_raw` | Gazebo → ROS, `sensor_msgs/Image`, 640×480, `camera_optical_frame`, 10 Гц, sensor-data QoS. Поиск ждёт кадр как минимум через 0,3 с после прибытия и возрастом меньше 0,5 с по `/clock`. |

AMCL публикует `map → odom`, Gazebo DiffDrive через мост публикует `odom → base_link`. Два статических издателя задают `base_link → ldlidar_base` и `base_link → camera_optical_frame`. Источник времени — часы мира Gazebo. Для этой первой задачи распознавание выполняется локально средствами OpenCV.
