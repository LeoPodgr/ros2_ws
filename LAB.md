# Wild Thumper Heavy + Puma560

Шестиколёсная платформа с манипулятором в Gazebo Harmonic. Для работы нужны Docker Desktop с WSL2 и интеграцией Ubuntu, рабочий WSLg и Git. Команды выполняются из корня проекта. Открывать проект удобнее в файловой системе Linux. Запуск рассчитан только на симулятор.

## Первичная сборка

Клонируйте этот репозиторий с подмодулями или выполните в существующем клоне следующие команды в WSL. Для Docker нужны файлы Dockerfile и compose.yaml из этого проекта. В сервисе lab должны быть GZ_IP=127.0.0.1 и GZ_PARTITION=ros2_lab. Сборка — Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic, мост ros-humble-ros-gzharmonic.

```bash
git submodule update --init --recursive
export USER_ID="$(id -u)" GROUP_ID="$(id -g)"
docker compose up -d --build lab
docker compose exec lab bash
```

В контейнере, из корня рабочего пространства:

```bash
source /opt/ros/humble/setup.bash
export GZ_VERSION=harmonic
cmake -S 3rdparty/ardupilot_gazebo -B 3rdparty/ardupilot_gazebo/build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build 3rdparty/ardupilot_gazebo/build -j 4
(cd 3rdparty/ardupilot && ./waf configure --board sitl && ./waf rover -j4)
colcon build
source install/setup.bash
python3 lab-start.py
```

Для повторного запуска после сборки достаточно выполнить в WSL:

```bash
docker compose up -d lab
docker compose exec lab python3 lab-start.py
```

Скрипт вызывает heavy-start.sh → heavy.launch.py, ждёт появления модели и UDP 9002, затем запускает sitl-start.sh в текущем терминале. Дождитесь heartbeat и готовности Rover. Файл log/heavy-launch.log содержит вывод Gazebo и ROS. При диагностике можно запустить bash heavy-start.sh и bash sitl-start.sh в двух отдельных терминалах контейнера вместо общего запуска. Не запускайте две копии. Параметр rviz:=false отключает RViz.

## Устройство и проверка

- Корпус, площадка, колёса и IMU весят в сумме 60 кг. Рука весит 18,5 кг. Геометрия шасси изменена, подвеска упрощена до жёстких осей. Инерция приближена однородными телами.
- В src/basic_robot/models/heavy/model.sdf fixed joint puma_mount соединяет top_chassis_link с link1. Площадка толщиной 20 мм расположена на 110 мм выше base_link, крепление на 10 мм выше центра площадки. Виртуальные поступательные оси отдельной Puma исключены. build-heavy.py заново создаёт SDF и display.urdf при изменении геометрии.
- Wild Thumper получает команды MAVProxy через SITL Rover, JSON и ArduPilotPlugin. Сохранены wildthumper.parm и каналы 0/2. IMU находится в imu_link. Модель называется wildthumper.
- Для j1…j6 предусмотрены отдельные JointPositionController с ограничением скорости. Темы /arm/j1/cmd_pos … /arm/j6/cmd_pos принимают std_msgs/msg/Float64 в радианах через ros_gz_bridge. Приводы идеализированы. Модель не подтверждает грузоподъёмность реальных двигателей. Самоколлизии отключены, зазоры проверяются визуально.
- Gazebo передаёт /clock и /joint_states через мост. robot_state_publisher публикует TF. В RViz выбран base_link, поэтому движение относительно земли смотрите в Gazebo. В RViz проверяйте звенья руки относительно шасси.

Из второго терминала WSL откройте docker compose exec lab bash. В контейнере при неподвижной базе и нулевых углах выполните:

```bash
source install/setup.bash
python3 arm-test.py
python3 check-mount.py
ros2 topic echo /joint_states --once
ros2 run tf2_ros tf2_echo base_link link7
```

Прервите tf2_echo сочетанием Ctrl+C. Проверьте все шесть осей, расстояния 110 / 10 / 120 мм и изменение TF при движении руки. Для отдельной команды и возврата:

```bash
ros2 topic pub --once /arm/j1/cmd_pos std_msgs/msg/Float64 '{data: 0.3}'
ros2 topic pub --once /arm/j1/cmd_pos std_msgs/msg/Float64 '{data: 0.0}'
```

## Демонстрация по точке на карте

При раздельном запуске откройте из корня проекта в WSL три терминала. Контейнер lab должен работать. Если уже запущен lab-start.py, первые два шага пропустите.

1. В первом терминале выполните `docker compose exec lab bash heavy-start.sh`. Дождитесь появления модели.
2. Во втором выполните `docker compose exec lab bash sitl-start.sh`. Оставьте базу неподвижной до завершения инициализации EKF и GPS. Если карта не открылась, в MAVProxy выполните `module load map`.
3. В третьем выполните следующую команду. Одновременно не запускайте arm-test.py или другие программы управления суставами.

```bash
docker compose exec lab bash -c 'source install/setup.bash && python3 auto-arm.py'
```

Дождитесь сообщения о получении одометрии. Скрипт открывает мост Gazebo → ROS 2 для /model/wildthumper/odometry (nav_msgs/msg/Odometry). При скорости выше 0,08 м/с в течение 0,25 с начинается цикл шести суставов с периодом 6 с. При скорости ниже 0,035 м/с в течение 0,55 с рука возвращается к нулевой позе. Учитывается поступательная скорость, поэтому разворот на месте не обязан запускать цикл.

4. В MAVProxy по очереди введите `mode GUIDED` и `arm throttle`. Проверьте успешное армирование. В случае PreArm устраните причину и повторите проверку.
5. В окне Map нажмите правой кнопкой на точке примерно в 10–15 м от значка Rover. Выберите Fly To и введите 0, если появится запрос высоты. Выбирайте свободный путь в пределах тестового полигона. Карта отображает GPS-позицию SITL, объекты Gazebo на неё не нанесены.
6. Покажите движение шасси в Gazebo, изменение положения руки в Gazebo и RViz, остановку базы и возврат руки. Новая цель запускает следующий цикл при возобновлении движения.
7. Для досрочной остановки введите `mode HOLD`. После остановки выполните `disarm`. Скрипт руки не управляет базой. Завершите скрипт руки, SITL и симуляцию через Ctrl+C. При необходимости остановите контейнер командой `docker compose stop lab` в WSL.

## Если что-то не запустилось

В WSL проверьте docker compose exec lab tail -n 60 log/heavy-launch.log. При отсутствии JSON проверьте, что симуляция запущена, модель видна в gz model --list и загружен ArduPilotPlugin. При ошибке UDP 9002 остановите старый экземпляр. Если RViz не отображает руку, проверьте /joint_states, TF и наличие семи STL в src/basic_robot/meshes.
