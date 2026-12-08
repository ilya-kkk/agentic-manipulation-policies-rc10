# RC10 — ROS 2, MoveIt 2 и Gazebo

Симуляционная инфраструктура манипулятора RoboPro RC10: один и тот же интерфейс `FollowJointTrajectory` в mock-железе и в Gazebo Harmonic. Агент Apple AMP ходит в эту симуляцию через `amp_ros_bridge`. Физический робот не подключён.

## Стек

- Ubuntu 24.04, ROS 2 Jazzy, MoveIt 2, Gazebo Harmonic
- `ros2_control` и `gz_ros2_control`
- Docker Compose, программный рендеринг Mesa (`LIBGL_ALWAYS_SOFTWARE=1`), дискретная видеокарта не нужна

## Пакеты

| Пакет | Назначение |
| --- | --- |
| `rc10_description` | Xacro, STL, захват, кадры `flange` / `tool0` / `tcp` |
| `rc10_moveit_config` | SRDF, KDL, OMPL RRTConnect, Pilz PTP/LIN, лимиты, RViz |
| `rc10_simulation` | Мир `workcell`: стол, кубики, контейнер, стойка, камера |
| `rc10_perception` | Мост камеры и облако точек в оптических осях |
| `rc10_bringup` | Единый launch, режимы `mock` и `sim` |
| `rc10_examples` | Клиент `RC10` и демонстрация pick-and-place |
| `rc10_tests` | Проверка модели и приёмочные сценарии |
| `amp_ros_bridge` | HTTP-сервер SDK Apple AMP поверх MoveIt и камер |

## Сборка и запуск

Из корня репозитория, с доступом к X11, если нужен GUI:

```bash
docker compose build
xhost +local:docker
RC10_MODE=mock RC10_GUI=true docker compose up
```

Симуляция:

```bash
RC10_MODE=sim RC10_GUI=true docker compose up
```

Без окон, для автоматических тестов:

```bash
docker compose run --rm -e RC10_MODE=sim -e RC10_GUI=false rc10 \
  bash -lc 'source /opt/ros/jazzy/setup.bash && source install/setup.bash && python3 -u src/rc10_tests/scripts/suite.py'
```

`suite.py` поднимает mock и sim в отдельном `ROS_DOMAIN_ID` и `GZ_PARTITION`, затем гоняет кадры, кинематику, движение, камеру, перенос трёх кубиков и обход препятствия, видимого только камере.

Эквивалент без Docker, если Jazzy уже установлен:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch rc10_bringup bringup.launch.py mode:=mock gui:=true
ros2 launch rc10_bringup bringup.launch.py mode:=sim gui:=true
```

## Что открывается

`gui:=true` поднимает RViz с моделью робота, TF, MotionPlanning, интерактивным маркером TCP и сценой. В режиме `sim` дополнительно открывается окно Gazebo Harmonic. Робот в RViz читает те же `/joint_states`, что и контроллер в Gazebo.

В панели MotionPlanning:

1. Planning Group: `arm`.
2. Потяните интерактивный маркер на TCP.
3. Нажмите Plan, затем Execute. Либо Plan & Execute.
4. Именованные позы в SRDF: `home` и `ready`.
5. Чтобы увидеть отказ, поставьте цель в самопересечение. Планировщик должен вернуть ошибку, а не путь сквозь робота.

Облако точек и RGB-D стационарной камеры в том же RViz: дисплеи `Image` и `PointCloud2` смотрят на `/camera/color/image_raw`, `/camera/depth/image_raw` и `/camera/points`. Кадры: `camera_link` и `camera_optical_frame`.

Ещё две камеры едут вместе с роботом. Голубая `wrist_camera` стоит на фланце и смотрит вдоль инструмента. Основание развёрнуто на 180° вокруг вертикали, так что к столу обращена другая сторона `base_link`. Оранжевая `j1_camera` стоит на оси первого сустава на высоте 0,61 м, тоже развёрнута на 180° и смотрит на стол примерно на 20° вниз. Она поворачивается вместе с первым суставом. Все три камеры работают как RealSense D435: 1280×720 и горизонтальный угол 87°. Картинки руки: `/wrist_camera/color/image_raw` и `/j1_camera/color/image_raw`. В RViz это дисплеи Wrist RGB и J1 RGB.

## Демонстрация захвата

Во втором терминале того же контейнера, пока запущен `mode:=sim`:

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run rc10_examples pick_place.py --record
```

Скрипт трижды поднимает кубики `cube_red`, `cube_green` и `cube_blue` из разных точек стола, переносит их к контейнеру и отпускает. Удержание регистрируется как `AttachedCollisionObject`, телепортации нет. Видео пишется из топика камеры в `artifacts/pick-place.mp4`.

Один кубик:

```bash
ros2 run rc10_examples pick_place.py --cube cube_red
```

## Клиент для следующего этапа

`rc10_examples.client.RC10` разделяет план и исполнение. Повторно исполнить уже использованный, просроченный или устаревший план нельзя: смена сцены или стартового состояния отклоняется.

- `get_robot_state()`, `get_tcp_pose()`
- `get_rgb()`, `get_depth()`, `get_pointcloud()`
- `plan_pose()`, `plan_joints()`, `execute_plan()`, `cancel()`
- `check_collision()`
- `open_gripper()`, `close_gripper()`

Интерфейс исполнения руки: `/arm_controller/follow_joint_trajectory`. Захват: `/gripper_controller/follow_joint_trajectory`.

## Проверки

```bash
ros2 run rc10_tests model.py
ros2 run rc10_tests frames.py --mode mock
ros2 run rc10_tests acceptance.py --mode mock
ros2 run rc10_tests frames.py --mode sim
ros2 run rc10_tests acceptance.py --mode sim
ros2 run rc10_tests perception.py
ros2 run rc10_tests obstacle.py
```

`acceptance.py` пишет JSON и графики суставов в `artifacts/`. Полный прогон — `suite.py`. Разбор критериев: `VERIFICATION.md`.

Остановка текущей операции — `POST /api/stop`. Остановка всего эпизода с пульта — `POST /_episode/cancel`. Проверки этого поведения: `make test-unit` и `make test-stop`.

## Агент Apple AMP

Агент не говорит с контроллерами, топиками управления и Gazebo. Он пишет Python в песочнице Apple AMP (`amp1_basic`, commit `d887c5f2accb258a633cd6d3db308adc677a7a27`). Этот Python видит только локальный шлюз, а шлюз проксирует вызовы в мост. Мост принимает несколько TCP-waypoint, хранит несколько preview и исполняет тот план, чей id передал SDK. Подробности и отличия от min-jerk Apple — в `ARCHITECTURE.md`.

Ключ OpenRouter кладётся в файл, который не коммитится:

```bash
mkdir -p .secrets && chmod 700 .secrets
install -m 600 /path/to/openrouter_api_key .secrets/openrouter_api_key
```

Модель выбирается переменной `AMP_MODEL`. По умолчанию `gemini-4-argon`. Две верхние цифры — Figure 5A статьи Apple (базовый harness, более сильный reasoning): Gemini 4 Argon 85,6% и Claude Opus 5.5 82,8%. Третья, `qwen3.8-flash`, — дешёвая зрячая модель той же линейки, что Qwen3.8-Flash-Next (64,9%, лучший открытый результат в той же таблице).

```bash
AMP_MODEL=gemini-4-argon docker compose exec amp-agent python -m rc10_amp --task "..."
AMP_MODEL=opus-5.5 docker compose exec amp-agent python -m rc10_amp --task "..."
AMP_MODEL=qwen3.8-flash docker compose exec amp-agent python -m rc10_amp --task "..."
```

Одна команда для технической проверки перед кнопкой Run в Web UI:

```bash
bash scripts/technical-preflight.sh
```

Она использует только Compose project `rc10_amp` и отказывает, если уже запущен
другой RC10. Если headless Gazebo этого project уже работает, команда оставляет
его и перечитывает bridge и agent из текущего checkout. Если симуляция не
запущена, команда поднимает один экземпляр. Проверка выполняет живой SDK в Apple
sandbox, ROS-камеры/TF/JointState, изоляцию sandbox, collision, физический
перенос кубика и сброс сцены. Результат и причины отказов записываются в
`artifacts/amp-fidelity/preflight.json` и соседние логи. Симуляция и dashboard
остаются запущенными; Web UI — <http://127.0.0.1:8080/>. Отказ Run показывает
имя проваленной проверки и причину из этого файла. Проверка не делает платных
LLM-запросов.

Пока контейнер `amp-agent` не собран, мост можно поднять внутри уже работающего контейнера симуляции:

```bash
docker exec -d rc10_amp-rc10-1 bash -c 'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && PYTHONPATH=/ws/src/amp_ros_bridge:$PYTHONPATH python3 -u -m amp_ros_bridge.server'
```

Проверка без LLM: `python3 tests/run_tests.py` при доступном `http://127.0.0.1:8710/health`.

Во время задачи в терминале печатаются инструкция, строки `agent.log` и события трассировки. Кадры трёх камер, которые мост отдал в последней проверке, лежат в `artifacts/bridge/`. Эпизод агента пишется в `artifacts/episodes/<время>/`.

Остановить задачу: `docker compose exec amp-agent pkill -f amp.agents.run` или Ctrl-C в том `exec`. Остановить движение: запрос `POST /s/rc10/api/stop` на мосту. Сменить раскладку предметов можно, перезапустив симуляцию (`docker compose restart rc10`); агент читает только камеры, не позы Gazebo.

## Допущения

- Оси, нули и STL взяты из CAD-модели. В исходном URDF у всех звеньев была масса 156,56 кг, а у суставов скорость 15707 рад/с. Массы и инерции заменены на явно оценочные значения для симуляции. Предел скорости каждого сустава — 0,65 рад/с: в открытых карточках RC10 указана скорость TCP, а не скорость осей.
- Инструмент по умолчанию — DH Robotics PGC-140-50: один ведущий сустав `pgc_finger` и mimic `pgc_finger_mimic`, ход стороны 25 мм, зазор губок около 1.7–51.7 мм. TCP стоит в центре контактных площадок, `0 0 0.1235` в `tool0`. Прежний захват остаётся `urdf/tools/primitive_gripper.xacro` и выбирается аргументом запуска `tool:=primitive` вместе с `tcp_xyz:=0 0 0.095`. Масса корпуса взята из объёма STL при плотности алюминия, а не из 372 г в исходном URDF.
- Камера и физика считаются на CPU. Если окно Gazebo или картинка камеры пустые, это ограничение программного рендеринга, а не отсутствие модели.
- Удержание кубика идёт через контакт губок PGC. Коэффициент трения в Gazebo равен 1.0. Это не лабораторный замер резиновой накладки: в сетке производителя сменные накладки отдельно не выделены. Кубик может лечь в контейнер с небольшим смещением.
