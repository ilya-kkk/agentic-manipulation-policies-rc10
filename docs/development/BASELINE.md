# Baseline — 2026-12-07

Этот документ общий. Агенты не повторяют полный аудит репозитория. Факты ниже сняты с рабочей копии до создания feature-веток.

## Git

| Поле | Значение |
| --- | --- |
| Репозиторий | https://github.com/ilya-kkk/agentic-manipulation-policies-rc10 |
| Apple AMP | https://github.com/apple-aiml-research/ml-amp |
| Рабочая копия интегратора | `/home/user/Documents/ChatGPT/rc10_amp` |
| Ветка рабочей копии | `main` |
| HEAD на момент baseline | `0b401a7df28310932c206e58ccd739a9232c6731` |
| `origin/main` | `549495298e08e1d325c761af9a03161d5b13d0d3` |
| Состояние относительно origin | `main` ahead 1, push не делался |
| Незакоммиченные изменения | нет (`git status` чистый) |
| Apple pin | `d887c5f2accb258a633cd6d3db308adc677a7a27` |
| Apple commit в git этого репозитория | отсутствует. Исходники Apple лежат в образе `amp-agent` в `/opt/ml-amp`, `git rev-parse HEAD` там равен pin |
| Интеграционная ветка | `integration/amp-next`, создана от HEAD, не слита в `main` |

Коммит поверх ранее проверенного `5494952`:

`0b401a7` — Separate an agent stop from cancelling the episode, and require the arm to be still before calling the stop successful.

Его нужно сохранить. Он уже вводит `EpisodeManager`, разделяет `POST /api/stop` и `POST /_episode/cancel`, отказывает движениям меньше 2 мм / 0.02 рад через `below_resolution` и требует неподвижности руки перед успешным stop.

## Хост

- Linux thinkpad, Ubuntu 24.04, kernel `7.0.0-42-generic`, x86_64, 16 CPU.
- RAM 30 GiB, на момент снимка available около 9.9 GiB, swap занят около 3.7 GiB.
- Диск `/` 370G, занято 78%, свободно около 80G.
- Docker 29.2.1, Compose v5.0.2.
- На хосте установлен ROS 2 Jazzy (`/opt/ros/jazzy`). Python хоста 3.12.3. Образ агента использует Python 3.11 из deadsnakes, потому что AMP требует `>=3.11,<3.12`.
- В контейнере симуляции: `ros-jazzy-moveit-core 2.12.4`, `ros-jazzy-ros2-control 4.42.2`, `ros-jazzy-ros2-controllers 4.36.0`, `ros-jazzy-gz-ros2-control 1.2.20`, `ros-jazzy-gz-sim-vendor 0.0.9`.

Уже запущенный Compose-проект `rc10_amp` не останавливать и не пересоздавать:

| Контейнер | Образ | Состояние на снимке |
| --- | --- | --- |
| `rc10_amp-rc10-1` | `rc10_amp-rc10` | Up ~7 h, unhealthy |
| `rc10_amp-amp-bridge-1` | `rc10_amp-rc10` | Up, healthy |
| `rc10_amp-amp-agent-1` | `rc10_amp-amp-agent` | Up |
| `rc10_amp-amp-dashboard-1` | `rc10_amp-amp-dashboard` | Up |
| `windows` | `dockurr/windows` | чужой контейнер, не трогать |

Симуляция смонтировала `/home/user/Documents/ChatGPT/rc10_amp` в `/ws`. Worktree агентов лежат отдельно и этот mount не меняют. `ROS_DOMAIN_ID=87`, `GZ_PARTITION=rc10`.

## Compose

Профилей `profiles:` в `compose.yaml` нет. Сервисы: `rc10`, `amp-bridge`, `amp-agent`, `amp-dashboard`, `tests`.

`amp-agent` сейчас требует `cap_add: SYS_ADMIN, NET_ADMIN`, `apparmor:unconfined`, `seccomp:unconfined`, `network_mode: service:rc10`, `AMP_SANDBOX_UID=off`. Это не считается полной изоляцией. Хостовые sysctl и AppArmor без явного согласования не менять.

## Что уже есть в коде

Сохранять, не переписывать без измеренного дефекта:

- URDF/Xacro RC10, ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2, ros2_control.
- Параллельный двухпальцевый захват. Три RGB-D камеры: `wrist`, `j1_mount`, `scene`.
- Оригинальный цикл `amp.agents.run`, harness `amp1_basic`, persistent sandbox, OpenRouter gateway.
- Мост `amp_ros_bridge`, клиент `rc10_examples.client.RC10`.
- Cartesian min-jerk, multi-waypoint phases, `PlanRegistry` с несколькими preview, TTL, запрет повторного `CONSUMED`.
- `validate_path` копирует `RobotState` и траекторию перед проверкой и не должен мутировать вход.
- Closed paths и фазы со своим стартовым состоянием (коммиты `a2a86fb`, `386b02d`).
- Web UI, 3D-сцена, изменяемые панели камер, Live Agent Activity, история, ROS bag/MCAP, replay, экспорт логов.
- `EpisodeManager` в `src/amp_ros_bridge/amp_ros_bridge/episode.py`.
- Goal states в `client.execute_plan`: `PENDING_GOAL` выставляется до `send_goal_async`, future хранится в `pending_future`, поздний handle отменяется, если cancel уже запрошен. Отдельного delayed action server для этой гонки не было.
- `artifacts/gate-02/result.json`: PASS для stale gripper preview, below 2 mm refusal, stop после 15.3 мм, stop между фазами (один arm goal), dashboard cancel, agent stop с продолжением эпизода. NOT TESTED: delayed goal handle, stop во время preview, stop во время gripper, stop во время home, controller unavailable на живом контроллере, часть гонок.

## Чего нет

Не объявлять это реализованным:

- `amp_ros_bridge/motion.py`, `sensors.py`, `apple_perception/`, `planning_scene.py`, `gripper.py`, `collision.py`.
- Пакет `rc10_evals/`, каталог `tests/evaluation/`.
- `agent/rc10_amp/providers/`, `agent/rc10_amp/security/`, каталог `security/`.
- Оригинальный Apple perception pipeline как рабочий путь RC10. Объекты по-прежнему из depth clustering в `perception.py`.
- `check(held=...)` и `check(ignore=...)`: сейчас отказ, гипотетическая сцена не построена.
- Независимый evaluator, scene reset, batch runner. Старые сессии остаются `not_evaluated`.
- Подтверждение удержания подъёмом. Публичное состояние захвата не становится подтверждённым только из-за закрытия пальцев.
- Измеренный лаг wrist/j1 камер. Octomap как проверенный collision backend.
- Пониженные привилегии sandbox. Платные прогоны моделей в этой фазе запрещены.

## Тесты, которые уже есть

- `make test-unit`: `tests/test_plans.py`, `tests/test_episode.py`, `tests/test_perception.py`.
- `make test-sdk`: `tests/test_sdk_patch.py` внутри `amp-agent`.
- `make test-motion`: `tests/motion_closed.py` внутри `amp-bridge`.
- `make test-stop`: `tests/motion_stop.py`, `tests/gate2_live.py`.
- Контракт SDK: `tests/amp_contract/live.py`, `tests/amp_contract/test_schedule.py`.
- Симуляционные скрипты: `src/rc10_tests/scripts/` (`suite.py`, `acceptance.py`, `frames.py`, `perception.py`, `obstacle.py`).
- Демонстрационный pick-and-place: `src/rc10_examples/scripts/pick_place.py`. Это технический скрипт, не навык агента.

`VERIFICATION.md` описывает прогон контракта 2026-12-07: 10 SDK-тестов за 12.7 с, FK против MoveIt хуже 0.001 мм не расходился. Этот прогон не переигрывался в момент снятия baseline.

## Обрыв входного задания

Сообщение интегратору обрывается в задаче 1 Agent 4 на цели «отсутствие privileged mode». Нумерованные задачи Agent 4 после этого фрагмента, а также полные нумерованные задания Agent 5 и Agent 6, в полученном тексте отсутствуют. Их объём в `docs/development/agents/04`–`06` собран только из разделов 1, 3, 5, 6, начала раздела 10, `KNOWN_LIMITATIONS.md` и уже существующих модулей. Скрытые пункты не дописывались.

## Источники, которые уже прочитаны

`README.md`, `ARCHITECTURE.md`, `AMP_COMPATIBILITY.md`, `VERIFICATION.md`, `KNOWN_LIMITATIONS.md`, `compose.yaml`, `Makefile`, `episode.py`, `plans.py`, `cartesian.py`, фрагменты `server.py` и `client.py`, `artifacts/gate-02/result.json`.
