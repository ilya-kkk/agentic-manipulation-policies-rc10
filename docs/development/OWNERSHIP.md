# Владение файлами

Каждый агент работает только в своём worktree. Одну рабочую директорию двум агентам не отдавать.

`main` не двигать. Force push не делать. Чужой worktree не редактировать.

## Ветки и каталоги

| Агент | Ветка | Worktree |
| --- | --- | --- |
| Интегратор | `integration/amp-next` | `/home/user/Documents/ChatGPT/rc10_amp_worktrees/integration` |
| 1 Motion & Lifecycle | `feature/motion-lifecycle` | `/home/user/Documents/ChatGPT/rc10_amp_worktrees/motion` |
| 2 Spatial Perception | `feature/apple-perception` | `/home/user/Documents/ChatGPT/rc10_amp_worktrees/perception` |
| 3 Manipulation | `feature/manipulation` | `/home/user/Documents/ChatGPT/rc10_amp_worktrees/manipulation` |
| 4 Infrastructure & Security | `feature/infrastructure-security` | `/home/user/Documents/ChatGPT/rc10_amp_worktrees/infrastructure` |
| 5 Evaluation | `feature/evaluation` | `/home/user/Documents/ChatGPT/rc10_amp_worktrees/evaluation` |
| 6 Frontend & Replay | `feature/frontend-replay` | `/home/user/Documents/ChatGPT/rc10_amp_worktrees/frontend` |

Рабочая копия `/home/user/Documents/ChatGPT/rc10_amp` остаётся на `main` и смонтирована в уже запущенный симулятор. Её не использовать как рабочий каталог агента.

## Агент 1

Можно менять:

- `src/amp_ros_bridge/amp_ros_bridge/episode.py`
- `src/amp_ros_bridge/amp_ros_bridge/motion.py` (создать, сейчас отсутствует)
- `src/amp_ros_bridge/amp_ros_bridge/plans.py`
- `src/amp_ros_bridge/amp_ros_bridge/cartesian.py`
- motion-часть `src/rc10_examples/rc10_examples/client.py`: `execute_plan`, `cancel`, goal state, запись отправленной траектории
- `tests/motion_gate.py`, `tests/motion_closed.py`, `tests/motion_stop.py`, `tests/gate2_live.py`, `tests/test_episode.py`, `tests/test_plans.py`
- новые тесты в `tests/motion/`

## Агент 2

Можно менять:

- `src/amp_ros_bridge/amp_ros_bridge/sensors.py` (создать)
- `src/amp_ros_bridge/amp_ros_bridge/perception.py`
- `src/amp_ros_bridge/amp_ros_bridge/apple_perception/` (создать)
- `src/rc10_perception/`
- `tests/test_perception.py` и `tests/perception/`

`geometry.py` читают несколько агентов. Менять его только патчем интегратору, если без этого нельзя выразить геометрию RC10.

## Агент 3

Можно менять:

- `src/amp_ros_bridge/amp_ros_bridge/planning_scene.py` (создать)
- `src/amp_ros_bridge/amp_ros_bridge/gripper.py` (создать)
- `src/amp_ros_bridge/amp_ros_bridge/collision.py` (создать)
- `tests/manipulation/`

`client.py` методы `apply`, `attach`, `detach`, `validate_path` не переписывать в этой ветке. Нужное поведение описать integration request. `pick_place.py` не превращать в навык агента.

## Агент 4

Можно менять:

- `docker/`
- `agent/rc10_amp/providers/` (создать)
- `agent/rc10_amp/security/` (создать)
- `security/`
- `tests/security/`

`compose.yaml` — только integration request. Хостовые профили AppArmor и sysctl не устанавливать.

## Агент 5

Можно менять:

- `rc10_evals/` (создать)
- `tests/evaluation/`

Скриптованный pick-and-place допустим только как тест внутри `tests/evaluation/` или `rc10_evals/` и не экспортируется в sandbox агента.

## Агент 6

Можно менять:

- `dashboard/`
- `dashboard/static/`
- `tests/frontend/`

Секреты и ground-truth позы Gazebo в браузер не добавлять.

## Интегратор

Только интегратор меняет:

- `src/amp_ros_bridge/amp_ros_bridge/server.py`
- `compose.yaml`
- `src/rc10_bringup/launch/`
- `src/rc10_moveit_config/`
- `agent/rc10_amp/sdk_patch.py`
- `agent/rc10_amp/control.py`
- `tests/run_tests.py`
- `Makefile`
- общий формат trace (`record.py`, согласованные поля `dashboard/sessions.py`)
- `docs/development/CONTRACTS.md` после принятия изменения
- `docs/development/PROGRESS.md`

## Общий файл

Если правка нужна в чужом или общем файле:

1. Описать интерфейс в `docs/development/requests/<agent>-<topic>.md`.
2. Приложить минимальный patch.
3. Приложить тест, который падает без patch и проходит с ним, если тест можно запустить без чужого файла.
4. Не мержить patch в `server.py` самостоятельно.

Массовый рефакторинг `server.py` из feature-ветки отклоняется.
