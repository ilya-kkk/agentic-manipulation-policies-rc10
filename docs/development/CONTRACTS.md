# Контракты

Публичный интерфейс агента остаётся оригинальным Apple harness `amp1_basic` на commit `d887c5f2accb258a633cd6d3db308adc677a7a27`. Внутренние типы RC10 не подменяют SDK. Расширение `free_space` уже документировано и сохраняется.

Молчаливая смена контракта запрещена. Новая версия поля согласуется с интегратором через `docs/development/requests/`.

Текущий код ещё не содержит всех типов ниже как отдельных модулей. Это целевые границы, а не заявление, что они уже работают.

## 6.1 OperationContext

Владелец: Agent 1. Файл: `src/amp_ros_bridge/amp_ros_bridge/episode.py`.

Сейчас у `OperationContext` есть `operation_id`, `episode_id`, `generation`, `kind`, `started_monotonic`. Отмена живёт отдельным `threading.Event` на `EpisodeManager`.

Целевая форма, совместимая с текущими полями:

```python
OperationContext:
    episode_id: str
    operation_id: str
    generation: int
    cancellation_event: threading.Event
    deadline: float  # monotonic seconds
```

`kind` и `started_monotonic` сохраняются. `cancellation_event` — тот же event, который выставляет agent stop, dashboard cancel и finish. Gripper и motion читают его перед каждой фазой и не продолжаются после отмены эпизода или операции.

Новый эпизод не начинается из `CANCELLING` и `STOP_UNCONFIRMED`.

## 6.2 CameraObservation

Владелец: Agent 2. Предлагаемый модуль: `src/amp_ros_bridge/amp_ros_bridge/sensors.py`.

```python
CameraObservation:
    camera_id  # wrist | j1_mount | scene
    frame_seq
    rgb
    depth
    rgb_intrinsics
    depth_intrinsics
    rgb_timestamp
    depth_timestamp
    camera_pose
    joint_state_at_capture
    validity  # ok | stale | invalid
```

Один bundle относится к одному кадру. Запрос старого `frame_seq` возвращает данные этого кадра. Latest TF и latest CameraInfo не подставляются молча. Несинхронизируемое наблюдение помечается `stale` или `invalid` с причиной.

## 6.3 PerceptionState

Владелец: Agent 2. Предпочтительно оригинальный Apple `amp.perception.state.PerceptionState` и тонкий адаптер в `src/amp_ros_bridge/amp_ros_bridge/apple_perception/`.

Минимум полей адаптера, если прямой тип Apple нельзя сконструировать в ROS Python 3.12:

- revision
- timestamps
- source observations
- perceived objects
- stable semantic IDs
- geometry
- point clouds
- freshness
- uncertainty
- held-object evidence

Agent 3 читает геометрию для collision. Agent 6 получает только read-only снимок для UI. Gazebo ground truth в этот объект не входит.

`forget_object` снимает semantic id и не удаляет collision geometry. `PlanningSceneSynchronizer.forget_semantic` помечает объект забытым и оставляет тело. `remove_collision` отказывается от причины `forget` или `forget_object`. HTTP-наблюдение пока продолжает отдавать прежний depth clustering: полный patch замены `observe` не был приложен, а у работающего моста нет `/opt/ml-amp`.

## 6.4 PlanningSceneSnapshot

Владелец: Agent 3. Модуль: `src/amp_ros_bridge/amp_ros_bridge/planning_scene.py`.

- revision
- static geometry
- observed dynamic geometry
- attached objects
- ACM
- occupancy representation
- source
- snapshot time

Снимок не меняется, когда живая сцена меняется позже. Agent 1 проверяет траекторию по снимку, который был согласован на момент плана. Хеш, который не видит Octomap, attachment и геометрию, не выдавать за этот снимок.

## 6.5 GripperState

Владелец: Agent 3. Модуль: `src/amp_ros_bridge/amp_ros_bridge/gripper.py`.

Раздельно: commanded state, measured finger positions, measured gap, controller state, grasp candidate, confirmed held object, attachment, grasp loss, confidence, timestamp.

Команда не равна измерению. `HOLDING_CONFIRMED` не ставится из-за близости предмета к TCP.

Состояния менеджера: `UNKNOWN`, `OPEN`, `CLOSING`, `CLOSED_EMPTY`, `CONTACT`, `GRASP_CANDIDATE`, `HOLDING_CONFIRMED`, `GRASP_LOST`, `JAMMED`, `OPENING`, `RELEASED`, `ERROR`.

## 6.6 TrialResult

Владелец: Agent 5. Пакет: `rc10_evals/`.

- trial ID
- scene ID
- seed
- model configuration
- runtime status
- termination reason
- agent report
- independent evaluation result
- measurements
- failure categories
- artifact references

`runtime status` и `independent evaluation result` — разные поля. Успех процесса, HTTP 200 и exit code 0 не заполняют evaluation result.

## 6.7 TraceEvent

Общий ориентир. Расширять существующие `record.py` и разбор в `dashboard/sessions.py`. Вторую систему логов не создавать.

```python
TraceEvent:
    schema_version
    event_id
    episode_id
    operation_id
    event_type
    source
    wall_timestamp
    monotonic_timestamp
    simulation_timestamp
    status
    summary
    payload
    artifact_refs
```

Секреты не писать. Браузеру не отдавать выдуманные рассуждения модели. Если поле ещё нечем заполнить, писать `null` и имя отсутствующего источника, а не правдоподобный текст.

Изменение этого формата делает только интегратор. Агент прикладывает patch в `docs/development/requests/`.

## 6.8 Смена контракта

Запрос содержит: зачем, какие компоненты затронуты, как сохраняется совместимость либо как мигрировать, минимальный patch и тест. Пока интегратор не записал новую ревизию в этот файл, остальные агенты пользуются предыдущей.
