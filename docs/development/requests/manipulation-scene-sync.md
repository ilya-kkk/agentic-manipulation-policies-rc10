# Запрос: синхронизация сцены и запрет снимать коллизию при forget

Статус: не применён. `server.py` и `client.py` не менялись.

## Зачем

`POST /api/agent/forget_object` помечает семантический объект забытым и кладёт его AABB в исключения восприятия. Это не должно удалять collision object. `PlanningSceneSynchronizer.forget_semantic` оставляет тело и ставит `forgotten=True`.

Динамическая геометрия должна строиться из `PerceptionState` (поля контракта 6.3), а не из `/truth` и поз моделей Gazebo. Статика — стол, пол, контейнеры, стационарные препятствия из описания ячейки.

Идентичность плана должна включать геометрию, attachment, ACM и octomap. `RC10._scene_key` octomap не видит. Хеш без него не является `PlanningSceneSnapshot`.

## Кого затрагивает

- `server.py`: `forget_object`, `refresh` / `visible_objects`, запись `scene_revision` в план.
- `client.py`: `_scene_key` — только интегратор, эта ветка файл не меняет.
- Agent 2, когда появится `PerceptionState`. До слияния синхронизатор принимает узкий словарь с `objects` и `revision`. `integrated: false`.

## Совместимость

Семантический `forget_object` по-прежнему убирает объект из ответа агенту. Collision id остаётся. Повторный план не становится свободным из-за forget.

Объект с `source` `gazebo`, `ground_truth` или `/truth/...` синхронизатор отвергает и не вставляет.

## Минимальный патч

```python
# forget_object: не удалять collision и не считать это pass.
obj["forgotten"] = True
self.scenes.forget_semantic(obj["id"])

# после обновления восприятия:
self.scenes.ingest_perception({
    "revision": perception_revision,
    "objects": perceived_objects_without_ground_truth,
})

# в ключ плана, когда клиент будет расширен интегратором:
# добавить identity снимка, включая occupancy.digest / byte_length.
# Не отключать octomap, чтобы захват прошёл.
```

Явный perception-бокс и octomap могут описывать одну поверхность. Этот запрос не выключает карту и не удаляет явный объект. Совместная работа не доказана, см. статус манипуляции.

## Тест

`tests/manipulation/test_planning_scene.py` и `test_collision.py`:

- `forget_semantic` оставляет тело, check по-прежнему видит контакт;
- `remove_collision(..., "pass"|"forget"|"plan_failed")` бросает `SceneError`;
- снимок не меняется, когда живая поза меняется позже;
- идентичность различает пустой и непустой octomap при тех же id объектов;
- источник `gazebo` не попадает в динамическую геометрию.
