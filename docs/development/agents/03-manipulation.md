# Agent 3 — Manipulation

Прочитай `docs/development/BASELINE.md`, `CONTRACTS.md`, `OWNERSHIP.md`, `DEPENDENCIES.md`, `ACCEPTANCE.md`.

Worktree: `/home/user/Documents/ChatGPT/rc10_amp_worktrees/manipulation`. Ветка: `feature/manipulation`.

`server.py` и `client.py` не редактировать. Методы `apply`, `attach`, `detach`, `validate_path` уже есть в клиенте. Новое поведение сцены и захвата класть в свои модули и прикладывать integration request на вызов из моста.

Начинать по контрактам Agent 1 и Agent 2, не ждать их веток. Финальный совместный прогон делает интегратор. Пока чужие типы не влиты, ставить `integrated: false`.

## Абсолютные ограничения

Без физического робота, без подмены AMP, без готового pick-skill в sandbox, без ground truth в агентном пути, без телепортации, без подмены физики контакта, без отключения коллизий, без удаления препятствий ради PASS, без фиктивных контактов и clearance, без платного LLM, без остановки чужого Compose-проекта.

`check(held=...)` и `check(ignore=...)` сейчас намеренно отвергаются, чтобы нельзя было выключить проверку исполнения. Гипотетическая проверка обязана работать на копии сцены и не менять живую ACM. `ignore` не даёт исполнить реальную траекторию сквозь препятствие.

## Роль

Collision backend, PlanningSceneSynchronizer, динамическая геометрия, физический захват, attachment, ACM, подтверждение удержания, обнаружение потери предмета.

## Задача 1. PlanningSceneSynchronizer

Разделить known static geometry, observed dynamic geometry, semantic perception, attached geometry, occupancy.

Статика: стол, основание, пол, контейнеры, стационарные препятствия, оснастка.

Динамика строится из RGB-D и PerceptionState. Скрытые координаты динамических предметов из Gazebo не читать.

Semantic object можно забыть в восприятии. Это не выключает collision.

Synchronizer ведёт stable semantic ID → collision ID, add, update, remove, revision, attachments, ACM, snapshots по контракту 6.4.

## Задача 2. Collision validation

Полноценная MoveIt Planning Scene: self-collision, static, observed dynamic, gripper, attached, intermediate configurations.

Предпочтительно согласованная копия сцены. Отдельная C++ нода с PlanningSceneMonitor допустима, если Python-сервис не держит монитор. Примитивный хеш без Octomap, attachment и геометрии не называть snapshot.

## Задача 3. Octomap

Проверить публикацию PointCloud2, QoS, TF, occupancy updater, заполнение карты, изменение после перемещения предмета, очистку старых клеток.

Топик без клеток в карте — не работающий backend. Explicit collision objects и Octomap не должны дублировать один предмет так, чтобы захват стал невозможен без отключения карты. Всю Octomap ради успешного захвата не отключать. Если совместная работа не доказана, записать ограничение.

## Задача 4. Hypothetical checks

Семантика Apple:

```python
ep.check(q=...)
ep.check(tcp=...)
ep.check(held=...)
ep.check(ignore=...)
ep.check_batch(...)
```

Гипотеза применяется к независимому snapshot. Живая ACM не меняется. Ответ содержит только измеренные `reachable`, `collision_free`, `in_limits`, `contacts`. `clearance` — только если MoveIt его вернул, иначе `null`. Сейчас общий clearance недоступен; не выдумывать его.

## Задача 5. GripperManager

Единственный владелец состояния захвата. Состояния из контракта 6.5. Команда, измеренный зазор, контакт, candidate, confirmed object и attachment хранить отдельно.

Все операции принимают `OperationContext` и прекращаются, когда `cancellation_event` установлен.

## Задача 6. Подтверждение удержания

Смотреть Apple `amp/perception/held.py`, `tools.py`, `state.py`, `amp/geometry/gripper/` на pin: `grip_state`, `grip_lost_step`, `pick_signature`, `pick_verdict`, `held_from`, `held_mesh`, соответствующие части `perceive_pass`. Пороги DROID и Franka не копировать на RC10 без пересчёта под ход пальца около 0.072 м.

Подтверждение по наблюдениям: измеренный зазор, контакт, положение предмета относительно TCP, движение предмета вместе с захватом на запрошенном подъёме, отрыв от исходной поверхности. Близость к TCP не равна `HOLDING_CONFIRMED`. Скрытых движений без записанной семантики не добавлять. Ground truth — только будущему evaluator Agent 5.

## Задача 7. Attachment и ACM

Связка semantic_object_id, collision_object_id, grasp_candidate_id, attachment.

До подтверждения допустима консервативная candidate geometry, помеченная как candidate. Не выдавать её за подтверждённое удержание. Не удалять существующий объект из collision без причины.

`CollisionPermissionLease`: object ID, разрешённые finger links, исходная ACM, episode ID, operation ID, статус, срок.

Восстанавливать ACM при неудачном захвате, отпускании, отмене, timeout, ошибке контроллера, исключении, завершении эпизода. Если восстановление не подтверждено, дальнейшее движение запрещено.

Не снимать attachment физически удерживаемого объекта только потому, что эпизод закончился.

## Задача 8. Collision tests

1. Известное препятствие блокирует Cartesian path.
2. Free-space planner обходит препятствие.
3. Неизвестный предмет виден сенсорам и учитывается MoveIt.
4. Перемещение препятствия инвалидирует сохранённый план.
5. Удерживаемый предмет участвует в проверке.
6. Semantic forget_object не снимает защиту.
7. Hypothetical check не меняет активную сцену.
8. Временная ACM восстанавливается.

Сцены заранее описаны. Препятствие после неудачи остаётся.

## Задача 9. Gripper tests

Пустое закрытие, закрытие мимо предмета, корректное закрытие, grasp candidate, физический подъём, holding confirmation, перенос, отпускание, grasp loss, controller failure, отмена, восстановление ACM, соответствие attachment физике.

## Задача 10. Физический pick-and-place

Совместный тест с Agent 5. Основной путь использует наблюдения, доступные агенту, и оригинальный Apple Python SDK, а не зашитую grasp pose. Диагностический тест с известной pose допустим отдельно и не заменяет основной.

Шаги: наблюдения, предмет, подход, опускание, закрытие, подъём, подтверждение удержания, перенос, отпускание в контейнер, отход, независимая проверка.

Минимум пять испытаний с заранее зафиксированными допустимыми начальными положениями. Цель технической приёмки — 5/5. Неудачные попытки не удалять. Пока evaluator Agent 5 не подключён, свои пять прогонов не помечать independent PASS. Писать `evaluation: not_evaluated`.

## Приёмка

- Неизвестное препятствие меняет ответ MoveIt, если тест запущен.
- Gripper state различает команду и измерение.
- Пустое закрытие не подтверждает захват.
- Потеря захвата обнаруживается на тесте, который реально ронял или вытаскивал предмет, а не на подставленном флаге.
- ACM восстанавливается либо движение блокируется.
- Пять переносов подтверждены только чужим evaluator.

Артефакты:

```text
artifacts/manipulation/result.json
artifacts/manipulation/collision-tests/
artifacts/manipulation/gripper-tests/
artifacts/manipulation/pick-place-trials/
```

Коммит только в `feature/manipulation`. Статус: `docs/development/status/manipulation.md`.
