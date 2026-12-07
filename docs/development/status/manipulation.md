# Manipulation

Ветка `feature/manipulation`. `integrated: false`. `evaluation: not_evaluated`.

## Сделано

Свои модули, без правок `server.py` и `client.py`:

- `planning_scene.py` — статика, наблюдаемая динамика, semantic id → collision id, attachment, кандидат, ACM-аренда, снимок. `forget` не снимает тело. Источники Gazebo и `/truth` отвергаются. Идентичность снимка включает геометрию, attachment, ACM и octomap.
- `collision.py` — проверка копии снимка для `held` и `ignore`. Живая ACM не пишется. Исполнение отказывается от `ignore`. `min_clearance_m` остаётся `null`. Сетка вокруг препятствия — не MoveIt OMPL.
- `gripper.py` — команда и измерение раздельно. Состояния контракта 6.5. `HOLDING_CONFIRMED` только после зазора, контакта или останова, положения между губками, совместного подъёма и отрыва от опоры. Порог RC10: 8 мм на ходе 72 мм, не DROID 0.85. Подтверждённый предмет не отцепляется в конце эпизода. Неподтверждённое восстановление ACM блокирует следующее движение.

Запросы на проводку лежат в `docs/development/requests/manipulation-*.md`.

## Запущено

| Команда | Код |
| --- | --- |
| `python3 tests/manipulation/test_planning_scene.py` | 0, 13 тестов |
| `python3 tests/manipulation/test_collision.py` | 0, 13 тестов, 4.585 с |
| `python3 tests/manipulation/test_gripper.py` | 0, 16 тестов |
| `python3 tests/manipulation/live_readonly.py` | 0 |
| список топиков cloud/map в `rc10_amp-amp-bridge-1` | 0 |

Живое чтение под `/tmp/rc10-amp-sim.lock`, без движения руки и без diff сцены. Octomap в planning scene: кадр `world`, resolution `0.0`, `0` байт, клеток нет. Явные объекты: стол, пол, пять стенок контейнера. `/camera/points` публикует `optical_cloud` как RELIABLE KEEP_LAST 5; `move_group` подписан BEST_EFFORT KEEP_LAST 5. Топик `/filtered_cloud` есть. Отдельного топика octomap нет.

Код 0 у пробы значит, что чтение завершилось. Пустая карта не считается работающим occupancy backend.

## Не запущено

- Неизвестный предмет не подставлялся в сенсоры и не сравнивался ответ MoveIt.
- OMPL free-space на живом роботе не вызывался. Сетка в юнит-тесте обходит бокс и не является MoveIt.
- Перенос препятствия не инвалидировал сохранённый план MoveIt.
- Клетки octomap после переноса предмета и очистка старых клеток не измерялись: в карте 0 байт, руку и предметы не двигали.
- ACM на живом роботе не выдавалась и не читалась обратно.
- Предмет в Gazebo не роняли и не вытаскивали. Потеря захвата показана последовательностью измерений в процессе.
- Пять переносов не выполнялись. Evaluator Agent 5 отсутствует, поэтому вердикт `not_evaluated`, не PASS.
- Приватный PlanningSceneMonitor не собирался.

## Блокеры

- `OperationContext` ещё без `cancellation_event` и `deadline`. Закрытие без event не начинается.
- Python в мосте не держит PlanningScene. `GetStateValidity` не принимает копию сцены, поэтому гипотеза не считается FCL MoveIt.
- Явный бокс и octomap вместе не проверены. Карту не отключали.
- Общий Compose `rc10_amp` не останавливался. Физический робот не подключался. Платный LLM не вызывался.
