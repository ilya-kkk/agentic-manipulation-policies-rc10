# Agent 1 — Motion & Lifecycle

Прочитай `docs/development/BASELINE.md`, `CONTRACTS.md`, `OWNERSHIP.md`, `DEPENDENCIES.md`, `ACCEPTANCE.md`. Они обязательны.

Worktree: `/home/user/Documents/ChatGPT/rc10_amp_worktrees/motion`. Ветка: `feature/motion-lifecycle`. Другие каталоги не редактировать. `server.py`, `compose.yaml`, `control.py`, `Makefile`, `tests/run_tests.py` не редактировать. Нужную проводку оформить как `docs/development/requests/motion-*.md` с минимальным patch.

## Абсолютные ограничения

Запрещено: подключать физического RC10; слать команды на реальное оборудование; заменять Apple AMP упрощённым агентом; создавать готовые skills, решающие eval tasks; хардкодить стратегии пользовательских задач; отдавать агенту Gazebo ground truth; телепортировать предметы; подменять физику захвата; отключать collision checking ради PASS; удалять препятствия ради PASS; возвращать фиктивные данные; объявлять нереализованное сделанным; считать не запущенный тест успешным; считать HTTP 200 или exit code 0 успехом физической задачи; ослаблять критерии приёмки; удалять падающие тесты; отключать sandbox; менять системные настройки хоста; раскрывать credentials; делать платные LLM-запросы; уничтожать чужие изменения.

Не останавливать Compose-проект `rc10_amp`. Живой Gazebo брать только через `/tmp/rc10-amp-sim.lock`. Гонки проверять барьерами, не случайным `sleep`.

Уже сделанное в `0b401a7` не откатывать: `EpisodeManager`, разделение stop, `below_resolution` вместо тихого hold, неподвижность руки, `validate_path` без мутации `RobotState`, замкнутые пути, фазы со своим стартом, несколько preview, TTL, запрет consumed plans.

## Роль

Управление движением RC10, lifecycle эпизодов, отмена, PlanRegistry, соответствие траектории контроллеру, технические тесты. Не делать Apple perception, независимые evals и frontend.

## Задача 1. EpisodeManager

Единый lifecycle уже лежит в `episode.py`. Расширить его, не заводить второй менеджер.

Состояния: `READY`, `RUNNING`, `CANCELLING`, `FINISHING`, `FINISHED`, `CANCELLED`, `FAILED`, `STOP_UNCONFIRMED`.

Нужны: episode credentials остаются на существующем токене, допуск операций, operation generation, cancellation, episode deadline, принадлежность планов эпизоду, запрет управления после завершения, финализация операций.

Новый эпизод нельзя начать из `CANCELLING` и `STOP_UNCONFIRMED`. Это уже проверяется в `open`. Сохранить.

`OperationContext` создавать до планирования и проверять перед каждой следующей операцией. Добавить `cancellation_event` и `deadline`, не ломая текущие поля. Контракт — в `CONTRACTS.md`.

## Задача 2. Agent Stop и Dashboard Stop

`ep.stop()` останавливает текущую операцию и оставляет эпизод, если остановка подтверждена.

Dashboard Stop отменяет весь эпизод. Административный маршрут уже назван `POST /_episode/cancel` и не открывается токеном эпизода. Не переносить его на токен агента.

После входа в `CANCELLING` новые управляющие запросы этого эпизода не должны попадать в контроллер.

Контракт для Agent 4 (авторизация) и Agent 6 (UI) записать в integration request, если текущих полей недостаточно.

## Задача 3. ROS ActionClient cancellation

В `client.execute_plan` уже есть `NO_GOAL`, `PENDING_GOAL`, `ACTIVE_GOAL`, `TERMINAL` на позднем cancel. Проверить и довести состояния:

`NO_GOAL`, `PENDING_GOAL`, `ACTIVE_GOAL`, `CANCEL_REQUESTED`, `TERMINAL`, `UNKNOWN`.

Учесть отмену до отправки goal, во время отправки, до получения handle, позднее получение handle, timeout, потерю связи, terminal status контроллера.

Если goal принят после запроса отмены, отменить его сразу. Не терять pending future при timeout. Не определять результат подстрокой `status 5`. Использовать числовые статусы action result (`4` succeeded, `5` canceled, `6` aborted) как коды, а не как поиск в тексте.

`STOP-003` в `artifacts/gate-02/result.json` не запускался: нужен управляемый delayed action server, а не живой Gazebo.

## Задача 4. Подтверждение остановки

Cancel ack не доказывает остановку. Нужны terminal result контроллера, свежий JointState, измеренная скорость или изменение положения и устойчивое состояние на заранее заданном интервале.

Если это не собрано, статус `STOP_UNCONFIRMED`. Не ставить `activity=idle` раньше подтверждения. Новую задачу сами не начинать.

Текущий порог неподвижности из baseline — пять выборок руки в пределах 0.004 рад. Не ослаблять его. Если меняешь интервал, запиши причину и измерение.

## Задача 5. Оставшиеся motion bugs

Разобрать по коду и тестам, не по предположению:

- stale gripper-only plan;
- stale hold;
- отсутствие обязательных суставов в JointState (`arm_drift` уже поднимает `ValueError`);
- тихое превращение движения меньше 2 мм в hold — текущий код вместо этого возвращает `below_resolution`. Тихий hold не возвращать;
- движения от 0.5 мм должны быть настоящим движением, а не отказом и не hold. Числовой шум по-прежнему не исполнять;
- тихое игнорирование малого поворота;
- вложенная мутабельность `requested_waypoints` в frozen `PlanRecord` — сейчас `_freeze_waypoints` делает кортежи чисел, сохранить и закрыть тестом;
- общий preflight для всех типов планов;
- измерение фактической tracking error, а не только отказ при стартовом расхождении 0.01 рад.

Сохранить closed paths и multi-phase. Отмена между фазами не должна запускать следующую фазу. `STOP-002` это уже видел на одном прогоне; оставить регрессию.

## Задача 6. Траектории

Свести и записать:

```text
requested TCP path
planned TCP path
dispatched JointTrajectory
measured JointState history
measured TCP path
```

Проверить, что JointTrajectoryController получает positions, velocities, accelerations и `time_from_start`, которые код реально заполнил. Не утверждать, что контроллер интерполирует так, как не проверено.

Скорость, ускорение и промежуточные конфигурации проверять согласованно. Для коллизий использовать снимок, описанный Agent 3 в `CONTRACTS.md`. Пока snapshot не влит, явно писать, какая проверка выполняется сейчас. Непрерывную collision safety не заявлять.

Отдельно измерять движение руки, захват, hold, wall time и simulation time.

## Задача 7. Тесты

1. A → B.
2. A → B → C.
3. A → B → A.
4. Замкнутое вращение TCP.
5. A → B → Close → C → Open → D.
6. Gripper-only plan в корректной позиции.
7. Stale gripper-only plan.
8. Stale hold.
9. Missing joint.
10. Immutable waypoint.
11. Малые движения от 0.5 мм.
12. Stop после фактического перемещения минимум на 15 мм.
13. Stop между фазами.
14. Stop во время planning.
15. Stop до получения goal handle.
16. Stop во время gripper.
17. Stop во время home.
18. Controller unavailable.
19. Dashboard cancellation.
20. Agent stop с последующим продолжением эпизода.
21. Concurrent execute/stop/finish.
22. Поздний ответ предыдущего эпизода.

Где сценарий уже PASS в `artifacts/gate-02/result.json`, добавить регрессию, а не стереть старый лог. Где нужен живой робот и блокировка симулятора занята, статус `NOT RUN`.

## Приёмка

- Обязательные тесты либо запущены, либо честно не запущены.
- Остановка движущейся руки подтверждена измерениями, если прогон был.
- Фазы после отмены не стартуют.
- Stale plans не исполняются.
- EpisodeManager — единственный lifecycle.
- Сохранённая траектория соответствует controller goal в том прогоне, который был.
- SDK-совместимость существующих ответов сохранена.

Артефакты:

```text
artifacts/motion-lifecycle/result.json
artifacts/motion-lifecycle/test-results.xml
artifacts/motion-lifecycle/trajectories/
artifacts/motion-lifecycle/cancellation/
```

`result.json` содержит команды, exit code, измерения и список integration requests.

Коммит только в `feature/motion-lifecycle`. Push не делать. Статус: `docs/development/status/motion.md`.
