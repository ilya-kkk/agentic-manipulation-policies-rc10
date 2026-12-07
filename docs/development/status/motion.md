# Motion & Lifecycle

Ветка `feature/motion-lifecycle`. Единственный lifecycle по-прежнему `EpisodeManager`.

## Сделано

- У операции есть тот же `cancellation_event`, что у эпизода, и `deadline`. Новый эпизод из `CANCELLING` и `STOP_UNCONFIRMED` не открывается. После завершения управление закрыто. Поздний результат предыдущего эпизода не принимается. План по-прежнему принадлежит токену эпизода и не исполняется повторно после `CONSUMED`.
- `GoalTracker` различает `NO_GOAL`, `PENDING_GOAL`, `ACTIVE_GOAL`, `CANCEL_REQUESTED`, `TERMINAL`, `UNKNOWN`. Отмена до отправки, во время отправки, до handle и после позднего accept проверяется фальшивым action server. Pending future при timeout не выбрасывается. Итог берётся из числовых статусов 4, 5 и 6, не из текста.
- Остановка подтверждается только вместе с числовым terminal status, если goal уже отправлен, и пятью выборками руки в пределах 0.004 рад на окне 0.48 с. Ack отмены этого не заменяет. `activity` остаётся `stopping`, пока подтверждения нет. Сервер ещё ставит `idle` сам; это в запросе интегратору.
- Движение от 0.5 мм классифицируется как `move`. Ниже шума остаётся hold. Полоса между шумом и порогом — `below_resolution`, не тихий hold. Кинематический план на 0.5 мм сдвинул TCP на 0.0005 м и суставы на 0.0017 рад. Живой сервер до патча всё ещё режет 2 мм.
- Общий preflight отказывает stale gripper, stale hold и неполному JointState. Вложенные списки waypoint замораживаются.
- `validate_path` не меняет входные `RobotState` и траекторию: 2 выборки, проверено в образе `rc10_amp-rc10`.

## Запущено

`source /opt/ros/jazzy/setup.bash && python3 tests/motion/run_motion_tests.py` — exit 0, 47 тестов, 0 падений, 1 skip на хосте из-за отсутствия `moveit_msgs`.

`docker run --rm --network none -e ROS_DOMAIN_ID=41 -v /home/user/Documents/ChatGPT/rc10_amp_worktrees/motion:/work -w /work rc10_amp-rc10 python3 -m unittest tests.motion.test_validate -v` — exit 0.

Числа и команды: `artifacts/motion-lifecycle/result.json`.

## Не запущено

Живой Gazebo и физическая остановка после 15 мм. Блокировка `/tmp/rc10-amp-sim.lock` была свободна и не бралась: симулятор смонтировал чужой checkout, второй Gazebo не поднимался. `make test-motion` и `make test-stop` не запускались. Время симуляции не измерялось.

## Блокеры

Проводка в `server.py` лежит в `docs/development/requests/motion-server-lifecycle.md` и `docs/development/requests/motion-stop-routes.md`. Пока интегратор её не примет, HTTP-порог, `activity=idle` и состав JointTrajectory на живом мосту не меняются.
