# Progress

Обновляет только интегратор. Агенты пишут `docs/development/status/<agent>.md` в своей ветке.

Baseline: `0b401a7df28310932c206e58ccd739a9232c6731`.

Интеграционная ветка `integration/amp-next` создана от этого коммита. В неё влиты evaluator, frontend, модули манипуляции, измерения изоляции, lifecycle движения и адаптер Apple perception. Живой симулятор по-прежнему на `main`. Наблюдение агента всё ещё идёт через прежний clustering.

| Агент | Ветка | Состояние |
| --- | --- | --- |
| 1 Motion & Lifecycle | `feature/motion-lifecycle` @ `c175fd7` | влит. 47 unit-тестов, 1 skip. `server.py` вызывает классификатор 0.5 мм и `confirm_stop`. Живой stop на 15 мм не запускался |
| 2 Spatial Perception | `feature/apple-perception` @ `89bba37` | влит. Хостовые тесты снова прошли. Статика при неподвижной руке: поза камеры до 0.86 мм, поверхность куба max 2.95 мм. Динамические 10 мм не измерялись. HTTP не переключён |
| 3 Manipulation | `feature/manipulation` @ `2e1f391` | влиты модули. Повторно 13+13+16 unit-тестов. Octomap 0 байт. Пять переносов `not_evaluated`. Пять запросов к мосту не применены |
| 4 Infrastructure & Security | `feature/infrastructure-security` @ `3368a97` | влиты измерения. Процесс агента uid 0. Compose на этой ветке сбрасывает capability до `SYS_ADMIN` и `SETFCAP`; живой контейнер не перезапущен. Redact подключён к supervisor |
| 5 Evaluation | `feature/evaluation` @ `c656b66` | влит в `integration/amp-next`. 72 unit-теста прогнаны интегратором, OK. Пять физических слотов `not_evaluated`, Gazebo не запускался |
| 6 Frontend & Replay | `feature/frontend-replay` @ `2db96bf` | влит. Контрактные тесты 11/11. Read-only `GET /api/dashboard/perception` добавлен в `server.py` и без снимка отвечает `available: false`. Живой Stop на порту 8710 не нажимался |

Запуск 2026-12-07. Физические переносы не принимаются: слоты остались `not_evaluated`. `main` остаётся на `0b401a7`.

Входное задание оборвано на первой задаче Agent 4. Задания 5 и 6 не содержали нумерованных разделов в полученном тексте.
