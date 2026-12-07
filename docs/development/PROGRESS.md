# Progress

Обновляет только интегратор. Агенты пишут `docs/development/status/<agent>.md` в своей ветке.

Baseline: `0b401a7df28310932c206e58ccd739a9232c6731`.

Интеграционная ветка `integration/amp-next` создана от этого коммита. В неё влит только evaluator.

| Агент | Ветка | Состояние |
| --- | --- | --- |
| 1 Motion & Lifecycle | `feature/motion-lifecycle` | запущен, id `64550a07-fd83-4227-a172-cc1fb716a263` |
| 2 Spatial Perception | `feature/apple-perception` | запущен, id `4fa74e79-0b60-4e75-b75f-3060d523047d` |
| 3 Manipulation | `feature/manipulation` | запущен, id `aa02862e-389f-4bd8-be24-51d6804cefde` |
| 4 Infrastructure & Security | `feature/infrastructure-security` | запущен, id `c30face3-8e6a-4ec7-b7b9-ee321e915d30` |
| 5 Evaluation | `feature/evaluation` @ `c656b66` | влит в `integration/amp-next`. 72 unit-теста прогнаны интегратором, OK. Пять физических слотов `not_evaluated`, Gazebo не запускался |
| 6 Frontend & Replay | `feature/frontend-replay` | запущен, id `f15c28fa-d560-40dd-b35d-e17d5fef3517` |

Запуск 2026-12-07. Физические переносы не принимаются: слоты остались `not_evaluated`. `main` остаётся на `0b401a7`.

Входное задание оборвано на первой задаче Agent 4. Задания 5 и 6 не содержали нумерованных разделов в полученном тексте.
