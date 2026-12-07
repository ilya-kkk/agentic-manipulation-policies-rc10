# Зависимости между агентами

Разработка компонентов начинается от контрактов в `CONTRACTS.md`. Ждать соседнюю ветку нужно только для финального совместного прогона, не для первых модульных тестов.

## Кто от кого зависит

| Потребитель | Даёт | Что именно |
| --- | --- | --- |
| Agent 3, Agent 4, Agent 6 | Agent 1 | `OperationContext`, состояния эпизода, различие agent stop и dashboard cancel |
| Agent 3, Agent 6 | Agent 2 | `PerceptionState`, геометрия объектов, held-object evidence, read-only снимок для UI |
| Agent 1 | Agent 3 | `PlanningSceneSnapshot` для проверки траектории |
| Agent 1, Agent 6 | Agent 4 | Как авторизуется dashboard cancel и какие маршруты закрыты токеном эпизода |
| Agent 3, Agent 6 | Agent 5 | `TrialResult` и независимый вердикт. Agent 3 не пишет этот вердикт сам |
| Agent 5 | Agent 6 | Поля, которые UI может показать, не превращая `not_evaluated` в успех |

Пока соседний тип не влит, потребитель держит узкий адаптер с теми полями, которые названы в контракте, и помечает в `result.json` поле `integrated: false`.

## Симулятор

Один живой Gazebo уже занимает домен 87. Второй полный Harmonic на этой машине легко упирается в память.

Правило:

- Модульные тесты без Gazebo запускать свободно.
- Живой Gazebo берёт файл-блокировку `/tmp/rc10-amp-sim.lock` с PID и именем ветки.
- Блокировку не обходить. Если она занята, оставить live-тест не запущенным и записать это в `result.json`. Неудачный захват блокировки не является PASS.
- Не выполнять `docker compose down` и не перезапускать проект `rc10_amp` в `/home/user/Documents/ChatGPT/rc10_amp`.
- Новый прогон, если он действительно нужен, использует другой compose project name, другой `ROS_DOMAIN_ID` и другой `GZ_PARTITION`.
- Контейнер `windows` не трогать.

## Apple AMP

Читать исходники из контейнера `rc10_amp-amp-agent-1:/opt/ml-amp` или отдельным sparse checkout pin `d887c5f2accb258a633cd6d3db308adc677a7a27`. Не копировать дерево Apple в git. Не ставить Isaac Sim, CUDA и полный simulation stack Apple.

## LLM

Платные запросы к OpenRouter не выполнять. Бюджет на эту фазу: 0. Ключ в `.secrets/` не печатать и не копировать в артефакты.

## Передача интегратору

В своей ветке оставить:

- код и тесты только в своих путях;
- `artifacts/<area>/result.json` с перечнем команд, exit code и измеренными числами;
- integration requests, если нужен общий файл;
- короткий `docs/development/status/<agent>.md`: сделано, запущено, не запущено, блокеры.

Коммит только в свою feature-ветку. В `main` и в чужие ветки не коммитить. Push не делать.
