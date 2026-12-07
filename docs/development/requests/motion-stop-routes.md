# Agent stop и dashboard cancel

## Зачем

Агентам 4 и 6 нужен устойчивый контракт, кто каким маршрутом останавливает эпизод. Текущей авторизации достаточно. Переносить `POST /_episode/cancel` на токен эпизода нельзя.

## Маршруты

| Действие | Маршрут | Кто вызывает | Эффект |
| --- | --- | --- | --- |
| Agent stop | `POST /api/stop` | токен эпизода, путь `/s/<token>/api/stop` | останавливает текущую операцию. Эпизод остаётся `RUNNING`, если `confirm_stop` истинен. Иначе эпизод переходит в `STOP_UNCONFIRMED` и новое движение не допускается |
| Dashboard stop | `POST /_episode/cancel` | только control credential (`Authorization: Bearer <control key>`) | отменяет весь эпизод: `CANCELLED`, если остановка подтверждена, иначе `STOP_UNCONFIRMED` |

Токен эпизода по-прежнему открывает `GET/POST /_episode`, `POST /_episode/finish` и `/api/*`, кроме `/api/dashboard/*`. Он не открывает `/_episode/cancel`. Это уже так в `Handler.authorized`. Патч авторизации не предлагается.

Проверка того же правила без импорта `server.py`: `episode_token_route_allowed` в `src/amp_ros_bridge/amp_ros_bridge/motion.py`, тест `tests/motion/test_lifecycle.py` `RouteContractTest`.

## Что видит UI

- `status` ответа stop: `RUNNING` или `STOP_UNCONFIRMED`.
- `status` ответа cancel: `CANCELLED` или `STOP_UNCONFIRMED`, либо прежнее терминальное состояние, если отменять уже нечего.
- Поле `cancelled` — только ack `cancel_goal`. Оно не доказывает, что рука остановилась.
- Поле `motion_stopped` должно стать результатом подтверждения из `docs/development/requests/motion-server-lifecycle.md`. До применения того патча сервер считает его по пяти выборкам размаха 0.004 рад и не смотрит числовой статус контроллера.
- `activity=idle` до подтверждения не ставить. После патча неподтверждённый stop оставляет `activity=stopping`.

## Совместимость

Новых полей в JSON нет. Agent 4 не расширяет токен эпизода на административный cancel. Agent 6 вызывает dashboard stop отдельным control-запросом, а не токеном агента.
