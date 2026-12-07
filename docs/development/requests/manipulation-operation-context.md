# Запрос: cancellation_event и deadline в OperationContext

Статус: не применён. `episode.py` принадлежит Agent 1. `CONTRACTS.md` эта ветка не меняет.

## Зачем

Контракт 6.4–6.5 требует, чтобы захват и проверка прекращались, когда выставлен `cancellation_event`, и уважали `deadline`. Сейчас `OperationContext` содержит `operation_id`, `episode_id`, `generation`, `kind`, `started_monotonic`. Отмена живёт отдельным `threading.Event` на `EpisodeManager`, и в контекст операции не кладётся.

`GripperManager` отказывается начать закрытие, если у контекста нет `cancellation_event`. Иначе операцию нельзя остановить. Пока поле не влито, в `result.json` стоит `integrated: false`.

## Кого затрагивает

- `src/amp_ros_bridge/amp_ros_bridge/episode.py` — Agent 1 и интегратор.
- Вызовы `episodes.operation(...)` из моста, когда интегратор соединит захват.

## Совместимость

Новые поля добавляются рядом со старыми. `kind` и `started_monotonic` остаются. `cancellation_event` — тот же event, который уже выставляют agent stop, dashboard cancel и finish. Старый код, который читает только текущие поля, не ломается.

`deadline` — monotonic seconds. `None`, если у операции нет отдельного срока. Просрочка прекращает захват так же, как отмена, и запускает восстановление ACM, если предмет не в `HOLDING_CONFIRMED`.

## Минимальный патч

```python
@dataclass(frozen=True)
class OperationContext:
    operation_id: str
    episode_id: str
    generation: int
    kind: str
    started_monotonic: float
    cancellation_event: threading.Event
    deadline: float | None = None

# EpisodeManager.operation передаёт self._cancel и deadline вызывающего.
```

Пока интегратор не запишет ревизию в `CONTRACTS.md`, остальные агенты продолжают читать прежние поля. Манипуляция принимает и старый, и целевой объект, но закрытие без event не выполняет.

## Тест

`tests/manipulation/test_gripper.py::GripperTest.test_close_is_refused_without_a_cancellation_event` проходит на текущем узком контексте и не требует нового `episode.py`.

`test_cancel_and_timeout_restore_the_permission` ставит event или deadline на целевом контексте и проверяет, что разрешение пальцев снято, а `HOLDING_CONFIRMED` не выставлен.
