# Запрос: гипотетический check без записи в живую ACM

Статус: не применён. `server.py` в этой ветке не менялся.

## Зачем

`check(held=...)` и `check(ignore=...)` сейчас отвергаются в `Handler._post`, потому что `GetStateValidity` смотрит только живую сцену MoveIt. Применить `held` или `ignore` через `ApplyPlanningScene` значило бы выключить проверку исполнения. Модуль `amp_ros_bridge.collision.CollisionChecker` считает гипотезу на копии `PlanningSceneSnapshot` и не пишет ACM.

`ignore` нельзя передавать в `validate_path`, `execute_plan` или `CollisionChecker.validate_execution`. Эти пути остаются на полной живой сцене.

## Кого затрагивает

- `src/amp_ros_bridge/amp_ros_bridge/server.py` — владелец интегратор.
- Ответ SDK `check` / `check_batch` в `AMP_COMPATIBILITY.md` после приёмки интегратором.
- `client.py` не меняется. `validate_path` по-прежнему копирует состояние и не принимает `ignore`.

## Совместимость

Пока патч не принят, HTTP по-прежнему отвечает отказом на `held` и `ignore`. Это сохраняет текущий контракт `tests/amp_contract/live.py`. После проводки отказ снимается только у гипотетического запроса. Исполнение траектории отказ не теряет.

`min_clearance_m` остаётся `null`. `GetStateValidity` не возвращает дистанцию. Глубину контакта MoveIt нельзя записывать как свободный зазор. Геометрический снимок тоже ставит `clearance_m: null`.

## Минимальный патч

Не вливать как есть, пока снимок сцены не наполняется из моста. Смысл замены в `Handler._post`: не отвергать поля, а отдать их в `CollisionChecker.check`. В `Bridge.check` не вызывать `ApplyPlanningScene`.

```python
# server.py, Handler._post: удалить отказ
# if parts in (["api", "agent", "check"], ["api", "agent", "check_batch"]):
#     if "held" in body or body.get("ignore"):
#         raise ValueError("unsupported capability: hypothetical collision scene")

def check(self, q=None, tcp=None, held=UNSET, ignore=()):
    # q/tcp без held и ignore можно по-прежнему спросить у MoveIt GetStateValidity.
    # held и ignore считаются только так:
    row = self.collision.check(q=q, tcp=tcp, held=held, ignore=tuple(ignore or ()),
                               tcp_pose=tcp, ik=self._ik_or_none)
    # row["min_clearance_m"] is None, unless a future private PlanningScene
    # actually returns a distance. Do not fill one in.
    return row
```

`CollisionChecker.validate_execution` бросает `SceneError`, если в пробе есть `ignore` или `held`. Этот вызов не подменяет `robot.validate_path`.

## Тест

`tests/manipulation/test_collision.py` проходит без `server.py`:

- `ignore` делает свободной только копию, живая ACM и revision не меняются, повторный check без `ignore` снова видит препятствие;
- `validate_execution` отказывается от `ignore`;
- `min_clearance_m` равен `null`.

Тест моста, который ждёт отказ `unsupported` на `held=False`, должен остаться зелёным до приёмки этого запроса и смениться отдельным тестом интегратора после неё.
