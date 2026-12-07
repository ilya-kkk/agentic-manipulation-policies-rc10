# Запрос: мост захвата через GripperManager

Статус: не применён. `server.py` не менялся.

## Зачем

`Bridge.gripper` сейчас после закрытия ищет ближайший предмет и может вызвать `robot.attach`, если предмет рядом с TCP. Близость не является `HOLDING_CONFIRMED`. Команда и измеренный зазор уже лежат в наблюдении раздельно, но решение о захвате живёт в мосте, а не в `GripperManager`.

`GripperManager` хранит команду, измерение, контакт, кандидата, подтверждённый предмет и attachment отдельно. `HOLDING_CONFIRMED` ставится только после зазора в полосе предмета, контакта или останова пальцев, положения между губками, совместного движения на запрошенном подъёме и отрыва от опоры.

## Кого затрагивает

- `Bridge.gripper`, `Bridge._release`, `Bridge._allow_nearest_fingers`, `Bridge._perceived_near_tcp`.
- Начало и конец эпизода: `on_episode_end` не снимает attachment при `HOLDING_CONFIRMED`.
- `client.py` методы `attach` / `detach` не переписываются. Менеджер вызывает их только после решения, и только когда интегратор передаст publisher сцены.

## Совместимость

Публичный `POST /api/gripper` пока делает то же, что на baseline. После проводки ответ наблюдения по-прежнему содержит `gripper_cmd` и измеренный зазор. Поле `held` не становится подтверждённым только из-за закрытия.

Пороги RC10, не DROID: ход двух пальцев 0.072 м, пустое закрытие — нормированное чтение выше `1 - 0.008/0.072`. Порог 0.85 не переносится.

## Минимальный патч

```python
# Вместо _perceived_near_tcp + robot.attach внутри Bridge.gripper:
view = self.gripper_manager.begin_close(operation, semantic_id)
# execute_plan остаётся вызовом существующего клиента.
view = self.gripper_manager.ingest(operation, sample_from_joints_and_perception(...))
# attach только если view["state"] == "HOLDING_CONFIRMED" после observe_lift.
# Неудача, отмена, timeout и ошибка контроллера вызывают restore.
# Если restore не подтверждён, GripperManager/сцена поднимают MotionBlocked
# и следующее движение отказывается.
```

`operation` — `OperationContext` с `cancellation_event`. Пока поля нет, менеджер отказывается начинать закрытие. См. `manipulation-operation-context.md`.

Не удалять мировой collision object, чтобы закрытие прошло. Кандидат помечается `confirmed=False` и не заменяет динамическое тело. Перенос в attached допустим только с причиной `attached_transfer` внутри `confirm_attachment`.

## Тест

`tests/manipulation/test_gripper.py` без моста:

- пустое закрытие даёт `CLOSED_EMPTY`, не `HOLDING_CONFIRMED`, и возвращает ACM;
- предмет в 5 см от TCP не становится `HOLDING_CONFIRMED`;
- подтверждение требует записанный подъём;
- потеря — это расхождение измеренной позы предмета и TCP, не флаг;
- отмена, timeout и ошибка контроллера возвращают разрешение пальцев или блокируют движение.
