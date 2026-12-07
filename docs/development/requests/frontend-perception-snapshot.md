# Запрос: read-only снимок perception для dashboard

## Зачем

Страница лаборатории должна показать revision, freshness и список объектов без позы Gazebo. Пока маршрута нет, `GET /api/perception` честно отвечает, что снимка нет, и не подставляет кубы из `workcell.sdf` или planning scene.

`server.py` принадлежит интегратору. В этой ветке он не менялся.

## Что затронуто

- `src/amp_ros_bridge/amp_ros_bridge/server.py`: новый read-only `GET /api/dashboard/perception`.
- `dashboard/app.py` уже вызывает этот путь и пропускает ответ через `perception_view`. Пока маршрута нет, UI показывает отсутствие данных.
- Браузер по-прежнему не получает control key. Снимок не должен содержать позы моделей Gazebo.

## Совместимость

Новый GET ничего не меняет в командах агента. Поле `available: false` — нормальный ответ, пока Agent 2 не положит `PerceptionState`. Объекты мира симулятора в этот ответ не копировать.

## Минимальный patch

В класс `Bridge` добавить метод. Источник — только будущий снимок Agent 2, не `recorder.poses` и не planning scene.

```python
def perception_snapshot(self):
    raw = getattr(self, "perception_snapshot_payload", None)
    refused = {"gazebo", "ground_truth", "ground-truth", "world", "world-file", "simulator"}
    if not isinstance(raw, dict) or raw.get("available") is not True:
        return {
            "available": False,
            "reason": "perception snapshot absent",
            "source": None,
            "revision": None,
            "freshness": None,
            "objects": [],
        }
    if str(raw.get("source") or "").lower() in refused:
        return {
            "available": False,
            "reason": "perception snapshot absent",
            "source": None,
            "revision": None,
            "freshness": None,
            "objects": [],
        }
    objects = []
    for item in raw.get("objects") or []:
        if not isinstance(item, dict):
            continue
        objects.append({
            "id": item.get("id"),
            "label": item.get("label"),
            "semantic_id": item.get("semantic_id"),
            "uncertainty": item.get("uncertainty"),
        })
    return {
        "available": True,
        "reason": None,
        "source": "perception",
        "revision": raw.get("revision"),
        "freshness": raw.get("freshness"),
        "objects": objects,
    }
```

В `Handler._get` рядом с остальными dashboard-маршрутами:

```python
elif parts == ["api", "dashboard", "perception"]:
    self._json(200, b.perception_snapshot())
```

Позу, centroid, aabb и облако точек в этот JSON не класть.

## Тест

`tests/frontend/test_perception_route_request.py` читает `server.py` как текст и не импортирует ROS. Без patch он падает: строки `["api", "dashboard", "perception"]` в файле нет. С patch проходит.

Поведение dashboard без этого маршрута проверяет `tests/frontend/test_contract.py`: отсутствующий ответ остаётся `available: false`, а `cube_red` остаётся только в world file сцены.
