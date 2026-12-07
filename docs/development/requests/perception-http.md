# Запрос: HTTP-проводка perception

`server.py` принадлежит интегратору. В этой ветке он не изменён. Пока запрос не принят, живые маршруты по-прежнему вызывают `cluster`, `region_grow` и `select_definition`.

## Зачем

Адаптер `SpatialPerception` уже строит `CameraObservation`, вызывает Apple pin и отдаёт снимок с revision. Без проводки агент этого не видит. Старый `cluster()` остаётся для сравнения на том же облаке.

## Совместимость

Поля ответа Apple сохраняются: `id`, `label`, `color`, `centroid`, `aabb`, `n_points`, `kind`, `obb`, `source`. Если freshness не `ok`, `objects` пустой и `held` равен `null`. Координаты прошлой revision не прикладываются к новому `frame_seq`. `cluster()` не удаляется.

## Минимальный patch

Не применять из feature-ветки.

```diff
--- a/src/amp_ros_bridge/amp_ros_bridge/server.py
+++ b/src/amp_ros_bridge/amp_ros_bridge/server.py
@@
-from .perception import cluster, color_name, region_grow, pixel_surface, select_definition
+from .perception import cluster
+from .apple_perception.hooks import perception_fields, reperceive_reply, object_reply, object_at_reply
+from .apple_perception.session import SpatialPerception
```

В `observe` / `refresh` / `reperceive` / `segment` / `define_object` / `forget_object` / `object_at` / `object_points` / `cloud`:

1. Собрать три `CameraObservation` из уже синхронизированной пары RGB-D, CameraInfo, TF на stamp кадра и JointState. Не брать latest TF.
2. Если группа не `ok`, отдать `reperceive_reply` со `freshness` `stale` или `invalid` и пустыми objects.
3. Иначе `SpatialPerception.reperceive`, затем `perception_fields`.
4. `segment` -> `session.segment`, `define_object` -> `session.define`, `forget_object` -> `session.forget`, `object_at` -> `session.locate`, pixel -> `session.locate_pixel`.
5. `GET api/cloud` может звать `session.fuse` с `stride`, `max_depth`, `crop`.
6. Рядом сохранить вызов `cluster` на том же `xyz, rgb` и не подмешивать его id в ответ Apple.

## Тест

`tests/perception/test_hooks.py` проходит без `server.py`: stale snapshot не содержит координат. Проверка живых маршрутов **NOT RUN**, потому что patch не влит.
