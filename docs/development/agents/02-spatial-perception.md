# Agent 2 — Spatial Perception

Прочитай `docs/development/BASELINE.md`, `CONTRACTS.md`, `OWNERSHIP.md`, `DEPENDENCIES.md`, `ACCEPTANCE.md`.

Worktree: `/home/user/Documents/ChatGPT/rc10_amp_worktrees/perception`. Ветка: `feature/apple-perception`. `server.py` не редактировать. Проводку новых типов в HTTP оформить integration request.

## Абсолютные ограничения

Те же, что в задании Agent 1: без физического робота, без подмены Apple AMP, без готовых skills, без ground truth в perception, без телепортации, без фиктивных чисел, без платного LLM, без правки хоста, без остановки Compose-проекта `rc10_amp`.

Gazebo `/truth` и позы моделей можно читать только в независимом калибровочном evaluator, и этот код не импортируется perception-путём агента.

## Роль

Сенсорный путь:

```text
ROS RGB-D → Synchronized Camera Bundles → RC10 Sensor Adapter → Original Apple Perception → PerceptionState
```

Переиспользовать perception Apple. Не плодить ещё один упрощённый детектор рядом с уже существующим clustering, если Apple-модуль на тех же кадрах работает. Существующий `perception.py` оставить вызываемым для сравнения.

## Задача 1. Исходники Apple

Pin `d887c5f2accb258a633cd6d3db308adc677a7a27` уже развёрнут в контейнере `rc10_amp-amp-agent-1` в `/opt/ml-amp`. Проверить фактические сигнатуры:

```text
src/amp/perception/cloud.py
src/amp/perception/pipeline.py
src/amp/perception/segment.py
src/amp/perception/objects.py
src/amp/perception/mesh.py
src/amp/perception/identity.py
src/amp/perception/state.py
src/amp/perception/tools.py
src/amp/perception/held.py
src/amp/perception/params.py
src/amp/perception/views.py
src/amp/robot_server/perception_service.py
src/amp/link/obs.py
src/amp/link/pointcloud.py
src/amp/geometry/
```

Отобрать CPU-совместимые части. Isaac Sim, CUDA и GPU inference не переносить. Полный simulation stack Apple не ставить. Если ROS Python 3.12 не импортирует модуль, вынести CPU worker на Python 3.11 образа агента и описать границу. Не подставлять геометрию DROID.

## Задача 2. CameraObservation

Создать неизменяемый bundle на камеру `wrist`, `j1_mount`, `scene` по контракту 6.2.

Согласовать RGB, depth, CameraInfo, TF, JointState, frame sequence, timestamps. Старый `frame_seq` возвращает данные этого кадра. Latest transform не является тихим fallback. Несинхрон — `stale` или `invalid`. Проверить регистрацию RGB и depth.

## Задача 3. Динамические камеры

`src/rc10_perception/src/follow_cameras.cpp` копирует TF на отдельные модели Gazebo, потому что датчик на звене порождённого робота давал пустой кадр. Сверить:

```text
URDF camera pose
ROS TF
Gazebo sensor pose
Rendered frame
SDK T_world_cam
```

Штатно закреплённый датчик предпочтителен. Пока замена не проверена на кадре, workaround не удалять. Измерить ошибку позы камеры во время движения. Если измерение не запускалось, так и записать.

## Задача 4. Калибровка

Независимый suite, ground truth только внутри него. На каждую камеру: 3D→pixel, pixel+depth→3D, TCP, контрольный объект, согласованность облаков, движение wrist и J1.

Стартовые ориентиры из задания: static до 5 мм, dynamic до 10 мм. Если измерение хуже, порог не подгонять. Сохранить распределение ошибки и предложить порог отдельной строкой, не меняя критерий задним числом.

## Задача 5. Адаптация Apple perception

Проверить и, где сигнатура совпала, вызвать оригинальные PerceptionState, PerceptionParams, Scan, scan_from_frames, perceive, perceive_pass, fusion, self-filtering, segmentation, OBB, reconstruction, identity/reassociation, agent-defined objects, suppression, held-object perception.

RC10-код преобразует сенсоры, геометрию, кинематику и workspace. Зависимости, которые не встают в ROS 3.12, увести в CPU worker. Не копировать дерево Apple в git.

## Задача 6. Геометрия робота

URDF collision meshes, FK звеньев, пальцы, TCP, крепления камер, параметры захвата. Интерфейс с Agent 1 и Agent 3 — через контракты, не через правку их файлов.

Self-filter не должен снимать точки реального предмета вместе с пальцами. Если фильтр это делает, записать долю снятых точек на тестовой сцене.

## Задача 7. Lifecycle perception

У каждого состояния: revision, timestamp, frame sequence, freshness, камеры, статус обновления.

После движения или манипуляции, способной изменить сцену: инвалидировать старое, взять новые кадры, обновить perception, опубликовать новую revision. Устаревшие координаты не отдавать вместе со свежим RGB. Асинхронное обновление помечать `stale` или `updating`.

## Задача 8. Идентичность и SDK

Поддержать stable IDs, object_points, object_at, object_at_pixel, segment, define_object, forget_object, reperceive, cloud parameters, surface normals, reassociation после переноса, released objects. Форматы ответа — как у Apple SDK в `AMP_COMPATIBILITY.md`.

Semantic `forget_object` не удаляет collision geometry. Это согласовать с Agent 3 текстом контракта, не правкой его ветки.

## Задача 9. Сцены

1. Один кубик.
2. Несколько разноцветных предметов.
3. Два одинаковых объекта.
4. Соседние предметы одного цвета.
5. Повёрнутая прямоугольная деталь.
6. Частичная окклюзия.
7. Предмет рядом с пальцами.
8. Предмет в захвате.
9. Перемещённый предмет.
10. Предмет после отпускания.
11. Наклонная поверхность.
12. Разная высота стола.
13. Движущаяся камера.

Мерить centroid, размеры, ориентацию, устойчивость ID, ложные кластеры робота, качество segmentation, свежесть. Сравнить текущий RC10 clustering и Apple perception на одних и тех же сохранённых кадрах. Сравнение без общего входа не засчитывать.

## Приёмка

- Импорт и вызов модулей Apple видны в коде и в логе теста.
- Три камеры дают согласованные bundles либо явный invalid.
- Статическая и динамическая ошибки измерены либо честно не измерены.
- Perception после манипуляции меняет revision.
- Геометрия объектов получена из наблюдений.
- Agent-defined objects работают на тесте, который запущен.
- Perception не читает ground truth.

Артефакты:

```text
artifacts/spatial-perception/result.json
artifacts/spatial-perception/calibration/
artifacts/spatial-perception/segmentation/
artifacts/spatial-perception/object-tracking/
artifacts/spatial-perception/comparison/
```

Коммит только в `feature/apple-perception`. Статус: `docs/development/status/perception.md`.
