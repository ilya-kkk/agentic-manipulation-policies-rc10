# Spatial perception

Ветка `feature/apple-perception`. Apple pin `d887c5f2accb258a633cd6d3db308adc677a7a27` читается из контейнера `rc10_amp-amp-agent-1:/opt/ml-amp`. В git дерево Apple не копировалось. `server.py` не менялся. `integrated: false`.

## Сделано

Сенсорный bundle `CameraObservation` для `wrist`, `j1_mount`, `scene`. Старый `frame_seq` возвращает тот кадр. Latest TF не подставляется. Несинхрон помечается `stale` или `invalid`.

Адаптер вызывает оригинальные `PerceptionState`, `params_for`, `Scan` через `scan_from_frames`, `fuse_frames`, `perceive`, `perceive_pass`, `estimate_table_z`, `clean_cloud`, `robot_spheres`, `remove_robot`, сегментацию, heightmap/extrude, `define_object`, `forget_object`, `segment`, `object_at`, `pick_point`, `grip_state`, `held_from`. Геометрия сфер строится из коллизий URDF RC10 (`ChainArm`, source `cover:`). DROID-сферы не подставляются. Импорт `amp.perception.params` один раз строит дефолтный `SIM_TABLE` через `Embodiment.droid()` внутри Apple; рабочие вызовы идут с embodiment RC10.

`cluster()` в `perception.py` остаётся и сравнивается на том же облаке.

`forget_object` снимает семантический id и оставляет collision vertices. Для Agent 3 это записано запросом, его ветка не редактировалась.

`follow_cameras` не удалён: замена датчиком на звене на кадре не проверялась.

## Запущено

Юнит-тесты хоста: `test_perception.py`, `test_sensors.py`, `test_boundaries.py`, `test_hooks.py`, synthetic calibration. Exit code 0.

`tests/perception/test_apple.py` в образе агента, Python 3.11, pin на `PYTHONPATH`. Exit code 0. Лог содержит строки `APPLE_CALL`.

Живое чтение Gazebo без команды движения, с блокировкой `/tmp/rc10-amp-sim.lock`. Exit code 0. Суставы за окно замера не сдвинулись (`0` рад).

## Числа

Критерии не менялись: статика 5 мм, динамика 10 мм. Отдельный порог не предлагается (`suggested_threshold_mm: null`).

Статическая ошибка положения модели Gazebo против TF звена камеры, 4 одинаковых сэмпла: wrist 0.856 мм, J1 0 мм, scene 0 мм. Ориентация J1 расходится на 0.558 град; у wrist и scene ориентация совпала. Оба остатка внутри уже существующего deadband `follow_cameras` (1 мм и около 1.15 град). Deadband не редактировался.

Поверхность кубика 40 мм по `/truth`, только в `tests/perception/live_cameras.py`: 7 видимых проекций, mean 1.69 мм, p50 1.52 мм, p95 2.82 мм, max 2.95 мм. Wrist не видит зелёный и синий кубики. Это не динамика.

Динамика руки: **NOT RUN**. Рука стояла, движение не командовалось. Критерий 10 мм не засчитывается.

FK URDF: Apple `tcp_pose` и `geometry.py` разошлись на 0.0 мм и 0.0 град. Это согласие модели, не калибровка камеры.

Синтетический round-trip проекции: max около `4e-13` мм. Это не калибровка робота.

На отрисованных кадрах centroid одного кубика 4.45 мм от центра бокса. Три разных цвета нашлись отдельно, максимальная ошибка centroid 5.40 мм. Два одинаковых остались двумя id. Соседние одного цвета и clustering, и Apple склеили в один объект `9x4x5 cm`. Повёрнутый прямоугольник: yaw 35.20 град при заданных 35. Стол 0.300 м и 0.450 м оцениваются `estimate_table_z`. Id стабилен на повторе, на шуме глубины 1 мм, после переноса 7 см (reassociate), после отпускания и после сдвига камеры.

Self-filter, `robot_inflate` Apple 0.02 м не менялся. Точки внутри сферы сняты полностью. Точки в 10 мм от пальца тоже сняты полностью. Точки в 60 мм снаружи не сняты. Кубик 30 мм в TCP дал 0 объектов: снято 421 точка робота, `held_from` вернул пустой id. `grip_state == object` здесь только из команды закрытия и показания 0.45, не из облака.

`define_object` и `segment` создали agent id. `forget` оставил 132 вершины collision.

## Не запущено

Движение wrist и J1. Проверка link-mounted датчика на кадре. HTTP на живом мосту. Второй Gazebo.

## Блокеры

Проводка в `server.py`, mount `/opt/ml-amp` в bridge и смысл `forget` для collision описаны в `docs/development/requests/`. Python 3.12 модули импортирует, если pin есть на `PYTHONPATH`. У запущенного bridge этого дерева нет.
