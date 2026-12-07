# Evaluation

Ветка `feature/evaluation`. Соседние типы не влиты: `integrated: false`.

## Сделано

Пакет `rc10_evals` и `tests/evaluation`.

`TrialResult` хранит `runtime_status` и `evaluation_result` раздельно. Вердикт считает `independent_verdict` по измерениям. Отчёт агента только записывается.

Сцена одна: `bin-transfer`, пять фиксированных seed. Позы сброса читают reset и проверка журнала. Исполнителю уходит идентификатор сцены, seed, имя предмета и текст задачи.

Reset подтверждается измерением до старта. Нет измерения или поза не совпала с описанием — испытание не стартует, результат `not_evaluated`, категория `scene_not_reset`. Команда позы после `seal()` отвергается.

Метрики, пороги записаны до прогона:

- внутренний объём контейнера по моделям `bin_*`: x 0.535–0.745 м, y 0.175–0.385 м, z 0.32–0.37 м;
- куб 0.04 м внутри, если самый дальний угол выходит не больше чем на `max_outside_m` 0.005 м;
- предмет ещё в захвате, если зазор пальцев в полосе 0.015–0.055 м и центр не дальше 0.04 м от TCP. Открытый или пустой зазор означает, что этот куб не удерживается. Нет зазора — величина неизвестна, PASS из этого не следует.

Журнал попытки принимается как сырые позы. Поля `success`, `evaluation_result`, `in_container` игнорируются. Отсутствующий журнал не становится успехом.

Скриптованное движение лежит в `rc10_evals/scripted.py` и берёт позицию из сенсорного списка. В пакет агента оно не экспортируется. На записанные пять слотов оно не запускалось.

## Запущено

- `PYTHONPATH=. python3 -m unittest discover -s tests/evaluation -t tests/evaluation` — exit code 0, 72 теста.
- `PYTHONPATH=. python3 -m rc10_evals --model-configuration scripted-sdk --output artifacts/evaluation/trials --preflight artifacts/evaluation/preflight.json` — exit code 0. Этот код означает, что файлы слотов записаны. Это не `evaluation_result`.

Пять записей `attempt-001.json`: seed 1–5, `runtime_status=not_started`, `evaluation_result=not_evaluated`. Категории: `scene_not_reset`, `runtime_incomplete`, `not_evaluated`.

## Не запущено

Пять физических переносов не выполнялись. Второй Gazebo не стартовал.

Измерение на момент прогона: `rc10_amp-rc10-1` уже работает (`Up 7 hours (unhealthy)`, около 2844342091 байт), swap занят 4308484096 байт из 8589930496, MemAvailable 10655100928 байт. `/tmp/rc10-amp-sim.lock` не было и файл не создавался. Отдельный домен для живого прогона был бы `ROS_DOMAIN_ID=91`, `GZ_PARTITION` с префиксом `rc10_eval_`, не домен 87 и не раздел `rc10`.

`docker compose down` для проекта `rc10_amp` не вызывался. Контейнер `windows` не трогался.

Оригинальный SDK не вызывался. Каталога `artifacts/manipulation/pick-place-trials` нет. Платный LLM не вызывался.

## Блокеры

Нет журнала попыток ветки manipulation и нет отдельного симулятора, на котором reset можно подтвердить измерением. Пока этого нет, слоты остаются `not_evaluated`.
