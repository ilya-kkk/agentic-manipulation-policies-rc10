# Запрос: pin Apple на PYTHONPATH моста

`compose.yaml` принадлежит интегратору. Образ и compose здесь не менялись. Isaac Sim, CUDA и simulation stack Apple не ставились.

## Зачем

Perception вызывает модули из `/opt/ml-amp` pin `d887c5f2accb258a633cd6d3db308adc677a7a27`. Они импортируются и на Python 3.11 агента, и на Python 3.12.3 хоста, и на Python 3.12.3 контейнера `amp-bridge`, если каталог pin есть в `PYTHONPATH`.

У запущенного bridge этого каталога нет: процесс моста импортировать `amp.perception` не может. Копировать дерево Apple в git этой ветки нельзя.

## Совместимость

Read-only mount `/opt/ml-amp` в сервис `amp-bridge` и `PYTHONPATH`, который добавляет `/opt/ml-amp/src` перед пакетом `amp_ros_bridge`. Образ агента уже содержит pin, его можно не дублировать.

Если mount в bridge нежелателен, процесс моста может звать воркер образа агента:

```text
python3 -m amp_ros_bridge.apple_perception.worker ping
python3 -m amp_ros_bridge.apple_perception.worker table <job.npz>
```

`ping` в образе агента завершился с exit code 0 и вернул тот же pin.

## Patch

Не применять из feature-ветки. Достаточно тома и переменной в `compose.yaml` сервиса `amp-bridge`. `server.py` при этом всё ещё нужно переключить отдельно, запрос `perception-http.md`.

## Тест

Импорт на 3.12 в bridge проверялся временной копией в `/tmp` контейнера, затем копия удалена. Постоянный mount не проверялся, потому что compose не менялся.
