# Frontend & Replay

Ветка `feature/frontend-replay`. `server.py` не менялся. Compose-проект `rc10_amp` не останавливался. Платный LLM не вызывался.

## Сделано

- Кнопка пульта подписана `Stop episode` и вызывает уже существующий `POST /api/stop`. Сервер по-прежнему ходит в `POST /_episode/cancel` своим ключом. Ответ помечается `action: episode_cancel`. Состояние эпизода (`Episode cancelled`, `Episode running`, …) отдельно от фазы задачи.
- Блок Perception показывает revision, freshness и список объектов только из снимка. Пока маршрута нет, на экране «Perception data is absent». Кубы из world file и позы Gazebo в этот блок не попадают.
- История и replay показывают поля `TrialResult`, которые уже лежат в сессии. Пустой вердикт остаётся `not_evaluated` и не красится как успех. `runtime completed` не становится оценкой. Текст события берётся из записи; фразы «модель решила» нет.
- Камеры, разделитель, 3D-сцена, лента, история, replay и экспорт логов сохранены.

## Запущено

- `python3 tests/frontend/test_contract.py -q` — exit 0, 11 тестов.
- `tests/frontend/test_browser.py` через Playwright и системный Chrome — exit 0. Проверены загрузка, три камеры, холст 3D, сдвиг разделителя, Stop (в запросе к заглушке есть `POST /_episode/cancel` и нет `POST /api/stop`), история и метка `not_evaluated` у сессии со статусом `completed`, кадр и событие replay.
- Отдельный просмотр своей страницы против моста `127.0.0.1:8710` без нажатия Stop: три кадра 1280 px, робот и стол на сцене, `Episode running`, `not_evaluated`, «Perception data is absent». Агент на хосте недоступен (`8720` не опубликован), поэтому пилюля была `agent offline`.

## Не запущено

- `tests/frontend/test_perception_route_request.py` — exit 1. Это ожидаемо: в `server.py` нет `GET /api/dashboard/perception`. Патч лежит в `docs/development/requests/frontend-perception-snapshot.md`.
- Stop на живом мосте не нажимался: эпизод был `RUNNING`, отмена прервала бы его. Проверка Stop сделана на локальной заглушке.
- Живой Gazebo для второго прогона не захватывался. Платный прогон модели не делался.

## Блокеры

- Снимок Agent 2 и вердикт Agent 5 в эту ветку не влиты. `integrated: false`.
- Пока интегратор не примет маршрут perception, UI честно показывает отсутствие данных.
