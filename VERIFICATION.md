# Проверка интеграции AMP

Дата прогона: 2026-12-06. Симуляция уже была запущена контейнером `rc10_amp-rc10-1` (Gazebo headless, RViz отдельно). Мост поднят процессом `python3 -u -m amp_ros_bridge.server` внутри этого контейнера, без пересоздания Compose: у работающего контейнера порт 8710 наружу не проброшен, проверка ходила на `127.0.0.1:8710` изнутри.

Apple AMP: commit `d887c5f2accb258a633cd6d3db308adc677a7a27`.

## Сводка

| Критерий | Статус | Факт |
| --- | --- | --- |
| A. Образ агента | PASS | `docker compose build amp-agent` завершился. Внутри: Python 3.11.18, AMP commit `d887c5f2accb258a633cd6d3db308adc677a7a27`, bubblewrap 0.9.0. Полный `compose up` заново не поднимался: симуляция уже работала. |
| B. Камеры | PASS с оговоркой | Три RGB 1280×720 и три глубины отданы мостом. После короткого движения глубина `wrist` и `j1_mount` стала нулевой, кадры серые. `scene` осталась живой. |
| C. MoveIt через мост | PASS | `preview` не сдвинул суставы. Низкая поза отклонена. Поле `disable_collision` получило 403. Один `execute` сдвинул сустав на 0,0735 рад. |
| D. Kimi и цикл AMP | FAIL | Ключ Moonshot отвечает 401. Цикл агента не стартовал. |
| E. Пять заданий × три позы | NOT TESTED | Платный прогон не начинался: ключ не авторизуется. |
| F. Восстановление агентом | NOT TESTED | Нет живой модели. |
| G. Песочница | PASS с оговоркой | С `SYS_ADMIN`, `NET_ADMIN`, `apparmor=unconfined`, `seccomp=unconfined` и `AMP_SANDBOX_UID=off` ядро AMP стартует за 0,43 с. Свежий `/proc` не монтируется. Переход на uid 65534 без профиля AppArmor не проходит. |

## Команды и измерения

Юнит-тест кластеризации, без ROS:

```bash
PYTHONPATH=src/amp_ros_bridge python3 tests/test_perception.py
```

Факт: `perception ok`. Два кластера, красный и синий, плоскость стола отброшена.

Живой мост:

```bash
docker exec rc10_amp-rc10-1 python3 /ws/tests/bridge_live.py
```

Факт, exit 0:

- health, begin, три камеры, суставы `joint_1`…`joint_6`
- RGB и depth для `wrist`, `j1_mount`, `scene`
- после `preview` максимальный уход сустава 0 (порог теста 0,02 рад)
- цель `[0.2, 0, 0.05]` отклонена
- `disable_collision: true` → HTTP 403

Кадры: `artifacts/bridge/scene.png` (1280×720, на снимке стол, три кубика, контейнер, стойка и рука), `artifacts/bridge/wrist.png`, `artifacts/bridge/j1_mount.png`. Два последних в момент сохранения — однородный серый кадр, глубина 0,0. Независимый подписчик увидел то же: `wrist` и `j1_mount` 32FC1, доля конечной глубины 0. У `scene` доля 0,693, луч в центр кадра — 1,708 м, точка pick `[0.484, 0, 0.301]` (крышка стола в модели на z=0,30).

Облако `GET /api/cloud?stride=16&cams=scene,wrist,j1_mount`: TLF1, `per_cam.scene = 2462` точки, wrist и j1 не вошли, потому что глубина была нулевой. Топик `/camera/points` за 8 с не опубликовал ни одного сообщения (`ros2 topic hz`, код 124). Облако поэтому строится из глубины, а не из этого топика.

Движение `tests/motion_probe.py`: TCP был `[0.645, 0.219, 0.582]`. `preview` на 4 см выше вернул `ok` и `plan_id`, суставы не изменились. `execute` этого плана: `max joint change 0.0720 rad`, повторное чтение суставов — 0,0735 рад. Затем `tests/restore_tcp.py` возвращает те же 4 см вниз.

Kimi, без печати ключа:

```text
GET https://api.moonshot.ai/v1/models  -> 401 invalid_authentication_error
GET https://api.moonshot.cn/v1/models  -> 401 invalid_authentication_error
GET https://api.kimi.com/coding/v1/models -> 200, ids include k3, k3-256k, k3.1-pro
POST https://api.kimi.com/coding/v1/chat/completions model=k3 -> 403 permission_denied_error: current subscription has no Kimi Code access
GET/POST https://api.kimi.ai/coding/v1 -> 403 error code 1010
```

Файл ключа Kimi в репозиторий и в логи моста не попадал.

OpenRouter, 2026-12-06, без печати ключа. `GET /api/v1/models` вернул 200 и все три id. Короткий `chat/completions` без потока:

```text
google/gemini-4-argon       reasoning_effort=low  -> pong
anthropic/claude-opus-5.5   reasoning_effort=low  -> pong
qwen/qwen3.8-flash          reasoning.effort=high -> pong
qwen/qwen3.8-flash          reasoning.effort=xhigh -> pong
```

Образ агента:

```bash
docker compose build amp-agent
docker run --rm --entrypoint python rc10_amp-amp-agent -c 'import sys,subprocess; print(sys.version); print(subprocess.check_output(["git","-C","/opt/ml-amp","rev-parse","HEAD"], text=True))'
```

Факт: `3.11.18` и `d887c5f2accb258a633cd6d3db308adc677a7a27`.

Песочница на хосте и в контейнере:

```text
sysctl kernel.apparmor_restrict_unprivileged_userns = 1
bwrap --unshare-user ...  -> setting up uid map: Permission denied
```

Тот же набор плюс `NET_ADMIN` и `AMP_SANDBOX_UID=off` запускает цикл: `kernel.ready` без ошибки, Python из песочницы читает мост. `bwrap` от uid 65534 по-прежнему отвечает `loopback: Failed RTM_NEWADDR: Operation not permitted`, в том числе в privileged-контейнере. Профиль AppArmor не ставился: для него нужен sudo.

## Чего эти прогоны не доказывают

Эпизод `artifacts/episodes/20261206-185739`, модель `qwen/qwen3.8-flash`, 9 ходов, $0.0065. Песочница выполнила Python, кадр `scene` ушёл в модель. В рассуждении она назвала красный, зелёный и синий кубики. Итог — `report`: часть вызовов инструмента пришла с пустым именем, и список цветов отдельной строкой она не напечатала. Рука не двигалась. Пятнадцать заданий не запускались.

Позже датчики на звеньях заменены моделями в мире: `follow_cameras` ставит их в позу `wrist_camera_link` и `j1_camera_link`. Точка крепления wrist сдвинута на 11 см вперёд, корпус камеры стоит позади линзы. 2026-12-06, после движения в позу над столом, мост отдал `wrist` std 32.9 и 892721 пиксель глубины, `j1_mount` std 50.4 и 503119 пикселей, `scene` без регрессии. Кадры больше не однородный серый.
