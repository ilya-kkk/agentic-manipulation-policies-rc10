# Архитектура RC10 AMP

Apple AMP зафиксирован на commit `d887c5f2accb258a633cd6d3db308adc677a7a27` репозитория https://github.com/apple-aiml-research/ml-amp. Образ агента клонирует именно этот commit и ставит пакет `amp` без правок. В архиве Ubuntu 24.04 нет Python 3.11, которого требует AMP, поэтому образ берёт его из PPA deadsnakes. Исходники Apple в этом репозитории не лежат.

## Поток

```text
Kimi (Moonshot, OpenAI-compatible)
        |
amp.agents.run  + harness amp1_basic
        |
bubblewrap sandbox, persistent Python, SDK robolab_harness
        |
127.0.0.1:8710  (прокси в контейнере агента)
        |
amp_ros_bridge  (тот же сетевой namespace, что и симуляция)
        |
MoveIt 2 / камеры / TF
        |
RC10 в Gazebo
```

Контейнер симуляции не разделён: Gazebo, ros2_control, MoveIt и мост делят сеть `rc10`, `ROS_DOMAIN_ID=87` и `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. Отдельный контейнер агента не входит в ROS-граф. Сгенерированный код не получает сокет Docker, ключ API и клиент rclpy.

## Что взято из Apple без изменений

Агентный цикл `amp.agents.run`, клиент `openai_chat`, песочница bubblewrap, SDK `src/amp/harnesses/_sdk_amp1_basic/robolab_harness` и справочник `reference.md`. Harness — `amp1_basic`. Перед вызовом `rc10_amp` добавляет в тело запроса поле reasoning, которого у этих id в клиенте Apple нет, и дописывает в конец системного сообщения `agent/rc10_amp/bridge_prompt.md`. Этот текст описывает кадр MoveIt `world`, три камеры RC10 и расширение `free_space`. Исходный промпт AMP не заменяется. Исходники AMP не менялись.

## Эпизод и остановка

`EpisodeManager` хранит состояние эпизода: `READY`, `RUNNING`, `CANCELLING`, `FINISHING`, `FINISHED`, `CANCELLED`, `FAILED`, `STOP_UNCONFIRMED`. `POST /api/stop` — остановка текущей операции, эпизод остаётся `RUNNING`, если суставы замерли. `POST /_episode/cancel` — остановка всего эпизода с пульта. Токен эпизода этот маршрут не открывает. Пока статус `STOP_UNCONFIRMED` или `CANCELLING`, новый эпизод не начинается.

## Что написано здесь

`amp_ros_bridge` отвечает на маршруты, которые этот SDK уже вызывает: наблюдение, кадры, глубина, облако TLF1, pick, FK/IK, check, preview, execute, gripper, home, stop, segment. Пакет `rc10_amp` готовит `episode.json`, `agent_config.json` и файл моделей, дописывает `bridge_prompt.md` в системное сообщение и вызывает `python -m amp.agents.run`.

В `rc10_examples.client.RC10` добавлен необязательный аргумент `use_sim_time`. Его выставляет мост до старта executor, иначе TF симуляции не сходится с кадрами.

## Робот

Корень, в котором заданы позы SDK, — кадр `world` MoveIt, не `base_link`. `base_link` повёрнут на 180° вокруг вертикали, стол стоит в +X мира. Pose7 — `[x, y, z, qw, qx, qy, qz]`, как в Apple. Сообщения ROS хранят кватернион в порядке xyzw.

Суставы `joint_1`…`joint_6`, пределы ±π из URDF. `q_home` — поза SRDF `ready` (`0, -0.45, 0.75, 0, 0.4, 0`), а не CAD-ноль, в котором рука смотрит вертикально вверх. Захват тестовый: пальцы смыкаются по Y фланца, подход вдоль +Z к TCP, полный ход около 0,072 м. Камеры `wrist`, `j1_mount`, `scene` соответствуют `/wrist_camera`, `/j1_camera`, `/camera`. Датчик на звене порождённого робота рисует чистый кадр, поэтому wrist и J1 — модели мира, а `follow_cameras` копирует на них TF звена камеры. Gazebo смотрит вдоль +X этого звена.

## Планирование

`preview` строит одну траекторию MoveIt от текущего состояния до одного TCP-waypoint и не двигает руку. Несколько waypoint в одном вызове отклоняются: у Apple это min-jerk по времени, здесь каждый шаг проходит отдельную проверку коллизий. `execute` повторяет те же waypoint и исполняет сохранённый план, если он ещё свежий по правилам клиента (сцена, старт, 30 с). Иначе план строится заново и сразу проверяется. Выключить проверку коллизий через SDK нельзя: такое поле отвечает 403.

`home` и `gripper` тоже идут через `plan_joints` и `execute_plan`. При закрытии пальцев мост разрешает контакт пальцев только с ближайшим небольшим объектом сцены планирования и присоединяет его. В наблюдение попадает идентификатор объекта, увиденного камерами, а не имя модели Gazebo.

## Восприятие

Глубина читается из ROS как есть. Ноль означает отсутствие измерения, подставлять расстояние мост не стал. Облако собирается обратной проекцией глубины и позы TF на момент кадра. Топик `/camera/points` в этом прогоне не публиковался: издатель `optical_cloud` объявлен как reliable, а сообщений на нём не было. Объекты кластеризуются по облаку над столом. Позы из `/truth/*` агенту не отдаются.

## Модели

`AMP_MODEL` выбирает одну из трёх моделей OpenRouter. Файл эпизода пишет `models.yaml` с wire `openai-chat` и ключом `OPENROUTER_API_KEY`. Имя в реестре AMP не используется: у Gemini и Opus свой wire, а OpenRouter говорит протоколом chat completions, поэтому ключ в файле — `rc10-openrouter`. Уровень reasoning из Figure 5A дописывается в тело запроса: `reasoning_effort: high` для Gemini 4 Argon и Opus 5.5, `reasoning.effort: xhigh` для Qwen (в статье у Flash-Next это режим max).

Цифры статьи, базовый harness: Gemini 4 Argon 85,6%, Opus 5.5 82,8%, Qwen3.8-Flash-Next 64,9%. На OpenRouter нет id Flash-Next; подключён `qwen/qwen3.8-flash`, он принимает изображения и стоит около $0,15 / $0,47 за миллион токенов против $4 / $20 у двух первых. Ключ Kimi Code по-прежнему получает 403 на `chat/completions` и для этих запусков не используется.

## Что не сделано

Профиль Compose `real` не запускает железо. Драйвер RoboPro Python API 1.4.2 не писался. `kernel.apparmor_restrict_unprivileged_userns=1`, и sudo для профиля AppArmor нет. Контейнер агента получает `SYS_ADMIN`, `NET_ADMIN`, `apparmor=unconfined` и `seccomp=unconfined`. С `AMP_SANDBOX_UID=off` bubblewrap изолирует файлы, сеть и pid, а код внутри выполняется от root: переход на uid 65534 отвечает `RTM_NEWADDR: Operation not permitted`. Свежий `/proc` контейнер не монтирует, и AMP обходится без него. Пятнадцать заданий не запускались. Один эпизод на `qwen3.8-flash` дошёл до отчёта: модель посмотрела кадр `scene` и в рассуждении назвала красный, зелёный и синий кубики, затем потратила ходы на пустые вызовы инструмента. Стоимость этого эпизода $0.0065.
