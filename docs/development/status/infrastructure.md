# Infrastructure & Security

Ветка `feature/infrastructure-security`. Живой проект `rc10_amp` не перезапускался. Хостовые sysctl, AppArmor и systemd не менялись. Контейнер `windows` не трогался. OpenRouter не вызывался. Ключи в артефакты не записывались.

`integrated: false`. Соседние ветки не вливались.

## Сделано

Зафиксирован uid процесса в уже запущенном `rc10_amp-amp-agent-1`: pid 1, `python -m rc10_amp.control`, uid `0 0 0 0`. Capability: `CHOWN`, `DAC_OVERRIDE`, `FOWNER`, `FSETID`, `KILL`, `SETGID`, `SETUID`, `SETPCAP`, `NET_BIND_SERVICE`, `NET_ADMIN`, `NET_RAW`, `SYS_CHROOT`, `SYS_ADMIN`, `MKNOD`, `AUDIT_WRITE`, `SETFCAP`. AppArmor `unconfined`, seccomp выключен, `privileged` false. User namespace совпадает с init хоста, сеть общая с `rc10_amp-rc10-1`. Это root на хостовом user namespace, не non-root.

Проверка sandbox вынесена в `tests/security/privilege_matrix.py` и запускается проектом `rc10_amp_infra`, не `rc10_amp`. Самый узкий старт контейнера, при котором bwrap завершился с кодом 0: `cap_drop: ALL`, `cap_add: SETFCAP, SYS_ADMIN`, `apparmor:unconfined`, `seccomp:unconfined`, `no-new-privileges:true`. Процесс при этом uid 0, внутри sandbox euid 0. Патч для интегратора: `docs/development/requests/infrastructure-compose.md`.

`AMP_SANDBOX_UID=65534` при текущих capability даёт `bwrap: loopback: Failed RTM_NEWADDR: Operation not permitted`. Без `SYS_ADMIN` root получает `bwrap: No permissions to create new namespace, likely because the kernel does not allow non-privileged user namespaces.` AppArmor `docker-default` даёт `bwrap: Failed to make / slave: Permission denied`. Seccomp по умолчанию даёт `bwrap: pivot_root: Operation not permitted`. Свежий `/proc` даёт `bwrap: Can't mount proc on /newroot/proc: Operation not permitted`. Bounding set из одного `SYS_ADMIN` даёт `bwrap: setting up uid map: Operation not permitted`.

Наличие bwrap не считается изоляцией. В успешном smoke смонтированы не все файлы контейнера и сеть контейнера из sandbox недостижима. `/proc` внутри нет, поэтому снятие capability внутри sandbox не наблюдалось. `full_isolation` — false.

Сгенерированный код в этом smoke не видит сокет Docker. Ключ API не попадает в окружение, которое AMP пропускает через `filter_env`. Сам bwrap окружение не чистит: прогон без фильтра ключ видит. Нефильтрованный прогон использовал синтетические значения, не файлы `.secrets/`.

Ground-truth топики Gazebo из probe не запрашивались. Контейнер probe был в своём network namespace. Слушатель на его адресе из sandbox получил `Network is unreachable`. Живой агент по-прежнему делит сеть с симулятором; это сеть supervisor, не доказательство, что код внутри bwrap видит ROS.

`redact` в `control.py` не покрывает форму ключа в кавычках и control key. Патч: `docs/development/requests/infrastructure-control-redact.md`. Файл `control.py` не менялся.

OpenRouter не вызывался. Wire в коде и в собранном клиенте Apple — `openai-chat`, путь `/chat/completions`, ключ файла моделей `rc10-openrouter`. Имена `google/gemini-4-argon`, `anthropic/claude-opus-5.5`, `qwen/qwen3.8-flash` в реестр AMP не записываются. Поля reasoning совпали с разделом «Модели» в `ARCHITECTURE.md`: `reasoning_effort: high` для Gemini и Opus, `reasoning.effort: xhigh` для Qwen. Расхождение: верхняя схема в `ARCHITECTURE.md` по-прежнему называет Kimi.

Токен эпизода не открывает `POST /_episode/cancel`. Allowlist в `server.py` — `["_episode"]`, `["_episode", "finish"]` и маршруты `api`, кроме `dashboard`. Живой cancel не отправлялся. Тот же класс отказа для dashboard-маршрута уже проверяет `tests/amp_contract/live.py`, метод `test_isolation`. Статическая проверка allowlist: `tests/security/test_episode_boundary.py`.

## Запущено

| Команда | exit |
| --- | --- |
| `python3 tests/security/test_redact.py` | 0 |
| `python3 tests/security/test_openrouter_wire.py` | 0 |
| `python3 tests/security/test_episode_boundary.py` | 0 |
| `python3 tests/security/privilege_matrix.py` | 0 |

Exit 0 у матрицы значит, что probe-контейнер напечатал JSON. Успех bwrap — поле `bwrap_ran` в `artifacts/infrastructure-security/result.json`, не этот exit.

## Не запущено

Платный вызов OpenRouter. Пересоздание `rc10_amp`. `ros2 topic list` и любой join к `ROS_DOMAIN_ID=87`. Прогон supervisor под новым bounding set. Установка профиля AppArmor и правка sysctl.

## Блокеры

Non-root runtime и non-root sandbox на этом ядре без правки хоста не получены. Ограниченные AppArmor и seccomp тоже не получены: рабочие варианты остаются `unconfined`. Свежий `/proc` не монтируется, поэтому AMP его пропускает и здесь это воспроизведено, а не исправлено.
