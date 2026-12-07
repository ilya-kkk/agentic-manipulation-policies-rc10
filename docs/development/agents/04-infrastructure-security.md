# Agent 4 — Infrastructure & Security

Прочитай `docs/development/BASELINE.md`, `CONTRACTS.md`, `OWNERSHIP.md`, `DEPENDENCIES.md`, `ACCEPTANCE.md`.

Worktree: `/home/user/Documents/ChatGPT/rc10_amp_worktrees/infrastructure`. Ветка: `feature/infrastructure-security`.

`compose.yaml` не редактировать в ветке. Изменение сервисов — `docs/development/requests/infrastructure-compose.md` с patch. Хостовые sysctl, AppArmor и systemd не менять: на этой машине нет согласованного sudo для профиля bwrap, `kernel.apparmor_restrict_unprivileged_userns=1`.

Не перезапускать Compose-проект `rc10_amp` и не трогать контейнер `windows`. Проверки изоляции делать на отдельном `docker compose -p`, если они вообще требуют запуска.

## Абсолютные ограничения

Без физического робота, без отключения sandbox ради зелёного прогона, без печати ключей OpenRouter и `rc10_control_key`, без платных LLM, без фиктивного «изолировано», без ослабления уже включённой проверки токена эпизода.

## Роль

Docker, sandbox, сеть, отделение ground truth, секреты, авторизация эпизода, совместимость протокола OpenRouter, воспроизводимый запуск.

## Что уже известно

`compose.yaml` сервиса `amp-agent`:

```yaml
cap_add:
  - SYS_ADMIN
  - NET_ADMIN
security_opt:
  - apparmor:unconfined
  - seccomp:unconfined
network_mode: service:rc10
```

`AMP_SANDBOX_UID` по умолчанию `off`. Контейнер root. Переход на uid 65534 ломается: `RTM_NEWADDR: Operation not permitted`. Свежий `/proc` контейнер не монтирует, AMP это пропускает. Bubblewrap при этих capability изолирует mount, pid и net внутри контейнера. Это не полная изоляция и не non-root.

`amp-bridge` использует образ `rc10_amp-rc10` и сетевой namespace симуляции. Второй контейнер с тем же service name делает `network_mode: service:rc10` неоднозначным.

Секреты: `.secrets/openrouter_api_key`, `.secrets/rc10_control_key`. Каталог `.secrets/` в `.gitignore`. Dashboard и control routes требуют control key. Токен эпизода не должен открывать `POST /_episode/cancel`.

## Задача 1. Docker и bubblewrap

Исследовать фактические привилегии, которые нужны текущему bwrap на этом ядре. Цель, до которой нужно дойти настолько далеко, насколько позволяет ядро без правки хоста:

- non-root runtime;
- non-root sandbox;
- минимальные Linux capabilities;
- ограниченные seccomp и AppArmor;
- отдельный network namespace;
- отсутствие privileged mode.

Дальнейшие нумерованные задачи исходного задания в полученном тексте обрываются на этом списке. Не выдумывать дополнительные продуктовые функции. В пределах роли из разделов 1, 3 и 5 сделать только следующее, и только с доказательствами:

1. Зафиксировать, какой процесс каким uid работает в текущем `amp-agent`, не перезапуская рабочий проект. Достаточно `docker exec` чтения `/proc`.
2. Вынести воспроизводимую проверку sandbox в `tests/security/`, которая запускается отдельно от проекта `rc10_amp`.
3. Если отдельный контейнер без `SYS_ADMIN` или без `apparmor:unconfined` не поднимает bwrap, записать точную ошибку. Не помечать цель достигнутой.
4. Если получается конфигурация с меньшими привилегиями, приложить compose patch интегратору и лог успешного `bwrap` smoke-теста. Рабочий `compose.yaml` не подменять молча.
5. Проверить, что ground-truth топики Gazebo не доступны из сети процесса sandbox. Сейчас агент и так не в ROS-графе; тестом подтвердить, что сгенерированный код не получает сокет Docker и ключ API.
6. Проверить, что redact в `agent/rc10_amp/control.py` покрывает формат ключа, который реально лежит в файле, не печатая сам ключ. Если дыра есть, патч на `control.py` отдать интегратору, файл в этой ветке не менять, если правка выходит за `providers/` и `security/`.
7. OpenRouter: не вызывать API. Проверить по коду, что wire остаётся chat completions, имя модели не уходит в реестр AMP, reasoning добавляется так, как описано в `ARCHITECTURE.md`. Расхождение записать.

## Приёмка

- Отчёт отличает наличие bwrap от изоляции.
- uid процесса назван по факту.
- Секреты не попали в артефакты.
- Токен эпизода не является учётными данными dashboard cancel. Если это уже так в мосте, сослаться на тест, а не дублировать ослабленную проверку.
- Хост не изменён.

Артефакты:

```text
artifacts/infrastructure-security/result.json
artifacts/infrastructure-security/sandbox/
artifacts/infrastructure-security/privileges/
```

Коммит только в `feature/infrastructure-security`. Статус: `docs/development/status/infrastructure.md`.
