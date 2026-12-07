# Запрос: меньшие привилегии amp-agent

`compose.yaml` в этой ветке не менялся. Ниже патч только для сервиса `amp-agent`. Живой проект `rc10_amp` не пересоздавался, supervisor под новым bounding set не поднимался.

## Зачем

На ядре `7.0.0-42-generic` при `kernel.apparmor_restrict_unprivileged_userns=1` bubblewrap из образа `rc10_amp-amp-agent` стартует без `NET_ADMIN` и без остальных capability Docker по умолчанию. Bounding set, который прошёл smoke, — `SYS_ADMIN` и `SETFCAP`, плюс `apparmor:unconfined`, `seccomp:unconfined` и `no-new-privileges:true`. Контейнер и код внутри sandbox остаются uid 0.

## Что измерялось

Проект Compose: `rc10_amp_infra`. Образ существующий, без пересборки. Секреты в контейнер не монтировались.

Успешный smoke, лог `artifacts/infrastructure-security/sandbox/cap_drop_all_sys_admin_setfcap_no_new_privs.json`:

- uid контейнера 0, capability только `SYS_ADMIN` и `SETFCAP`, AppArmor `unconfined`, seccomp 0, `NoNewPrivs` 1, `privileged: false`;
- `AMP_SANDBOX_UID=off` (вызов без uid drop): bwrap завершился с кодом 0, `--proc` не использовался, флаг `--size`;
- внутри: euid 0, `/etc/hostname` и `/opt/ml-amp` не видны, сокет Docker не виден, слушатель на сети контейнера недостижим (`Network is unreachable`);
- свежий `/proc` не смонтирован, поэтому CapEff внутри sandbox не прочитан и список чужих процессов не наблюдался.

Тот же bounding set без `no-new-privileges` тоже прошёл: `artifacts/infrastructure-security/sandbox/cap_drop_all_sys_admin_setfcap.json`.

`NET_ADMIN` не нужен и при полном наборе capability по умолчанию: `artifacts/infrastructure-security/sandbox/sys_admin_both_unconfined.json`.

## Что не прошло

Эти варианты не считать достигнутой целью.

| Конфигурация | Ошибка |
| --- | --- |
| Без `SYS_ADMIN`, AppArmor и seccomp по умолчанию, root | `bwrap: No permissions to create new namespace, likely because the kernel does not allow non-privileged user namespaces. See <https://deb.li/bubblewrap> or <file:///usr/share/doc/bubblewrap/README.Debian.gz>.` |
| Без `SYS_ADMIN`, `apparmor:unconfined` и `seccomp:unconfined`, root | `bwrap: loopback: Failed RTM_NEWADDR: Operation not permitted` |
| `SYS_ADMIN`, AppArmor `docker-default` | `bwrap: Failed to make / slave: Permission denied` |
| `SYS_ADMIN`, `apparmor:unconfined`, seccomp по умолчанию | `bwrap: pivot_root: Operation not permitted` |
| `cap_drop: ALL` и только `SYS_ADMIN` | `bwrap: setting up uid map: Operation not permitted` |
| Пользователь контейнера 65534 | эффективных capability нет; `bwrap: loopback: Failed RTM_NEWADDR: Operation not permitted` |
| Текущие capability и `AMP_SANDBOX_UID=65534` | `bwrap: loopback: Failed RTM_NEWADDR: Operation not permitted` |
| `--proc /proc` в рабочей конфигурации | `bwrap: Can't mount proc on /newroot/proc: Operation not permitted` |
| `--disable-userns` | `bwrap: cannot open /proc/sys/user/max_user_namespaces: Read-only file system` |

Сброс effective/permitted до одного `SYS_ADMIN` внутри уже запущенного контейнера с широким bounding set проходил. Контейнер, у которого bounding set с самого начала только `SYS_ADMIN`, не проходил. В патч входит `SETFCAP`, потому что прошёл именно старт контейнера.

## Что патч не делает

`network_mode: service:rc10` не меняется. bwrap на отдельной сети проекта `rc10_amp_infra` стартовал, но supervisor живого агента ходит на `127.0.0.1:8710` и этот процесс не перезапускался. `AMP_SANDBOX_UID` остаётся `off`: переход на 65534 не работает. Это не non-root и не полная изоляция. Наличие bwrap её не даёт.

## Патч

```diff
--- a/compose.yaml
+++ b/compose.yaml
@@ -51,15 +51,19 @@
       context: .
       dockerfile: docker/agent/Dockerfile
     # bubblewrap needs a user namespace and a pivot_root. This kernel blocks
-    # unprivileged user namespaces, and sudo is not available here. These three
-    # options let bwrap create the namespace. AMP then skips a fresh /proc,
-    # which this container refuses, and still isolates mount, pid and net.
+    # unprivileged user namespaces, and sudo is not available here. The bwrap
+    # smoke on 2026-12-07 ran as uid 0 with cap_drop ALL and cap_add SETFCAP
+    # and SYS_ADMIN. NET_ADMIN was not required. A fresh /proc still fails,
+    # and uid 65534 still fails with RTM_NEWADDR. This is not non-root.
+    cap_drop:
+      - ALL
     cap_add:
+      - SETFCAP
       - SYS_ADMIN
-      - NET_ADMIN
     security_opt:
       - apparmor:unconfined
       - seccomp:unconfined
+      - no-new-privileges:true
     network_mode: service:rc10
     depends_on:
       rc10:
```
