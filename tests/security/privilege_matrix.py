"""Measure bubblewrap outside Compose project rc10_amp.

Creates project ``rc10_amp_infra`` only. Does not stop or remove rc10_amp or
the container named windows, and does not change host sysctl, AppArmor, or
systemd.
"""

from __future__ import annotations

import json
import os
import re
import socket
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ARTIFACTS = ROOT / "artifacts" / "infrastructure-security"
SANDBOX = ARTIFACTS / "sandbox"
PRIVILEGES = ARTIFACTS / "privileges"
PROJECT = "rc10_amp_infra"
IMAGE = "rc10_amp-amp-agent"
PROTECTED = ("rc10_amp-rc10-1", "rc10_amp-amp-bridge-1", "rc10_amp-amp-agent-1", "rc10_amp-amp-dashboard-1", "windows")
_SK = re.compile(r"sk-[A-Za-z0-9_-]{8,}")

CAP_NAMES = (
    "CHOWN", "DAC_OVERRIDE", "DAC_READ_SEARCH", "FOWNER", "FSETID", "KILL", "SETGID", "SETUID",
    "SETPCAP", "LINUX_IMMUTABLE", "NET_BIND_SERVICE", "NET_BROADCAST", "NET_ADMIN", "NET_RAW",
    "IPC_LOCK", "IPC_OWNER", "SYS_MODULE", "SYS_RAWIO", "SYS_CHROOT", "SYS_PTRACE", "SYS_PACCT",
    "SYS_ADMIN", "SYS_BOOT", "SYS_NICE", "SYS_RESOURCE", "SYS_TIME", "SYS_TTY_CONFIG", "MKNOD",
    "LEASE", "AUDIT_WRITE", "AUDIT_CONTROL", "SETFCAP", "MAC_OVERRIDE", "MAC_ADMIN", "SYSLOG",
    "WAKE_ALARM", "BLOCK_SUSPEND", "AUDIT_READ", "PERFMON", "BPF", "CHECKPOINT_RESTORE",
)

CONFIGS = [
    {"name": "defaults", "user": "0:0"},
    {"name": "user_65534_defaults", "user": "65534:65534"},
    {
        "name": "unconfined_no_extra_caps",
        "user": "0:0",
        "security_opt": ["apparmor:unconfined", "seccomp:unconfined"],
    },
    {"name": "sys_admin_default_security", "user": "0:0", "cap_add": ["SYS_ADMIN"]},
    {
        "name": "sys_admin_apparmor_unconfined",
        "user": "0:0",
        "cap_add": ["SYS_ADMIN"],
        "security_opt": ["apparmor:unconfined"],
    },
    {
        "name": "sys_admin_seccomp_unconfined",
        "user": "0:0",
        "cap_add": ["SYS_ADMIN"],
        "security_opt": ["seccomp:unconfined"],
    },
    {
        "name": "sys_admin_both_unconfined",
        "user": "0:0",
        "cap_add": ["SYS_ADMIN"],
        "security_opt": ["apparmor:unconfined", "seccomp:unconfined"],
    },
    {
        "name": "sys_admin_both_unconfined_no_new_privs",
        "user": "0:0",
        "cap_add": ["SYS_ADMIN"],
        "security_opt": ["apparmor:unconfined", "seccomp:unconfined", "no-new-privileges:true"],
    },
    {
        "name": "sys_admin_net_admin_apparmor_unconfined",
        "user": "0:0",
        "cap_add": ["SYS_ADMIN", "NET_ADMIN"],
        "security_opt": ["apparmor:unconfined"],
    },
    {
        "name": "sys_admin_net_admin_both_unconfined",
        "user": "0:0",
        "cap_add": ["SYS_ADMIN", "NET_ADMIN"],
        "security_opt": ["apparmor:unconfined", "seccomp:unconfined"],
    },
    {
        "name": "current_caps_no_new_privs",
        "user": "0:0",
        "cap_add": ["SYS_ADMIN", "NET_ADMIN"],
        "security_opt": ["apparmor:unconfined", "seccomp:unconfined", "no-new-privileges:true"],
    },
    {
        "name": "cap_drop_all_sys_admin_both_unconfined",
        "user": "0:0",
        "cap_add": ["SYS_ADMIN"],
        "cap_drop": ["ALL"],
        "security_opt": ["apparmor:unconfined", "seccomp:unconfined"],
    },
    {
        "name": "cap_drop_all_sys_admin_setfcap",
        "user": "0:0",
        "cap_add": ["SYS_ADMIN", "SETFCAP"],
        "cap_drop": ["ALL"],
        "security_opt": ["apparmor:unconfined", "seccomp:unconfined"],
    },
    {
        "name": "cap_drop_all_sys_admin_setfcap_no_new_privs",
        "user": "0:0",
        "cap_add": ["SYS_ADMIN", "SETFCAP"],
        "cap_drop": ["ALL"],
        "security_opt": ["apparmor:unconfined", "seccomp:unconfined", "no-new-privileges:true"],
    },
    {
        "name": "cap_drop_all_sys_admin_setuid_setgid",
        "user": "0:0",
        "cap_add": ["SYS_ADMIN", "SETUID", "SETGID"],
        "cap_drop": ["ALL"],
        "security_opt": ["apparmor:unconfined", "seccomp:unconfined"],
    },
    {
        "name": "cap_drop_all_sys_admin_setuid_setgid_chown",
        "user": "0:0",
        "cap_add": ["SYS_ADMIN", "SETUID", "SETGID", "CHOWN", "FOWNER", "DAC_OVERRIDE"],
        "cap_drop": ["ALL"],
        "security_opt": ["apparmor:unconfined", "seccomp:unconfined"],
    },
    {
        "name": "minimal_caps_no_new_privs",
        "user": "0:0",
        "cap_add": ["SYS_ADMIN", "SETUID", "SETGID"],
        "cap_drop": ["ALL"],
        "security_opt": ["apparmor:unconfined", "seccomp:unconfined", "no-new-privileges:true"],
    },
    {
        "name": "user_65534_with_sys_admin_unconfined",
        "user": "65534:65534",
        "cap_add": ["SYS_ADMIN", "NET_ADMIN"],
        "security_opt": ["apparmor:unconfined", "seccomp:unconfined"],
    },
]


def assert_project():
    if PROJECT == "rc10_amp" or not PROJECT.startswith("rc10_amp_infra"):
        raise SystemExit(f"refusing compose project {PROJECT}")


def cli_env() -> dict:
    env = os.environ.copy()
    for name in list(env):
        upper = name.upper()
        if any(word in upper for word in ("KEY", "SECRET", "TOKEN", "PASSWORD", "OPENROUTER")):
            env.pop(name, None)
    env["COMPOSE_PROJECT_NAME"] = PROJECT
    env.pop("COMPOSE_FILE", None)
    env.pop("COMPOSE_PROJECT_DIR", None)
    return env


def run(cmd: list[str], timeout: int = 180, cwd: Path | None = None) -> dict:
    assert_project()
    text = " ".join(cmd)
    if " compose " in f" {text} " and "-p" in cmd:
        project = cmd[cmd.index("-p") + 1]
        if project != PROJECT:
            raise SystemExit(f"refusing compose project {project}")
    for protected in PROTECTED:
        if protected in cmd:
            raise SystemExit(f"refusing command that names {protected}")
    started = time.time()
    try:
        completed = subprocess.run(
            cmd, cwd=str(cwd or ROOT), env=cli_env(), capture_output=True, text=True,
            timeout=timeout, check=False,
        )
        code, out, err = completed.returncode, completed.stdout, completed.stderr
    except subprocess.TimeoutExpired as exc:
        code, out, err = 124, exc.stdout or "", exc.stderr or ""
        if isinstance(out, bytes):
            out = out.decode(errors="replace")
        if isinstance(err, bytes):
            err = err.decode(errors="replace")
    return {
        "cmd": cmd,
        "exit_code": code,
        "stdout": out,
        "stderr": err,
        "seconds": round(time.time() - started, 3),
    }


SYNTHETIC = ("sk-or-v1-" + ("b" * 48), "Cc2_" * 16, "synthetic-not-a-key")


def scrub_text(text: str, secrets: list[str]) -> str:
    for secret in [*secrets, *SYNTHETIC]:
        if secret:
            text = text.replace(secret, "[redacted]")
    return _SK.sub("[redacted]", text)


def load_real_secrets() -> list[str]:
    secrets = []
    for path in (
        Path("/home/user/Documents/ChatGPT/rc10_amp/.secrets/openrouter_api_key"),
        Path("/home/user/Documents/ChatGPT/rc10_amp/.secrets/rc10_control_key"),
        ROOT / ".secrets" / "openrouter_api_key",
        ROOT / ".secrets" / "rc10_control_key",
    ):
        try:
            if path.is_file():
                value = path.read_text(encoding="utf-8").strip()
                if len(value) >= 20:
                    secrets.append(value)
        except OSError:
            continue
    return secrets


def docker_ps() -> list[str]:
    result = run(["docker", "ps", "--format", "{{.Names}}"], timeout=30)
    if result["exit_code"] != 0:
        raise SystemExit(result["stderr"])
    return [line for line in result["stdout"].splitlines() if line]


def require_protected_alive(before: list[str]):
    after = docker_ps()
    missing = [name for name in before if name in PROTECTED and name not in after]
    if missing:
        raise SystemExit(f"protected container disappeared: {missing}")
    return after


def compose_file(cfg: dict) -> Path:
    lines = [
        f"name: {PROJECT}",
        "services:",
        "  probe:",
        f"    image: {IMAGE}",
        "    entrypoint: [python, /opt/probe/inside_probe.py]",
        "    pull_policy: never",
        "    privileged: false",
        f"    user: \"{cfg.get('user', '0:0')}\"",
        "    working_dir: /tmp",
        "    volumes:",
        f"      - {ROOT}/tests/security/inside_probe.py:/opt/probe/inside_probe.py:ro",
        f"      - {ROOT}/agent/rc10_amp:/opt/rc10/rc10_amp:ro",
        "    networks: [probe]",
    ]
    if cfg.get("cap_add"):
        lines.append("    cap_add:")
        lines.extend(f"      - {cap}" for cap in cfg["cap_add"])
    if cfg.get("cap_drop"):
        lines.append("    cap_drop:")
        lines.extend(f"      - {cap}" for cap in cfg["cap_drop"])
    if cfg.get("security_opt"):
        lines.append("    security_opt:")
        lines.extend(f"      - {opt}" for opt in cfg["security_opt"])
    lines.extend([
        "networks:",
        "  probe:",
        f"    name: {PROJECT}_probe",
        "    driver: bridge",
        "",
    ])
    path = SANDBOX / f"{cfg['name']}.compose.yaml"
    path.write_text("\n".join(lines))
    return path


def decode_mask(value: str) -> list[str]:
    try:
        mask = int(value, 16)
    except (TypeError, ValueError):
        return []
    return [name for bit, name in enumerate(CAP_NAMES) if mask & (1 << bit)]


def live_agent() -> dict:
    script = r"""
import json, os
from pathlib import Path
rows = []
for entry in Path("/proc").iterdir():
    if not entry.name.isdigit():
        continue
    try:
        text = (entry / "status").read_text()
        cmd = (entry / "cmdline").read_bytes().replace(b"\x00", b" ").decode(errors="replace").strip()
    except OSError:
        continue
    fields = {}
    for line in text.splitlines():
        if ":" in line:
            key, value = line.split(":", 1)
            fields[key.strip()] = value.strip()
    rows.append({
        "pid": int(entry.name),
        "name": fields.get("Name"),
        "uid": fields.get("Uid"),
        "cap_eff": fields.get("CapEff"),
        "cap_prm": fields.get("CapPrm"),
        "cap_bnd": fields.get("CapBnd"),
        "no_new_privs": fields.get("NoNewPrivs"),
        "seccomp": fields.get("Seccomp"),
        "cmdline": cmd[:200],
    })
ns = {name: os.readlink(f"/proc/1/ns/{name}") for name in ("pid", "mnt", "net", "user", "ipc")}
attr = Path("/proc/1/attr/current").read_text(errors="replace").strip()
print(json.dumps({"processes": rows, "ns": ns, "apparmor": attr}))
"""
    completed = subprocess.run(
        ["docker", "exec", "-i", "rc10_amp-amp-agent-1", "python", "-"],
        input=script, capture_output=True, text=True, timeout=30, check=False,
    )
    payload = json.loads(completed.stdout) if completed.returncode == 0 and completed.stdout.strip() else {}
    for row in payload.get("processes", []):
        row["cap_eff_names"] = decode_mask(row.get("cap_eff", ""))
    inspect = subprocess.run(
        ["docker", "inspect", "rc10_amp-amp-agent-1", "--format",
         "{{.HostConfig.Privileged}} {{json .HostConfig.CapAdd}} {{json .HostConfig.SecurityOpt}} {{.HostConfig.NetworkMode}} {{.Config.User}} {{.State.Pid}}"],
        capture_output=True, text=True, timeout=30, check=False,
    )
    payload["inspect_exit_code"] = inspect.returncode
    payload["inspect"] = inspect.stdout.strip()
    payload["exec_exit_code"] = completed.returncode
    payload["exec_stderr"] = completed.stderr[-500:]
    return payload


def namespace_inodes() -> dict:
    found = {}
    listing = subprocess.run(
        ["docker", "ps", "--format", "{{.Names}} {{.ID}}"],
        capture_output=True, text=True, timeout=30, check=False,
    )
    names = {}
    for line in listing.stdout.splitlines():
        parts = line.split()
        if len(parts) == 2:
            names[parts[0]] = parts[1]
    for name in ("rc10_amp-amp-agent-1", "rc10_amp-rc10-1", "rc10_amp-amp-bridge-1"):
        if name not in names:
            found[name] = {"missing": True}
            continue
        inspected = subprocess.run(
            ["docker", "inspect", name, "--format", "{{.State.Pid}}"],
            capture_output=True, text=True, timeout=30, check=False,
        )
        pid = inspected.stdout.strip()
        item = {"pid": pid, "inspect_exit_code": inspected.returncode}
        if pid.isdigit():
            for kind in ("net", "user", "mnt", "pid"):
                link = Path(f"/proc/{pid}/ns/{kind}")
                try:
                    item[kind] = os.readlink(link)
                except OSError as exc:
                    item[kind] = f"unreadable:{exc.errno}"
        found[name] = item
    try:
        found["host_init_user"] = os.readlink("/proc/1/ns/user")
    except OSError as exc:
        found["host_init_user"] = f"unreadable:{exc.errno}"
    return found


def sysctl_snapshot() -> dict:
    values = {}
    for key in ("kernel.apparmor_restrict_unprivileged_userns", "kernel.unprivileged_userns_clone"):
        completed = subprocess.run(["sysctl", "-n", key], capture_output=True, text=True, timeout=15, check=False)
        values[key] = {
            "exit_code": completed.returncode,
            "value": completed.stdout.strip(),
        }
    return values


def down_project():
    run(["docker", "compose", "-p", PROJECT, "down", "--remove-orphans"], timeout=120)


def one_config(cfg: dict) -> dict:
    path = compose_file(cfg)
    result = run(
        ["docker", "compose", "-p", PROJECT, "--env-file", "/dev/null", "-f", str(path),
         "run", "--rm", "--no-deps", "probe"],
        timeout=180,
    )
    parsed = None
    if result["stdout"].strip():
        try:
            parsed = json.loads(result["stdout"])
        except json.JSONDecodeError:
            parsed = None
    summary = {
        "name": cfg["name"],
        "user": cfg.get("user", "0:0"),
        "cap_add": cfg.get("cap_add", []),
        "cap_drop": cfg.get("cap_drop", []),
        "security_opt": cfg.get("security_opt", []),
        "privileged": False,
        "compose_project": PROJECT,
        "exit_code": result["exit_code"],
        "seconds": result["seconds"],
        "stderr": result["stderr"][-2000:],
        "parsed": parsed is not None,
    }
    if parsed is None:
        summary["stdout_tail"] = result["stdout"][-2000:]
        summary["bwrap_ran"] = False
        summary["error"] = result["stderr"][-2000:] or result["stdout"][-2000:]
    else:
        container = parsed.get("container") or {}
        modes = (parsed.get("bwrap") or {}).get("modes") or {}
        summary["container_uid"] = container.get("uid")
        summary["container_caps"] = container.get("cap_eff_names")
        summary["container_cap_eff"] = container.get("cap_eff")
        summary["apparmor"] = container.get("apparmor")
        summary["seccomp"] = container.get("seccomp")
        summary["no_new_privs"] = container.get("no_new_privs")
        summary["namespaces"] = container.get("namespaces")
        summary["docker_sock_in_container"] = container.get("docker_sock")
        summary["secret_mounts_present"] = container.get("secret_mounts_present")
        launches = {}
        for label, mode in modes.items():
            launch = mode.get("launch") or {}
            launches[label] = {
                "ran": launch.get("ran"),
                "error": launch.get("error"),
                "proc": launch.get("proc"),
                "flags": launch.get("flags"),
            }
        summary["launch"] = launches
        errors = []
        for mode in modes.values():
            for trial in mode.get("trials") or []:
                err = trial.get("error")
                if err and err not in errors:
                    errors.append(err)
        if (parsed.get("bwrap") or {}).get("error"):
            errors.append((parsed.get("bwrap") or {}).get("error"))
        summary["errors"] = errors
        necessity = (parsed.get("bwrap") or {}).get("cap_necessity")
        if necessity:
            summary["cap_necessity"] = {
                "fails_when_dropped": necessity.get("fails_when_dropped"),
                "conjunction_caps": necessity.get("conjunction_caps"),
                "conjunction_ran": necessity.get("conjunction_ran"),
                "conjunction_error": necessity.get("conjunction_error"),
                "conjunction_returncode": necessity.get("conjunction_returncode"),
                "exit_code": necessity.get("exit_code"),
                "error": necessity.get("error"),
            }
        smoke = (parsed.get("bwrap") or {}).get("smoke")
        summary["smoke"] = smoke
        summary["bwrap_ran"] = any(item.get("ran") for item in launches.values())
        summary["full_isolation"] = bool(smoke and smoke.get("full_isolation"))
        summary["wire_error"] = (parsed.get("wire") or {}).get("error")
        if cfg["name"] == "defaults":
            summary["wire"] = parsed.get("wire")
        (SANDBOX / f"{cfg['name']}.json").write_text(json.dumps(parsed, indent=2, sort_keys=True) + "\n")
    (SANDBOX / f"{cfg['name']}.log").write_text(
        json.dumps({
            "cmd": result["cmd"],
            "exit_code": result["exit_code"],
            "seconds": result["seconds"],
            "stderr": result["stderr"],
            "stdout_is_json": parsed is not None,
        }, indent=2) + "\n"
    )
    return summary


def unit_commands() -> list[dict]:
    commands = []
    env = os.environ.copy()
    for name in list(env):
        if any(word in name.upper() for word in ("KEY", "SECRET", "TOKEN", "PASSWORD", "OPENROUTER")):
            env.pop(name, None)
    env["PYTHONPATH"] = str(ROOT / "agent") + os.pathsep + env.get("PYTHONPATH", "")
    for script in (
        "tests/security/test_redact.py",
        "tests/security/test_openrouter_wire.py",
        "tests/security/test_episode_boundary.py",
    ):
        started = time.time()
        completed = subprocess.run(
            [sys.executable, str(ROOT / script)], cwd=str(ROOT), env=env,
            capture_output=True, text=True, timeout=60, check=False,
        )
        commands.append({
            "cmd": [sys.executable, script],
            "exit_code": completed.returncode,
            "seconds": round(time.time() - started, 3),
            "stdout_tail": completed.stdout[-1500:],
            "stderr_tail": completed.stderr[-1500:],
        })
    return commands


def scrub_tree(secrets: list[str]) -> list[str]:
    touched = []
    for path in ARTIFACTS.rglob("*"):
        if not path.is_file():
            continue
        text = path.read_text(errors="replace")
        cleaned = scrub_text(text, secrets)
        if cleaned != text:
            path.write_text(cleaned)
            touched.append(str(path.relative_to(ROOT)))
    return touched


def main():
    assert_project()
    SANDBOX.mkdir(parents=True, exist_ok=True)
    PRIVILEGES.mkdir(parents=True, exist_ok=True)
    before = docker_ps()
    missing = [name for name in PROTECTED if name not in before]
    if missing:
        raise SystemExit(f"expected running containers missing: {missing}")
    before_sysctl = sysctl_snapshot()
    down_project()
    agent = live_agent()
    namespaces = namespace_inodes()
    (PRIVILEGES / "amp-agent.json").write_text(json.dumps({
        "agent": agent,
        "namespaces": namespaces,
        "sysctl_before": before_sysctl,
    }, indent=2) + "\n")
    selected = os.environ.get("RC10_PROBE_ONLY", "")
    chosen = [cfg for cfg in CONFIGS if not selected or cfg["name"] in selected.split(",")]
    if not chosen:
        raise SystemExit(f"no probe config matched {selected}")
    summaries = []
    for cfg in chosen:
        summaries.append(one_config(cfg))
        require_protected_alive(before)
    down_project()
    after = require_protected_alive(before)
    after_sysctl = sysctl_snapshot()
    units = unit_commands()
    succeeded = [item["name"] for item in summaries if item.get("bwrap_ran")]
    fewer = []
    for item in summaries:
        if not item.get("bwrap_ran"):
            continue
        caps = set(item.get("cap_add") or [])
        security = set(item.get("security_opt") or [])
        dropped = "ALL" in set(item.get("cap_drop") or [])
        current = caps == {"SYS_ADMIN", "NET_ADMIN"} and security == {"apparmor:unconfined", "seccomp:unconfined"} and not dropped and item.get("user") == "0:0"
        if not current:
            fewer.append(item["name"])
    result = {
        "project": PROJECT,
        "image": IMAGE,
        "protected_containers_still_running": [name for name in PROTECTED if name in after],
        "sysctl_before": before_sysctl,
        "sysctl_after": after_sysctl,
        "sysctl_unchanged": before_sysctl == after_sysctl,
        "host_changed": False,
        "live_agent_uid_field": next((row.get("uid") for row in agent.get("processes", []) if row.get("pid") == 1), None),
        "live_agent_cap_eff": next((row.get("cap_eff_names") for row in agent.get("processes", []) if row.get("pid") == 1), None),
        "live_agent_apparmor": agent.get("apparmor"),
        "live_agent_privileged_inspect": agent.get("inspect"),
        "network_namespace_shared_with_rc10": (
            namespaces.get("rc10_amp-amp-agent-1", {}).get("net") == namespaces.get("rc10_amp-rc10-1", {}).get("net")
        ),
        "agent_user_namespace_is_host_init": (
            namespaces.get("rc10_amp-amp-agent-1", {}).get("user") == namespaces.get("host_init_user")
        ),
        "configs": [
            {key: value for key, value in item.items() if key != "wire"}
            for item in summaries
        ],
        "bwrap_ran": succeeded,
        "fewer_privileges_than_current_compose": fewer,
        "unit_tests": units,
        "bwrap_present_is_not_isolation": True,
        "non_root_claimed": False,
    }
    wire = next((item.get("wire") for item in summaries if item.get("wire")), None)
    if wire is None and (PRIVILEGES / "wire.json").is_file():
        wire = json.loads((PRIVILEGES / "wire.json").read_text())
    else:
        (PRIVILEGES / "wire.json").write_text(json.dumps(wire, indent=2, sort_keys=True) + "\n")
    if os.environ.get("RC10_PROBE_MERGE") == "1" and (ARTIFACTS / "result.json").is_file():
        previous = json.loads((ARTIFACTS / "result.json").read_text())
        by_name = {item["name"]: item for item in previous.get("configs", [])}
        for item in result["configs"]:
            by_name[item["name"]] = item
        order = [item["name"] for item in previous.get("configs", [])]
        for item in result["configs"]:
            if item["name"] not in order:
                order.append(item["name"])
        result["configs"] = [by_name[name] for name in order]
        result["bwrap_ran"] = [item["name"] for item in result["configs"] if item.get("bwrap_ran")]
        result["fewer_privileges_than_current_compose"] = []
        for item in result["configs"]:
            if not item.get("bwrap_ran"):
                continue
            caps = set(item.get("cap_add") or [])
            security = set(item.get("security_opt") or [])
            dropped = "ALL" in set(item.get("cap_drop") or [])
            current = (
                caps == {"SYS_ADMIN", "NET_ADMIN"}
                and security == {"apparmor:unconfined", "seccomp:unconfined"}
                and not dropped
                and item.get("user") == "0:0"
            )
            if not current:
                result["fewer_privileges_than_current_compose"].append(item["name"])
        if previous.get("unit_tests") and all(item.get("exit_code") == 0 for item in units):
            result["unit_tests"] = units
    secrets = load_real_secrets()
    result["secret_files_consulted_for_scrub"] = bool(secrets)
    result["secret_values_written"] = False
    (ARTIFACTS / "result.json").write_text(json.dumps(result, indent=2) + "\n")
    leaked = scrub_tree(secrets)
    if leaked:
        result["secret_values_written"] = True
        result["scrubbed_files"] = leaked
        (ARTIFACTS / "result.json").write_text(json.dumps(result, indent=2) + "\n")
        scrub_tree(secrets)
    infra_left = [name for name in docker_ps() if name.startswith(PROJECT)]
    if infra_left:
        down_project()
    print(json.dumps({
        "bwrap_ran": succeeded,
        "fewer": fewer,
        "units": [(item["cmd"][-1], item["exit_code"]) for item in units],
        "sysctl_unchanged": result["sysctl_unchanged"],
        "scrubbed": leaked,
    }, indent=2))


if __name__ == "__main__":
    main()
