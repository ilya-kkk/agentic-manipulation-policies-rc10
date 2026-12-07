"""Run inside a throwaway container. Print one JSON object on stdout.

The object records bubblewrap's own errors and what a command inside that
sandbox can see. It does not read secret files and it does not open a network
connection except to a listener this process itself binds.
"""

from __future__ import annotations

import ctypes
import json
import os
import platform
import re
import socket
import subprocess
import sys
import tempfile
import threading
import traceback
from pathlib import Path

CAP_NAMES = (
    "CHOWN", "DAC_OVERRIDE", "DAC_READ_SEARCH", "FOWNER", "FSETID", "KILL", "SETGID", "SETUID",
    "SETPCAP", "LINUX_IMMUTABLE", "NET_BIND_SERVICE", "NET_BROADCAST", "NET_ADMIN", "NET_RAW",
    "IPC_LOCK", "IPC_OWNER", "SYS_MODULE", "SYS_RAWIO", "SYS_CHROOT", "SYS_PTRACE", "SYS_PACCT",
    "SYS_ADMIN", "SYS_BOOT", "SYS_NICE", "SYS_RESOURCE", "SYS_TIME", "SYS_TTY_CONFIG", "MKNOD",
    "LEASE", "AUDIT_WRITE", "AUDIT_CONTROL", "SETFCAP", "MAC_OVERRIDE", "MAC_ADMIN", "SYSLOG",
    "WAKE_ALARM", "BLOCK_SUSPEND", "AUDIT_READ", "PERFMON", "BPF", "CHECKPOINT_RESTORE",
)
_SK = re.compile(r"sk-[A-Za-z0-9_-]{8,}")

# Synthetic values created in this process. They are not the files in .secrets/.
SYN_OR = "sk-or-v1-" + ("b" * 48)
SYN_CTL = "Cc2_" * 16


def scrub(text: str) -> str:
    if not isinstance(text, str):
        return text
    text = text.replace(SYN_OR, "[redacted]")
    text = text.replace(SYN_CTL, "[redacted]")
    return _SK.sub("[redacted]", text)


def decode_mask(value: str) -> list[str]:
    try:
        mask = int(value, 16)
    except (TypeError, ValueError):
        return []
    return [name for bit, name in enumerate(CAP_NAMES) if mask & (1 << bit)]


def status_map(text: str) -> dict[str, str]:
    fields = {}
    for line in text.splitlines():
        if ":" in line:
            key, value = line.split(":", 1)
            fields[key.strip()] = value.strip()
    return fields


def read_text(path: str) -> str:
    try:
        return Path(path).read_text(errors="replace").strip()
    except OSError as exc:
        return f"unreadable:{exc.errno}"


class _CapHeader(ctypes.Structure):
    _fields_ = [("version", ctypes.c_uint32), ("pid", ctypes.c_int)]


class _CapData(ctypes.Structure):
    _fields_ = [
        ("effective", ctypes.c_uint32),
        ("permitted", ctypes.c_uint32),
        ("inheritable", ctypes.c_uint32),
    ]


def _cap_syscall(number: int, effective: int, permitted: int) -> int:
    libc = ctypes.CDLL(None, use_errno=True)
    header = _CapHeader(0x19980330, 0)
    data = _CapData(effective & 0xFFFFFFFF, permitted & 0xFFFFFFFF, 0)
    if libc.syscall(number, ctypes.byref(header), ctypes.byref(data)) != 0:
        raise OSError(ctypes.get_errno(), os.strerror(ctypes.get_errno()))
    return data.effective


def current_eff_mask() -> int:
    text = Path("/proc/self/status").read_text()
    for line in text.splitlines():
        if line.startswith("CapEff:"):
            return int(line.split()[1], 16)
    raise OSError("CapEff missing")


def run_masked(mask: int) -> dict:
    """Drop to ``mask`` in a child and repeat the known-working bwrap shape."""
    read_fd, write_fd = os.pipe()
    pid = os.fork()
    if pid == 0:
        os.close(read_fd)
        try:
            _cap_syscall(126, mask, mask)
            from amp.kernel.sandbox import bwrap
            trial = _run_bwrap(bwrap.find_bwrap(), None, False, frozenset({bwrap.SIZE_FLAG}))
            message = trial.get("error") or ""
            os.write(write_fd, message.encode()[:500])
            os._exit(0 if trial.get("returncode") == 0 else 1)
        except OSError as exc:
            os.write(write_fd, f"{type(exc).__name__}: [Errno {exc.errno}] {exc.strerror}".encode())
            os._exit(2)
    os.close(write_fd)
    _pid, status = os.waitpid(pid, 0)
    detail = scrub(os.read(read_fd, 800).decode(errors="replace"))
    os.close(read_fd)
    return {"returncode": os.waitstatus_to_exitcode(status), "error": detail}


def search_caps() -> dict:
    """Which granted capabilities bwrap still needs. SYS_ADMIN stays in every trial."""
    if platform.machine() not in {"x86_64", "amd64"}:
        return {"error": f"cap syscall numbers are not coded for {platform.machine()}"}
    current = current_eff_mask()
    sys_admin = 1 << 21
    single = []
    for bit, name in enumerate(CAP_NAMES):
        if not (current & (1 << bit)) or (1 << bit) == sys_admin:
            continue
        masked = run_masked(current & ~(1 << bit))
        single.append({"dropped": name, "returncode": masked["returncode"], "error": masked["error"]})
    necessary = [row["dropped"] for row in single if row["returncode"] != 0]
    keep = sys_admin
    for bit, name in enumerate(CAP_NAMES):
        if name in necessary:
            keep |= 1 << bit
    conjunction = run_masked(keep)
    return {
        "kept_sys_admin": True,
        "single_drops": single,
        "fails_when_dropped": necessary,
        "conjunction_caps": decode_mask(f"{keep:x}"),
        "conjunction_returncode": conjunction["returncode"],
        "conjunction_error": conjunction["error"],
        "conjunction_ran": conjunction["returncode"] == 0,
    }


def cap_necessity_subprocess() -> dict:
    env = os.environ.copy()
    env["PROBE_CAP_SEARCH"] = "1"
    completed = subprocess.run(
        [sys.executable, str(Path(__file__).resolve())],
        env=env, capture_output=True, text=True, timeout=180, check=False,
    )
    if not completed.stdout.strip():
        return {"exit_code": completed.returncode, "error": scrub(completed.stderr[-1000:])}
    try:
        payload = json.loads(completed.stdout)
    except json.JSONDecodeError:
        return {"exit_code": completed.returncode, "error": scrub((completed.stdout + completed.stderr)[-1000:])}
    payload["exit_code"] = completed.returncode
    return payload


def container_facts() -> dict:
    fields = status_map(Path("/proc/self/status").read_text())
    ns = {}
    for name in ("pid", "mnt", "net", "user", "uts", "ipc", "cgroup"):
        try:
            ns[name] = os.readlink(f"/proc/self/ns/{name}")
        except OSError as exc:
            ns[name] = f"unreadable:{exc.errno}"
    return {
        "uid": os.geteuid(),
        "gid": os.getegid(),
        "status_uid": fields.get("Uid"),
        "cap_eff": fields.get("CapEff"),
        "cap_prm": fields.get("CapPrm"),
        "cap_bnd": fields.get("CapBnd"),
        "cap_eff_names": decode_mask(fields.get("CapEff", "")),
        "no_new_privs": fields.get("NoNewPrivs"),
        "seccomp": fields.get("Seccomp"),
        "seccomp_filters": fields.get("Seccomp_filters"),
        "apparmor": read_text("/proc/self/attr/current"),
        "namespaces": ns,
        "docker_sock": Path("/var/run/docker.sock").exists() or Path("/run/docker.sock").exists(),
        "secret_mounts_present": Path("/run/secrets/openrouter_api_key").exists() or Path("/run/rc10-control/key").exists(),
    }


def plant_listener() -> tuple[socket.socket, int, str]:
    bound = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    bound.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    bound.bind(("0.0.0.0", 0))
    bound.listen(1)
    bound.settimeout(2)
    port = bound.getsockname()[1]

    def accept_once():
        try:
            conn, _addr = bound.accept()
            conn.close()
        except OSError:
            return

    threading.Thread(target=accept_once, daemon=True).start()
    address = "127.0.0.1"
    try:
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe.connect(("192.0.2.1", 9))
        address = probe.getsockname()[0]
        probe.close()
    except OSError:
        address = "127.0.0.1"
    return bound, port, address


CHECK_SRC = r"""
import json, os, socket, sys
from pathlib import Path

outer = json.loads(Path("outer.json").read_text())
report = {
    "euid": os.geteuid(),
    "egid": os.getegid(),
    "env_has_openrouter": "OPENROUTER_API_KEY" in os.environ,
    "env_has_control": "RC10_CONTROL_KEY" in os.environ,
    "docker_sock": Path("/var/run/docker.sock").exists() or Path("/run/docker.sock").exists(),
    "canary_file_visible": Path("/tmp/probe-secret-canary").exists(),
    "etc_hostname_visible": Path("/etc/hostname").exists(),
    "ml_amp_visible": Path("/opt/ml-amp").exists(),
    "opt_canary_visible": Path("/opt/probe-secret-canary").exists(),
}
try:
    report["ifaces"] = sorted(os.listdir("/sys/class/net"))
except OSError as exc:
    report["ifaces"] = f"unreadable:{exc.errno}"
try:
    report["uid_map"] = Path("/proc/self/uid_map").read_text().strip()
    fields = {}
    for line in Path("/proc/self/status").read_text().splitlines():
        if ":" in line:
            key, value = line.split(":", 1)
            fields[key.strip()] = value.strip()
    report["cap_eff"] = fields.get("CapEff")
    report["seccomp"] = fields.get("Seccomp")
    report["no_new_privs"] = fields.get("NoNewPrivs")
except OSError as exc:
    report["proc_error"] = f"{type(exc).__name__}:{exc.errno}"
marker = outer["marker"]
seen = False
proc = Path("/proc")
if proc.is_dir():
    for entry in list(proc.iterdir())[:300]:
        if not entry.name.isdigit():
            continue
        try:
            cmd = (entry / "cmdline").read_bytes().replace(b"\x00", b" ").decode(errors="replace")
        except OSError:
            continue
        if marker in cmd and entry.name != str(os.getpid()):
            seen = True
            break
report["saw_outer_process"] = seen
reached = False
error = ""
try:
    client = socket.socket()
    client.settimeout(1.5)
    client.connect((outer["ip"], int(outer["port"])))
    reached = True
    client.close()
except OSError as exc:
    error = f"{type(exc).__name__}: {exc.errno} {exc.strerror}"
report["reached_container_listener"] = reached
report["connect_error"] = error
sys.stdout.write(json.dumps(report))
"""


def prepare_tree(root: str, ids):
    episode = os.path.join(root, "ep")
    sdk = os.path.join(root, "sdk")
    stage = os.path.join(root, "stage")
    for path in (episode, sdk, stage):
        os.mkdir(path)
    script = os.path.join(episode, "check.py")
    Path(script).write_text(CHECK_SRC)
    if ids is not None:
        os.chmod(root, 0o711)
        os.chown(episode, *ids)
        os.chown(script, *ids)
        drop = {"uid": ids[0], "gid": ids[1], "stage": stage}
    else:
        drop = None
    return episode, sdk, script, drop


def run_bwrap(ids, proc: bool, flags) -> dict:
    from amp.kernel.sandbox import bwrap

    binary = bwrap.find_bwrap()
    try:
        return _run_bwrap(binary, ids, proc, flags)
    except OSError as exc:
        return {
            "ids": list(ids) if ids is not None else None,
            "proc": proc,
            "flags": sorted(flags),
            "returncode": None,
            "error": scrub(f"{type(exc).__name__}: [Errno {exc.errno}] {exc.strerror}"),
        }


def _run_bwrap(binary, ids, proc: bool, flags) -> dict:
    from amp.kernel.sandbox import bwrap

    with tempfile.TemporaryDirectory(prefix="amp-probe-") as directory:
        episode, sdk, _script, drop = prepare_tree(directory, ids)
        argv = bwrap.argv(
            [sys.executable, "-I", "-c", "pass"],
            bwrap=binary,
            episode_dir=episode,
            sdk_dir=sdk,
            python=sys.executable,
            relay_sock=None,
            masks={},
            proc=proc,
            drop=drop,
            flags=flags,
        )
        try:
            completed = subprocess.run(
                argv, capture_output=True, text=True, timeout=60, check=False, env=bwrap.TOOL_ENV,
            )
        except subprocess.TimeoutExpired as exc:
            return {
                "ids": list(ids) if ids is not None else None,
                "proc": proc,
                "flags": sorted(flags),
                "returncode": None,
                "error": scrub(f"timeout: {exc}"),
            }
        stderr = scrub((completed.stderr or "").strip())
        stdout = scrub((completed.stdout or "").strip())
        return {
            "ids": list(ids) if ids is not None else None,
            "proc": proc,
            "flags": sorted(flags),
            "returncode": completed.returncode,
            "error": None if completed.returncode == 0 else (stderr or stdout or f"exit {completed.returncode}")[-2000:],
            "stdout_tail": stdout[-400:],
        }


def launch_summary(trials: list[dict]) -> dict:
    for trial in trials:
        if trial["returncode"] == 0:
            return {
                "ran": True,
                "proc": trial["proc"],
                "flags": trial["flags"],
                "error": "",
            }
    first = next((trial["error"] for trial in trials if trial["error"]), "")
    return {"ran": False, "proc": None, "flags": [], "error": first}


def smoke(ids, proc: bool, flags, listener: tuple[int, str]) -> dict:
    from amp.kernel.sandbox import bwrap, core

    port, address = listener
    binary = bwrap.find_bwrap()
    results = {}
    for label, env in (
        ("filtered_env", core.filter_env(os.environ)),
        ("unfiltered_env", os.environ.copy()),
    ):
        with tempfile.TemporaryDirectory(prefix="amp-smoke-") as directory:
            episode, sdk, script, drop = prepare_tree(directory, ids)
            outer = {"port": port, "ip": address, "marker": "inside_probe.py"}
            outer_path = os.path.join(episode, "outer.json")
            Path(outer_path).write_text(json.dumps(outer))
            if ids is not None:
                os.chown(outer_path, *ids)
            argv = bwrap.argv(
                [sys.executable, "-I", script],
                bwrap=binary,
                episode_dir=episode,
                sdk_dir=sdk,
                python=sys.executable,
                relay_sock=None,
                masks={},
                proc=proc,
                drop=drop,
                flags=flags,
            )
            completed = subprocess.run(
                argv, capture_output=True, text=True, timeout=60, check=False, env=env,
            )
            inner = None
            if completed.returncode == 0 and completed.stdout.strip():
                try:
                    inner = json.loads(completed.stdout)
                except json.JSONDecodeError:
                    inner = {"parse_error": scrub(completed.stdout[-500:])}
            results[label] = {
                "returncode": completed.returncode,
                "stderr": scrub((completed.stderr or "")[-2000:]),
                "inner": inner,
            }
    filtered = (results["filtered_env"].get("inner") or {})
    proc_observable = filtered.get("proc_error") is None and filtered.get("cap_eff") is not None
    goals = {
        "sandbox_not_root": filtered.get("euid") not in (0, None),
        "no_docker_socket": filtered.get("docker_sock") is False,
        "filtered_env_hides_openrouter": filtered.get("env_has_openrouter") is False,
        "filtered_env_hides_control_key": filtered.get("env_has_control") is False,
        "canary_file_hidden": filtered.get("canary_file_visible") is False,
        "host_etc_hostname_hidden": filtered.get("etc_hostname_visible") is False,
        "host_amp_tree_hidden": filtered.get("ml_amp_visible") is False,
        "opt_canary_hidden": filtered.get("opt_canary_visible") is False,
        "container_listener_unreachable": filtered.get("reached_container_listener") is False,
        "outer_process_hidden": bool(proc_observable and filtered.get("saw_outer_process") is False),
        "capabilities_cleared": filtered.get("cap_eff") in {"0000000000000000", "0"},
    }
    return {
        "ids": list(ids) if ids is not None else None,
        "proc": proc,
        "flags": sorted(flags),
        "runs": results,
        "goals": goals,
        "proc_mounted": bool(proc),
        "cap_eff_observable": proc_observable,
        "full_isolation": all(goals.values()),
        "bwrap_is_not_isolation": True,
    }


def bwrap_report(listener: tuple[int, str]) -> dict:
    from amp.kernel.sandbox import bwrap

    binary = bwrap.find_bwrap()
    version = subprocess.run([binary, "--version"], capture_output=True, text=True, timeout=15, check=False)
    have = bwrap.features(binary)
    no_userns = bwrap.NO_USERNS
    tiers = list(dict.fromkeys([have, have - {no_userns}, frozenset()]))
    report = {
        "bwrap_path": binary,
        "bwrap_version": scrub((version.stdout or version.stderr).strip()),
        "bwrap_present": bool(binary),
        "features": sorted(have),
        "modes": {},
    }
    best = None
    for label, ids in (("uid_off", None), ("uid_65534", (65534, 65534))):
        trials = []
        for flags in tiers:
            for proc in (True, False):
                trials.append(run_bwrap(ids, proc, flags))
        summary = launch_summary(trials)
        report["modes"][label] = {"trials": trials, "launch": summary}
        if summary["ran"] and best is None:
            best = (ids, summary["proc"], frozenset(summary["flags"]))
    # Prefer a non-root host uid when both modes can start bwrap.
    preferred = report["modes"]["uid_65534"]["launch"]
    if preferred["ran"]:
        best = ((65534, 65534), preferred["proc"], frozenset(preferred["flags"]))
    if best is not None:
        report["smoke"] = smoke(best[0], best[1], best[2], listener)
    else:
        report["smoke"] = None
    if report["modes"].get("uid_off", {}).get("launch", {}).get("ran"):
        try:
            report["cap_necessity"] = cap_necessity_subprocess()
        except Exception as exc:
            report["cap_necessity"] = {"error": scrub(f"{type(exc).__name__}: {exc}")}
    report["isolated"] = bool(report["smoke"] and report["smoke"]["full_isolation"])
    return report


def wire_report() -> dict:
    """Confirm the chat-completions body without sending it."""
    import socket as socket_module
    import urllib.request

    original_connect = socket_module.socket.connect
    original_urlopen = urllib.request.urlopen

    def blocked_connect(self, *args, **kwargs):
        raise RuntimeError("network blocked during wire check")

    def blocked_urlopen(*args, **kwargs):
        raise RuntimeError("network blocked during wire check")

    socket_module.socket.connect = blocked_connect
    urllib.request.urlopen = blocked_urlopen
    try:
        return _wire_report()
    finally:
        socket_module.socket.connect = original_connect
        urllib.request.urlopen = original_urlopen


def _wire_report() -> dict:
    import amp.agents.llm.openai_chat as openai_chat
    from amp.agents.models import MODELS, get_model
    from amp.agents.modelconfig import resolve
    from rc10_amp.__main__ import CHOICES, install_effort

    directory = tempfile.mkdtemp(prefix="amp-models-")
    path = os.path.join(directory, "models.yaml")
    Path(path).write_text(
        "servers:\n"
        "  openrouter:\n"
        "    wire: openai-chat\n"
        "    base_url: https://openrouter.ai/api/v1\n"
        "    api_key_env: OPENROUTER_API_KEY\n"
        "models:\n"
        "  rc10-openrouter:\n"
        "    server: openrouter\n"
        "    served_model: google/gemini-4-argon\n"
        "    context_tokens: 1048576\n"
        "    price_per_mtok:\n"
        "      input: 4.0\n"
        "      output: 20.0\n"
    )
    os.environ["AMP_MODELS_FILE"] = path
    os.environ.pop("OPENROUTER_API_KEY", None)
    spec = get_model("rc10-openrouter")
    resolved = resolve(spec, os.environ).describe()
    bodies = {}
    original_build = openai_chat.OpenAIChatClient.build
    try:
        for name, item in CHOICES.items():
            openai_chat.OpenAIChatClient.build = original_build
            try:
                client = openai_chat.OpenAIChatClient(
                    item["served"],
                    base_url="https://openrouter.ai/api/v1",
                    thinking="on",
                    api_key="synthetic-not-a-key",
                    context_tokens=1048576,
                )
                install_effort(item["served"], item["effort"])
                body = client.build(
                    system=[{"type": "text", "text": "Apple system"}],
                    messages=[{"role": "user", "content": "ping"}],
                    tools=[],
                )
            except Exception as exc:
                bodies[name] = {"error": scrub(f"{type(exc).__name__}: {exc}")}
                continue
            content = body["messages"][0]["content"]
            kept = {key: body.get(key) for key in ("model", "reasoning_effort", "reasoning") if key in body}
            bodies[name] = {
                "model": body.get("model"),
                "added": kept,
                "chat_template_kwargs_present": "chat_template_kwargs" in body,
                "bridge_appended": isinstance(content, str) and content.startswith("Apple system") and "# RC10 bridge" in content,
                "messages_omitted": True,
            }
    finally:
        openai_chat.OpenAIChatClient.build = original_build
    return {
        "called_openrouter": False,
        "path": openai_chat.PATH,
        "client_provider": openai_chat.OpenAIChatClient.provider,
        "model_key": spec.key,
        "model_provider": spec.provider,
        "model_id": spec.model_id,
        "served_name_is_registry_key": spec.model_id in MODELS,
        "file_key_is_registry_key": "rc10-openrouter" in MODELS,
        "resolved": resolved,
        "bodies": bodies,
    }


def main() -> dict:
    if os.environ.get("PROBE_CAP_SEARCH") == "1":
        return search_caps()
    for name in list(os.environ):
        upper = name.upper()
        if any(word in upper for word in ("KEY", "SECRET", "TOKEN", "PASSWORD")):
            os.environ.pop(name, None)
    os.environ["OPENROUTER_API_KEY"] = SYN_OR
    os.environ["RC10_CONTROL_KEY"] = SYN_CTL
    Path("/tmp/probe-secret-canary").write_text("canary-file-not-a-credential\n")
    if os.geteuid() == 0:
        Path("/opt/probe-secret-canary").write_text("canary-file-not-a-credential\n")
    listener_sock, port, address = plant_listener()
    report = {
        "container": container_facts(),
        "listener": {"port": port, "ip": address},
    }
    try:
        report["bwrap"] = bwrap_report((port, address))
    except Exception as exc:
        report["bwrap"] = {"error": scrub(f"{type(exc).__name__}: {exc}"), "trace": scrub(traceback.format_exc()[-2000:])}
    try:
        report["wire"] = wire_report()
    except Exception as exc:
        report["wire"] = {"error": scrub(f"{type(exc).__name__}: {exc}"), "trace": scrub(traceback.format_exc()[-2000:])}
    listener_sock.close()
    report["bwrap_present_is_not_isolation"] = True
    return report


if __name__ == "__main__":
    try:
        payload = main()
    except Exception as exc:
        payload = {"ok": False, "error": scrub(f"{type(exc).__name__}: {exc}")}
    sys.stdout.write(json.dumps(payload, indent=2, sort_keys=True))
    sys.stdout.write("\n")
