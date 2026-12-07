"""Decide whether a second simulator may start. This module does not start one."""

from __future__ import annotations

import json
import os
import re
import subprocess
from dataclasses import dataclass
from pathlib import Path

from rc10_evals.gazebo import SEPARATE_DOMAIN_ID, SEPARATE_PARTITION_PREFIX


LOCK_PATH = Path("/tmp/rc10-amp-sim.lock")
COMPOSE_PROJECT = "rc10_amp"
SIMULATOR_CONTAINER = "rc10_amp-rc10-1"
_MEM_RE = re.compile(r"([0-9.]+)\s*([KMG]i?B)")
_MEM_SCALE = {
    "B": 1,
    "KB": 1000,
    "KIB": 1024,
    "MB": 1000**2,
    "MIB": 1024**2,
    "GB": 1000**3,
    "GIB": 1024**3,
}


@dataclass(frozen=True)
class HostSnapshot:
    mem_available_bytes: int
    swap_total_bytes: int
    swap_free_bytes: int
    simulator_running: bool
    simulator_status: str | None
    simulator_memory_bytes: int | None
    lock_held: bool
    lock_holder: str | None
    docker_error: str | None = None

    @property
    def swap_used_bytes(self) -> int:
        return max(0, self.swap_total_bytes - self.swap_free_bytes)


@dataclass(frozen=True)
class PreflightDecision:
    launch: bool
    started: bool
    reasons: tuple[str, ...]
    planned_ros_domain_id: str
    planned_gz_partition_prefix: str
    lock_path: str
    commands: tuple[str, ...]

    def summary(self) -> str:
        return "; ".join(self.reasons)


def decide(snapshot: HostSnapshot) -> PreflightDecision:
    reasons = []
    if snapshot.docker_error:
        reasons.append(f"docker status could not be read: {snapshot.docker_error}")
    if snapshot.lock_held:
        reasons.append("sim lock is held; it was not overridden")
    if snapshot.simulator_running and snapshot.swap_used_bytes > 0:
        reasons.append(
            "rc10_amp simulator is already running and the host is already using swap "
            f"({snapshot.swap_used_bytes} bytes); a second Gazebo Harmonic was not started"
        )
    headroom = (snapshot.simulator_memory_bytes or 0) + 2 * 1024**3
    if snapshot.simulator_running and snapshot.mem_available_bytes < headroom:
        reasons.append(
            "available memory is below the running simulator size plus 2 GiB "
            f"({snapshot.mem_available_bytes} < {headroom})"
        )
    if not reasons:
        reasons.append(
            "no resource conflict was recorded, and this command still does not launch Gazebo"
        )
    return PreflightDecision(
        launch=False,
        started=False,
        reasons=tuple(reasons),
        planned_ros_domain_id=SEPARATE_DOMAIN_ID,
        planned_gz_partition_prefix=SEPARATE_PARTITION_PREFIX,
        lock_path=str(LOCK_PATH),
        commands=(),
    )


def read_meminfo(path: Path = Path("/proc/meminfo")) -> dict[str, int]:
    values = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        key, rest = line.split(":", 1)
        values[key] = int(rest.strip().split()[0]) * 1024
    return values


def parse_mem(text: str) -> int | None:
    match = _MEM_RE.search(text.replace(" ", ""))
    if not match:
        return None
    scale = _MEM_SCALE.get(match.group(2).upper())
    if scale is None:
        return None
    return int(float(match.group(1)) * scale)


def probe_lock(path: Path = LOCK_PATH) -> tuple[bool, str | None]:
    if not path.exists():
        return False, None
    import fcntl

    handle = path.open("r+")
    try:
        fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        handle.seek(0)
        holder = handle.read()
        return True, holder or None
    else:
        fcntl.flock(handle.fileno(), fcntl.LOCK_UN)
        return False, None
    finally:
        handle.close()


def capture_host(runner=None, lock_path: Path = LOCK_PATH, meminfo_path: Path = Path("/proc/meminfo")) -> tuple[HostSnapshot, tuple[str, ...]]:
    run = runner if runner is not None else subprocess.run
    ps_argv = ["docker", "ps", "--format", "{{.Names}}\t{{.Status}}"]
    stats_argv = ["docker", "stats", "--no-stream", "--format", "{{.MemUsage}}", SIMULATOR_CONTAINER]
    commands = [" ".join(ps_argv)]
    docker_error = None
    try:
        listed = run(ps_argv, capture_output=True, text=True, timeout=20, check=False)
    except (OSError, subprocess.TimeoutExpired) as exc:
        listed = None
        docker_error = str(exc)
    status = None
    running = False
    if listed is not None:
        if listed.returncode != 0:
            docker_error = (listed.stderr or listed.stdout or "docker ps failed").strip()
        else:
            for line in listed.stdout.splitlines():
                container, _, rest = line.partition("\t")
                if container == SIMULATOR_CONTAINER:
                    running = True
                    status = rest.strip()
    memory = None
    if running:
        commands.append(" ".join(stats_argv))
        try:
            stats = run(stats_argv, capture_output=True, text=True, timeout=30, check=False)
        except (OSError, subprocess.TimeoutExpired) as exc:
            docker_error = str(exc)
        else:
            if stats.returncode != 0:
                docker_error = (stats.stderr or "docker stats failed").strip()
            else:
                memory = parse_mem(stats.stdout.split("/")[0])
    meminfo = read_meminfo(meminfo_path)
    held, holder = probe_lock(lock_path)
    snapshot = HostSnapshot(
        mem_available_bytes=meminfo.get("MemAvailable", 0),
        swap_total_bytes=meminfo.get("SwapTotal", 0),
        swap_free_bytes=meminfo.get("SwapFree", 0),
        simulator_running=running,
        simulator_status=status,
        simulator_memory_bytes=memory,
        lock_held=held,
        lock_holder=holder,
        docker_error=docker_error,
    )
    return snapshot, commands


def write_preflight(path: Path, snapshot: HostSnapshot, decision: PreflightDecision, commands: tuple[str, ...]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "launch": decision.launch,
        "started": decision.started,
        "compose_project": COMPOSE_PROJECT,
        "compose_down_invoked": False,
        "reasons": list(decision.reasons),
        "planned_ros_domain_id": decision.planned_ros_domain_id,
        "planned_gz_partition_prefix": decision.planned_gz_partition_prefix,
        "running_project_ros_domain_id": "87",
        "lock_path": decision.lock_path,
        "lock_held": snapshot.lock_held,
        "lock_holder": snapshot.lock_holder,
        "mem_available_bytes": snapshot.mem_available_bytes,
        "swap_total_bytes": snapshot.swap_total_bytes,
        "swap_free_bytes": snapshot.swap_free_bytes,
        "swap_used_bytes": snapshot.swap_used_bytes,
        "simulator_container": SIMULATOR_CONTAINER,
        "simulator_running": snapshot.simulator_running,
        "simulator_status": snapshot.simulator_status,
        "simulator_memory_bytes": snapshot.simulator_memory_bytes,
        "docker_error": snapshot.docker_error,
        "read_only_commands": list(commands),
        "launch_commands": list(decision.commands),
        "pid": os.getpid(),
    }
    path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
