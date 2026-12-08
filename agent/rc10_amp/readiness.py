"""Bind paid trial admission to technical evidence from the candidate stack."""
import hashlib
import json
import os
import re
import subprocess
import urllib.request
from pathlib import Path

from .sdk_patch import APPLE_SHA, verify

REQUIRED_CHECKS = ("sandbox_sdk", "sandbox_isolation", "openrouter_protocol")
HARNESS = "amp1_basic"


def agent_digest():
    root = Path(__file__).parent
    digest = hashlib.sha256()
    for path in sorted(root.rglob("*")):
        if path.suffix not in {".py", ".md", ".patch", ".json"}:
            continue
        digest.update(path.relative_to(root).as_posix().encode() + b"\0")
        digest.update(path.read_bytes())
    return digest.hexdigest()


START_AGENT = agent_digest()
MANIFEST = Path("/run/rc10-deployment/identity.json")
SERVICES = ("rc10", "amp-bridge", "amp-agent", "amp-dashboard")


def deployment(bridge_namespace):
    raw = json.loads(MANIFEST.read_text())
    images, baked = {}, {}
    live = {"amp-agent": str(Path("/proc/self/ns/mnt").readlink()), "amp-bridge": bridge_namespace}
    for service in SERVICES:
        row = raw["services"][service]
        cid, image = row["container_id"], row["image_id"]
        if not re.fullmatch("[0-9a-f]{64}", cid) or not re.fullmatch("sha256:[0-9a-f]{64}", image):
            raise RuntimeError(f"invalid deployment identity for {service}")
        if service in live and (not live[service] or row["mount_namespace"] != live[service]):
            raise RuntimeError(f"stale deployment identity for {service}")
        images[service] = image
        sha = row["baked_sha"]
        if sha is not None and not re.fullmatch("[0-9a-f]{40}", sha):
            raise RuntimeError(f"invalid build revision for {service}")
        baked[service] = sha
    revision = raw["mounted_git_sha"]
    if not re.fullmatch("[0-9a-f]{40}", revision):
        raise RuntimeError("invalid checkout revision")
    isolation = raw["services"]["amp-agent"]["isolation_sha256"]
    if not re.fullmatch("[0-9a-f]{64}", isolation):
        raise RuntimeError("invalid agent isolation identity")
    return {"docker_images": images, "baked_sha": baked, "mounted_git_sha_at_deployment": revision,
            "isolation_sha256": isolation}


def agent_identity():
    import amp
    from amp.kernel.sandbox.core import sandbox_ids
    sha = subprocess.check_output(["git", "-C", str(Path(amp.__file__).resolve().parents[2]),
                                   "rev-parse", "HEAD"], text=True, timeout=3).strip()
    if sha != APPLE_SHA or agent_digest() != START_AGENT:
        raise RuntimeError("Apple pin or mounted agent source changed; reload and repeat preflight")
    ids = sandbox_ids()
    return {"apple_sha": sha, "sdk_sha256": verify(), "agent_sha256": START_AGENT,
            "sandbox": {"backend": "bwrap", "uid_gid": list(ids) if ids else None,
                        "supervisor_uid": os.geteuid()}, "harness": HARNESS}


def runtime_identity(bridge):
    with urllib.request.urlopen(bridge + "/health?identity=1", timeout=5) as response:
        health = json.load(response)
    identity = health["runtime"]
    if not health.get("ok") or not identity.get("source_sha256"):
        raise RuntimeError("bridge runtime identity unavailable")
    if identity["source_sha256"] != identity.get("mounted_sha256"):
        raise RuntimeError("mounted bridge source differs from loaded source; reload and repeat preflight")
    if identity.get("bridge_apple_sha") != APPLE_SHA:
        raise RuntimeError("bridge does not have the required Apple pin")
    deployed = deployment(identity.get("bridge_mount_namespace"))
    public = {key: identity.get(key) for key in ("source_sha256", "mounted_sha256", "commit_sha",
                                                 "bridge_apple_sha", "mode", "bridge_configuration")}
    return {**public, **agent_identity(), **deployed}


def require_preflight(artifacts, bridge):
    try:
        evidence = json.loads((artifacts / "amp-fidelity" / "preflight.json").read_text())
        reasons = evidence.get("reasons") or {}
        failures = []
        for name in REQUIRED_CHECKS:
            if evidence["checks"].get(name) == "PASS":
                continue
            status = evidence["checks"].get(name, "NOT TESTED")
            reason = reasons.get(name)
            failures.append(f"{name}={status}" + (f" ({reason})" if reason else ""))
        if failures:
            raise ValueError("; ".join(failures))
        actual = runtime_identity(bridge)
        expected = evidence["runtime"]
        keys = {"source_sha256", "apple_sha", "bridge_apple_sha", "sdk_sha256", "agent_sha256",
                "harness", "mode", "bridge_configuration", "docker_images", "isolation_sha256",
                "sandbox"}
        mismatches = [key for key in sorted(keys)
                      if not actual.get(key) or actual[key] != expected.get(key)]
        if mismatches:
            raise ValueError("preflight evidence belongs to another runtime: " + ", ".join(mismatches))
        if actual["docker_images"] != evidence["docker_images"]:
            raise ValueError("preflight image inspection differs from deployment")
        return {"runtime": actual, "docker_images": actual["docker_images"]}
    except (OSError, KeyError, TypeError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        raise RuntimeError(f"Technical preflight required: {error}") from error
