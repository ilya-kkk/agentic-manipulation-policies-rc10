"""Bind paid trial admission to technical evidence from the candidate stack."""
import hashlib
import json
import urllib.request
from pathlib import Path

from .sdk_patch import APPLE_SHA, verify

REQUIRED_CHECKS = ("sandbox_sdk", "sandbox_isolation", "openrouter_protocol")
HARNESS = "amp1_basic"


def agent_identity():
    root = Path(__file__).parent
    digest = hashlib.sha256()
    for path in sorted(root.rglob("*")):
        if path.suffix not in {".py", ".md", ".patch"}:
            continue
        digest.update(path.relative_to(root).as_posix().encode() + b"\0")
        digest.update(path.read_bytes())
    return {"apple_sha": APPLE_SHA, "sdk_sha256": verify(), "agent_sha256": digest.hexdigest(),
            "harness": HARNESS}


def runtime_identity(bridge):
    with urllib.request.urlopen(bridge + "/health", timeout=3) as response:
        health = json.load(response)
    identity = health["runtime"]
    if not health.get("ok") or not identity.get("source_sha256"):
        raise RuntimeError("bridge runtime identity unavailable")
    return {**identity, **agent_identity()}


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
        keys = {"source_sha256", "apple_sha", "bridge_apple_sha", "sdk_sha256", "agent_sha256", "harness", "mode"}
        mismatches = [key for key in sorted(keys)
                      if not actual.get(key) or actual[key] != expected.get(key)]
        if mismatches:
            raise ValueError("preflight evidence belongs to another runtime: " + ", ".join(mismatches))
        return {"runtime": actual, "docker_images": evidence["docker_images"]}
    except (OSError, KeyError, TypeError, ValueError, RuntimeError) as error:
        raise RuntimeError(f"Technical preflight required: {error}") from error
