"""Execute technical acceptance on the separate one-simulator Compose project."""
import json
import subprocess
from pathlib import Path

from physical_trials import PROJECT, ROOT, compose, evaluator

ARTIFACTS = ROOT / "artifacts/amp-fidelity"


def run_log(name, *args, source=None, timeout=300):
    text = source.read_text() if source else None
    with (ARTIFACTS / name).open("w") as log:
        print(f"Running {name}", flush=True)
        try:
            return compose(*args, input=text, text=True, stdout=log, stderr=subprocess.STDOUT,
                           timeout=timeout, check=False).returncode
        except subprocess.TimeoutExpired:
            log.write("\nFAIL test time limit exceeded\n")
            return 124


def main():
    ARTIFACTS.mkdir(parents=True, exist_ok=True)
    identity_cmd = ("from rc10_amp.readiness import runtime_identity; "
                    "from rc10_amp.__main__ import BRIDGE; import json; "
                    "print(json.dumps(runtime_identity(BRIDGE)))")
    runtime = json.loads(compose("exec", "-T", "amp-agent", "python", "-c", identity_cmd,
                                 check=True, capture_output=True, text=True, timeout=12).stdout)
    images = {}
    for service in ("rc10", "amp-agent", "amp-bridge", "amp-dashboard"):
        container = compose("ps", "-q", service, check=True, capture_output=True, text=True).stdout.strip()
        images[service] = subprocess.check_output(
            ["docker", "inspect", "--format", "{{.Image}}", container], text=True, timeout=8).strip()
    initial = evaluator(seed=1)
    if not initial["reset"]["confirmed"]:
        raise RuntimeError(f"{PROJECT} scene not ready: {initial['reset']['reason']}")
    fixture = "tests/security/test_openrouter_protocol.py"
    files = ("dashboard/sessions.py", fixture)
    sources = subprocess.check_output(["tar", "-cf", "-", *files], cwd=ROOT, timeout=8)
    command = """set -e
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
tar --no-same-owner -xf - -C "$dir"
python "$dir/$1"
"""
    with (ARTIFACTS / "openrouter-protocol.log").open("wb") as log:
        transport = compose("exec", "-T", "amp-agent", "bash", "-c", command, "_", fixture,
                            input=sources, stdout=log, stderr=subprocess.STDOUT, timeout=120).returncode
    sandbox = run_log("sdk-live.log", "exec", "-T", "amp-agent", "python", "-", "--live",
                      source=ROOT / "tests/test_sdk_patch.py", timeout=600)
    reset = evaluator(seed=1)
    journal = (ARTIFACTS / "sdk-live.log").read_text()
    report = {
        "runtime": runtime,
        "docker_images": images,
        "checks": {
            "openrouter_protocol": "PASS" if transport == 0 else "FAIL",
            "sandbox_sdk": "PASS" if sandbox == 0 else "FAIL",
            "sandbox_isolation": ("PASS" if "PASS cameras, Apple perception and isolation" in journal
                                  else "NOT TESTED"),
            "scene_reset": "PASS" if reset["reset"]["confirmed"] else "FAIL",
        },
        "initial_reset": initial["reset"],
        "final_reset": reset["reset"],
    }
    destination = ARTIFACTS / "preflight.json"
    temporary = destination.with_suffix(".tmp")
    temporary.write_text(json.dumps(report, indent=2) + "\n")
    temporary.replace(destination)
    return 0 if all(value == "PASS" for value in report["checks"].values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
