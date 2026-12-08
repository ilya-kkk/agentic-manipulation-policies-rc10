"""Execute technical acceptance on the separate one-simulator Compose project."""
import json
import subprocess
import time
import urllib.error
import urllib.request
from pathlib import Path

from physical_trials import PROJECT, ROOT, attempt, compose, evaluator
from rc10_evals.scene import trials

ARTIFACTS = ROOT / "artifacts/amp-fidelity"


def wait_capture_tf():
    """Test the deployed bridge's listener; a successful second DDS reader is not evidence."""
    deadline = time.monotonic() + 35  # same discovery budget as ros_live
    while True:
        try:
            with urllib.request.urlopen("http://127.0.0.1:8710/health?capture_tf=1", timeout=5) as res:
                status = json.load(res)
            if status.get("ok") and status.get("missing_tf") == {}:
                return
            reason = f"bridge did not report capture-time TF status: {status}"
        except urllib.error.HTTPError as error:
            reason = error.read().decode(errors="replace")
        except (OSError, ValueError) as error:
            reason = str(error)
        if time.monotonic() >= deadline:
            raise TimeoutError(f"bridge capture-time TF unavailable: {reason}")
        time.sleep(0.5)


def failure_reason(path):
    lines = [line.strip() for line in path.read_text(errors="replace").splitlines() if line.strip()]
    return next((line[:500] for line in reversed(lines) if line.startswith((
        "RuntimeError:", "TimeoutError:", "AssertionError:", "FAIL", "robolab_harness.client.HarnessError:"))),
                lines[-1][:500] if lines else "test produced no output")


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
    destination = ARTIFACTS / "preflight.json"
    destination.write_text(json.dumps({
        "checks": {name: "NOT TESTED" for name in (
            "openrouter_protocol", "sandbox_sdk", "sandbox_isolation",
            "sensor_transport", "collision_live", "bin_transfer", "scene_reset")},
        "reasons": {"sandbox_sdk": "technical preflight has not completed"},
    }, indent=2) + "\n")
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
    if images != runtime["docker_images"]:
        raise RuntimeError("current service images differ from the deployment manifest")
    try:
        wait_capture_tf()
    except TimeoutError as error:
        report = json.loads(destination.read_text())
        report["checks"]["sensor_transport"] = "FAIL"
        report["reasons"]["sensor_transport"] = str(error)
        destination.write_text(json.dumps(report, indent=2) + "\n")
        raise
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
    sensors = run_log(
        "ros-live.log", "exec", "-T", "rc10", "bash", "-c",
        "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && "
        "python3 /ws/tests/amp_contract/ros_live.py", timeout=60)
    collision = run_log(
        "collision-live.log", "exec", "-T", "rc10", "bash", "-c",
        "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && "
        "cd /ws && PYTHONPATH=/ws:$PYTHONPATH python3 tests/amp_contract/collision_live.py",
        timeout=120)
    slot = next(row for row in trials() if row.seed == 1)
    print("Running bin transfer", flush=True)
    try:
        transfer_ok = attempt(slot, ROOT / "tests/amp_contract/bin_transfer_program.py",
                              ARTIFACTS / "transfers")
    except Exception as exc:
        transfer_ok = False
        (ARTIFACTS / "bin-transfer.log").write_text(f"RuntimeError: {exc}\n")
    reset = evaluator(seed=1)
    journal = (ARTIFACTS / "sdk-live.log").read_text()
    agent_id = compose("ps", "-q", "amp-agent", check=True, capture_output=True, text=True).stdout.strip()
    host = json.loads(subprocess.check_output(
        ["docker", "inspect", "-f", "{{json .HostConfig}}", agent_id], text=True))
    security = (not host["Privileged"] and "ALL" in host["CapDrop"] and
                "no-new-privileges:true" in host["SecurityOpt"] and
                host["NetworkMode"].startswith("container:"))
    isolated = security and "PASS cameras, Apple perception and isolation" in journal
    checks = {
        "openrouter_protocol": "PASS" if transport == 0 else "FAIL",
        "sandbox_sdk": "PASS" if sandbox == 0 else "FAIL",
        "sandbox_isolation": "PASS" if isolated else "FAIL",
        "sensor_transport": "PASS" if sensors == 0 else "FAIL",
        "collision_live": "PASS" if collision == 0 else "FAIL",
        "bin_transfer": "PASS" if transfer_ok else "FAIL",
        "scene_reset": "PASS" if reset["reset"]["confirmed"] else "FAIL",
    }
    reasons = {
        name: failure_reason(ARTIFACTS / filename) for name, filename in (
            ("openrouter_protocol", "openrouter-protocol.log"),
            ("sandbox_sdk", "sdk-live.log"),
            ("sensor_transport", "ros-live.log"),
            ("collision_live", "collision-live.log")) if checks[name] != "PASS"
    }
    if checks["sandbox_isolation"] != "PASS":
        reasons["sandbox_isolation"] = (
            "Apple isolation sentence missing or the agent container is not cap-dropped "
            "onto the bridge network")
    if checks["bin_transfer"] != "PASS":
        logs = sorted((ARTIFACTS / "transfers").glob("bin-transfer-seed-1-*/sdk.log"))
        source = logs[-1] if logs else ARTIFACTS / "bin-transfer.log"
        reasons["bin_transfer"] = (failure_reason(source) if source.is_file()
                                   else "transfer did not pass")
    if checks["scene_reset"] != "PASS":
        reasons["scene_reset"] = reset["reset"].get("reason") or "scene reset was not confirmed"
    latest = json.loads(compose("exec", "-T", "amp-agent", "python", "-c", identity_cmd,
                                check=True, capture_output=True, text=True, timeout=12).stdout)
    if latest != runtime:
        raise RuntimeError("runtime changed during technical preflight")
    report = {
        "runtime": runtime,
        "docker_images": images,
        "checks": checks,
        "reasons": reasons,
        "sandbox_security": {"privileged": host["Privileged"], "cap_drop": host["CapDrop"],
                             "security_opt": host["SecurityOpt"], "network_mode": host["NetworkMode"]},
        "initial_reset": initial["reset"],
        "final_reset": reset["reset"],
    }
    temporary = destination.with_suffix(".tmp")
    temporary.write_text(json.dumps(report, indent=2) + "\n")
    temporary.replace(destination)
    return 0 if all(value == "PASS" for value in report["checks"].values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
