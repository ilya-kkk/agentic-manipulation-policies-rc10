"""Open the lab page and exercise Stop, history, and not_evaluated.

This talks to a local stub. It does not cancel an episode on the shared
simulator, and it does not call a model.
"""
import json
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tests" / "frontend"))

from lab_stub import LabStub
from test_contract import write_fixtures


SHOTS = Path(os.environ.get("RC10_TEST_SCREENSHOTS", ROOT / "artifacts" / "frontend-replay" / "browser"))


def free_port():
    sock = socket.socket()
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
    sock.close()
    return port


def wait_http(url, timeout=20):
    import urllib.request
    deadline = time.time() + timeout
    last = None
    while time.time() < deadline:
        try:
            with urllib.request.urlopen(url, timeout=1) as response:
                if response.status == 200:
                    return
        except Exception as exc:
            last = exc
            time.sleep(0.2)
    raise RuntimeError(f"{url} did not answer: {last}")


def main():
    try:
        from playwright.sync_api import sync_playwright
    except ImportError:
        print("BROWSER TEST NOT RUN: playwright is not installed")
        return 2

    SHOTS.mkdir(parents=True, exist_ok=True)
    tmp = tempfile.TemporaryDirectory()
    root = Path(tmp.name)
    write_fixtures(root)
    key = root / "control-key"
    key.write_text("frontend-test-key\n")
    stub = LabStub()
    stub.start()
    port = free_port()
    env = os.environ.copy()
    env.update({
        "BRIDGE_URL": stub.base,
        "AGENT_URL": stub.base,
        "ARTIFACTS": str(root),
        "WORLD_SDF": str(ROOT / "src" / "rc10_simulation" / "worlds" / "workcell.sdf"),
        "RC10_SRC": str(ROOT / "src"),
        "RC10_CONTROL_KEY_FILE": str(key),
    })
    dashboard_python = os.environ.get("RC10_DASHBOARD_PYTHON", sys.executable)
    proc = subprocess.Popen(
        [dashboard_python, "-m", "uvicorn", "app:app", "--host", "127.0.0.1", "--port", str(port)],
        cwd=str(ROOT / "dashboard"),
        env=env,
        start_new_session=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    url = f"http://127.0.0.1:{port}/"
    notes = []
    try:
        wait_http(url + "api/health")
        with sync_playwright() as playwright:
            browser = playwright.chromium.launch(headless=True, channel="chrome")
            page = browser.new_page(viewport={"width": 1400, "height": 900})
            page.goto(url, wait_until="domcontentloaded")
            page.wait_for_selector("#view canvas")
            page.wait_for_function("() => document.querySelector('#reasoning-pick').value === 'xhigh'")
            page.select_option("#model-pick", "gemini-4-argon")
            assert page.input_value("#reasoning-pick") == "high"
            assert page.locator("#reasoning-pick option[value='xhigh']").count() == 0
            page.wait_for_selector("#perception[data-state='absent']")
            page.wait_for_selector("#cams figure", state="attached")
            notes.append("loaded")

            cameras = page.locator("#cams figure")
            assert cameras.count() == 3, cameras.count()
            for name in ("wrist", "j1_mount", "scene"):
                assert page.locator(f"#cams figure[data-cam='{name}']").count() == 1
            page.wait_for_function(
                """() => [...document.querySelectorAll('#cams figure img')].length === 3
                && [...document.querySelectorAll('#cams figure img')].every((img) => img.naturalWidth > 10)"""
            )
            box = page.locator("#view canvas").bounding_box()
            assert box and box["width"] > 50 and box["height"] > 50, box
            notes.append("cameras-and-scene")

            perception = page.locator("#perception").inner_text()
            assert "Perception data is absent." in perception
            assert "cube_red" not in perception
            assert page.locator("#perception").get_attribute("data-state") == "absent"
            scene = page.evaluate("async () => await (await fetch('/api/scene')).json()")
            assert "cube_red" in [item["name"] for item in scene["world_file"]]
            notes.append("perception-absent")

            evaluation = page.locator("#evaluation")
            assert evaluation.inner_text() == "not_evaluated"
            assert "ok" not in (evaluation.get_attribute("class") or "").split()
            assert page.locator("#stop").inner_text() == "Stop episode"
            assert page.locator("#stop").get_attribute("data-action") == "episode-cancel"
            page.screenshot(path=str(SHOTS / "live.png"))

            before = page.evaluate("() => getComputedStyle(document.documentElement).getPropertyValue('--cams').trim()")
            split = page.locator("#split").bounding_box()
            page.mouse.move(split["x"] + 4, split["y"] + 30)
            page.mouse.down()
            page.mouse.move(split["x"] + 70, split["y"] + 30)
            page.mouse.up()
            after = page.evaluate("() => getComputedStyle(document.documentElement).getPropertyValue('--cams').trim()")
            assert before != after, (before, after)
            notes.append("resized-cameras")

            with page.expect_response(lambda response: response.request.method == "POST" and response.url.endswith("/api/stop")) as caught:
                page.locator("#stop").click()
            payload = caught.value.json()
            assert payload["action"] == "episode_cancel", payload
            assert payload["upstream"] == "/_episode/cancel", payload
            assert payload["motion"]["status"] == "CANCELLED", payload
            page.wait_for_function("() => document.querySelector('#episode').dataset.state === 'cancelled'")
            assert page.locator("#episode").inner_text() == "Episode cancelled"
            posts = stub.paths("POST")
            assert "/_episode/cancel" in posts, posts
            assert "/api/stop" not in posts, posts
            notes.append("stop-cancels-episode")
            page.screenshot(path=str(SHOTS / "stop.png"))

            page.locator("#show-history").click()
            page.wait_for_selector(".session[data-runtime='completed'] .eval")
            page.locator("#benchmark summary").click()
            page.wait_for_function("() => document.querySelectorAll('#benchmark-attempts li').length === 10")
            assert "offline-repeat" in page.locator("#benchmark-attempts").inner_text()
            notes.append("benchmark-recorded-repeats")
            page.locator("#benchmark summary").click()
            badges = page.locator(".eval")
            assert badges.count() >= 1
            for index in range(badges.count()):
                badge = badges.nth(index)
                assert badge.inner_text() == "not_evaluated", badge.inner_text()
                assert badge.get_attribute("data-result") == "not_evaluated"
                assert "ok" not in (badge.get_attribute("class") or "").split()
                color = badge.evaluate("el => getComputedStyle(el).color")
                assert color != "rgb(125, 206, 160)", color
            row = page.locator(".session[data-evaluation='not_evaluated'][data-runtime='completed']").first
            assert "runtime completed" in row.inner_text()
            assert row.locator(".eval").inner_text() == "not_evaluated"
            notes.append("history-not-evaluated")
            page.screenshot(path=str(SHOTS / "history.png"))

            page.locator(".session").filter(has_text="20261207-150000").click()
            page.wait_for_selector("#replay:not([hidden])")
            page.wait_for_function("() => document.querySelector('#replay-frame').textContent.includes('wrist/')")
            page.locator("#replay-range").evaluate(
                "el => { el.value = '1000'; el.dispatchEvent(new Event('input', { bubbles: true })); }"
            )
            page.wait_for_function("() => document.querySelector('#replay-event').textContent.includes('tool result look')")
            event_text = page.locator("#replay-event").inner_text()
            assert "tool result look" in event_text
            assert "the model decided" not in event_text
            assert "модель решила" not in page.locator("body").inner_text()
            trial = page.locator("#trial").inner_text()
            assert "evaluation not_evaluated" in trial
            assert "scene absent" in trial
            assert "report absent" in trial
            assert page.locator("#replay-download").is_visible()
            assert page.locator("#evaluation").get_attribute("data-result") == "not_evaluated"
            assert "ok" not in (page.locator("#evaluation").get_attribute("class") or "").split()
            notes.append("replay-recorded-event")
            page.screenshot(path=str(SHOTS / "replay.png"))
            page.locator("#reproduce summary").click()
            assert "1234" in page.inner_text("#run-config")
            page.click("#repeat-draft")
            assert page.input_value("#prompt") == "move the red cube"
            assert page.input_value("#reasoning-pick") == "low"
            assert page.input_value("#model-pick") == "qwen3.8-flash"
            assert "/tasks" not in stub.paths("POST")
            with page.expect_request(lambda r: r.method == "POST" and r.url.endswith("/api/tasks")) as sent:
                page.click("#run")
            assert sent.value.post_data_json == {"instruction": "move the red cube", "model": "qwen3.8-flash",
                                                 "limits": {"turn_limit": 30, "wall_s": 450, "budget_usd": 2},
                                                 "reasoning": "low", "run_mode": "free_prompt"}
            notes.append("repeat-draft-and-explicit-submit-to-stub")
            page.click("#show-history")
            page.locator(".session").filter(has_text="20261207-145959").click()
            page.wait_for_function("() => document.querySelector('#repeat-draft').textContent.includes('same benchmark')")
            page.click("#repeat-draft")
            assert page.input_value("#run-mode") == "benchmark"
            assert page.input_value("#seed-pick") == "4"
            assert page.locator("#prompt").get_attribute("readonly") is not None
            assert page.input_value("#prompt") == "Fixed transfer task"
            assert "17 turns · 300 s · $1" in page.inner_text("#effective-settings")
            with page.expect_request(lambda r: r.method == "POST" and r.url.endswith("/api/tasks")) as scored:
                page.click("#run")
            assert scored.value.post_data_json == {"seed": 4, "model": "qwen3.8-flash",
                                                   "limits": {"turn_limit": 17, "wall_s": 300, "budget_usd": 1},
                                                   "reasoning": "low", "run_mode": "benchmark"}
            notes.append("benchmark-seed-reuse-and-fixed-task-submit-to-stub")
            before = len(stub.paths("POST"))
            page.select_option("#run-mode", "comparable")
            assert page.input_value("#prompt") == "положи красный куб в зеленый ящик"
            assert page.input_value("#model-pick") == "qwen3.8-flash" and page.input_value("#reasoning-pick") == "xhigh"
            assert "amp1_basic · Alibaba only · 50 turns · 600 s · $3" in page.inner_text("#effective-settings")
            assert len(stub.paths("POST")) == before
            with page.expect_request(lambda r: r.method == "POST" and r.url.endswith("/api/tasks")) as archive_run:
                page.click("#run")
            assert archive_run.value.post_data_json == {"seed": 1, "experiment": "red-cube-20261208",
                "model": "qwen3.8-flash", "reasoning": "xhigh", "run_mode": "benchmark",
                "limits": {"turn_limit": 50, "wall_s": 600, "budget_usd": 3}}
            notes.append("archived-russian-draft-no-autorun-and-exact-limits")
            browser.close()
        print(json.dumps({"browser": "PASS", "checks": notes, "url": url}))
        return 0
    finally:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
        stub.close()
        tmp.cleanup()


if __name__ == "__main__":
    sys.exit(main())
