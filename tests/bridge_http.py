"""Talk to the bridge with the control key and a fresh episode token.

The old fixed token `rc10` is no longer accepted.
"""
import json
import os
import urllib.error
import urllib.request
from pathlib import Path


def control_key():
    candidates = [
        os.environ.get("RC10_CONTROL_KEY_FILE", ""),
        "/run/rc10-control/key",
        "/ws/.secrets/rc10_control_key",
        str(Path(__file__).resolve().parents[1] / ".secrets" / "rc10_control_key"),
    ]
    for item in candidates:
        if item and Path(item).is_file():
            return Path(item).read_text().strip()
    raise SystemExit("control key file not found")


def request(method, url, body=None, headers=None, timeout=180):
    data = None if body is None else json.dumps(body).encode()
    hdrs = dict(headers or {})
    if data is not None:
        hdrs.setdefault("Content-Type", "application/json")
    req = urllib.request.Request(url, data=data, method=method, headers=hdrs)
    try:
        with urllib.request.urlopen(req, timeout=timeout) as response:
            raw = response.read()
            return response.status, json.loads(raw) if raw else {}
    except urllib.error.HTTPError as exc:
        raw = exc.read()
        try:
            payload = json.loads(raw or b"{}")
        except json.JSONDecodeError:
            payload = {"message": raw.decode(errors="replace")[:400]}
        return exc.code, payload


class Session:
    def __init__(self, instruction="milestone test"):
        self.base = os.environ.get("BRIDGE_URL", "http://127.0.0.1:8710").rstrip("/")
        self.key = control_key()
        self.auth = {"Authorization": "Bearer " + self.key}
        code, begun = self.control("POST", "/_episode/begin", {"instruction": instruction})
        if code != 200 or not begun.get("token"):
            raise SystemExit(f"episode begin failed: {code} {begun}")
        self.token = begun["token"]
        self.root = f"{self.base}/s/{self.token}"

    def control(self, method, path, body=None, timeout=180):
        return request(method, self.base + path, body, self.auth, timeout)

    def call(self, method, path, body=None, timeout=180):
        return request(method, self.root + path, body, timeout=timeout)

    def raw(self, path, timeout=180):
        req = urllib.request.Request(self.root + path)
        with urllib.request.urlopen(req, timeout=timeout) as response:
            return response.status, response.read()
