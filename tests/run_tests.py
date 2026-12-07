#!/usr/bin/env python3
"""Unit tests, then the live bridge if BRIDGE_URL answers."""
import os
import runpy
import sys
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "amp_ros_bridge"))
os.environ.setdefault("ARTIFACT_DIR", str(ROOT / "artifacts" / "bridge"))
runpy.run_path(str(ROOT / "tests" / "test_perception.py"), run_name="__main__")
base = os.environ.get("BRIDGE_URL", "http://127.0.0.1:8710")
require_live = os.environ.get("RC10_REQUIRE_LIVE") == "1"
try:
    urllib.request.urlopen(base + "/health", timeout=3)
except Exception as exc:
    print(f"bridge not reachable at {base}: {exc}", flush=True)
    if require_live:
        print("FAIL live bridge is required", flush=True)
        raise SystemExit(2)
    print("unit tests passed; live bridge test skipped", flush=True)
    raise SystemExit(0)
raise SystemExit(runpy.run_path(str(ROOT / "tests" / "bridge_live.py"), run_name="__main__"))
