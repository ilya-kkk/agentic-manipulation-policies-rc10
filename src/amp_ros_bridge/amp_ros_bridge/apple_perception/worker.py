"""Python 3.11 entry point for Apple perception when the ROS 3.12 process cannot import it.

Run inside the agent image, which has the pin at /opt/ml-amp:

    python3 -m amp_ros_bridge.apple_perception.worker ping
"""
from __future__ import annotations

import json
import sys

import numpy as np

from .runtime import AppleUnavailable, ensure_apple


def ping():
    apple = ensure_apple()
    modules = {}
    for name, module in apple["modules"].items():
        modules[name] = getattr(module, "__file__", "")
    return {"ok": True, "pin": apple["pin"], "python": apple["python"],
            "source": str(apple["source"]), "modules": modules}


def table(path):
    apple = ensure_apple()
    cloud = apple["modules"]["amp.perception.cloud"]
    params = apple["modules"]["amp.perception.params"]
    data = np.load(path)
    region = params.TableRegion(
        x=(float(data["x0"]), float(data["x1"])), y_abs=float(data["y_abs"]),
        z_window=(float(data["z0"]), float(data["z1"])),
        z_clamp=(float(data["c0"]), float(data["c1"])), fallback_z=float(data["fallback"]))
    print("APPLE_CALL amp.perception.cloud.estimate_table_z", flush=True)
    estimated = cloud.estimate_table_z(data["xyz"], region=region)
    if estimated is None:
        return {"ok": True, "table_z": None, "points": 0, "source": "none"}
    return {"ok": True, "table_z": float(estimated[0]), "points": int(estimated[1]),
            "source": "amp.perception.cloud.estimate_table_z"}


def main(argv):
    command = argv[1] if len(argv) > 1 else "ping"
    try:
        if command == "ping":
            payload = ping()
        elif command == "table":
            payload = table(argv[2])
        else:
            print(f"unknown command {command}", file=sys.stderr)
            return 2
    except AppleUnavailable as exc:
        print(str(exc), file=sys.stderr)
        return 1
    print(json.dumps(payload, sort_keys=True))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
