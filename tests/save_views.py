"""Save one frame from each camera and report the fused cloud size."""
import json
import urllib.request
from pathlib import Path

BASE = "http://127.0.0.1:8710/s/rc10"
OUT = Path("/ws/artifacts/bridge")
OUT.mkdir(parents=True, exist_ok=True)


def get(path):
    with urllib.request.urlopen(BASE + path, timeout=90) as response:
        return response.read()


def main():
    for name in ("wrist", "j1_mount", "scene"):
        (OUT / f"{name}.png").write_bytes(get(f"/api/frame/{name}"))
        print(name, "png", (OUT / f"{name}.png").stat().st_size, flush=True)
    raw = get("/api/cloud?stride=16&cams=scene,wrist,j1_mount")
    # header length is the uint32 after TLF1
    import struct
    magic, head_len = struct.unpack_from("<4sI", raw)
    header = json.loads(raw[8:8 + head_len])
    print("cloud", magic, "per_cam", header.get("per_cam"), "bytes", len(raw), flush=True)


if __name__ == "__main__":
    main()
