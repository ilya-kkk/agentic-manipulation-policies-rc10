"""Install the pinned RC10 exact-preview patch at image build time."""

from __future__ import annotations

import hashlib
import subprocess
from pathlib import Path

APPLE_SHA = "d887c5f2accb258a633cd6d3db308adc677a7a27"
CLIENT_PATH = Path("src/amp/harnesses/_sdk_amp1_basic/robolab_harness/client.py")
APPLE_CLIENT_SHA256 = "db2e8f1106a3d0b3b042e5e012b816eab7ff8c25dd4eef2fcd87010cbc1cd42e"
RC10_CLIENT_SHA256 = "5376e509a9b25e8d5f5762c9f36ae2afc0638723f30526633bc46e2628d42963"
PATCH = Path(__file__).with_name("apple-sdk-execute-preview-v2.patch").resolve()


def _digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify(path: Path | None = None) -> str:
    """Check the SDK source that AMP will copy into the sandbox."""
    if path is None:
        import amp

        path = Path(amp.__file__).resolve().parents[2] / CLIENT_PATH
    digest = _digest(path)
    if digest != RC10_CLIENT_SHA256:
        raise RuntimeError(f"Unexpected Apple SDK at {path} (SHA-256 {digest}). Rebuild amp-agent.")
    return digest


def install(source: Path) -> str:
    """Apply the exact diff to the expected Git source tree, once."""
    git = ["git", "-C", str(source)]
    pin = subprocess.check_output([*git, "rev-parse", "HEAD"], text=True).strip()
    if pin != APPLE_SHA:
        raise RuntimeError(f"Unexpected Apple tree at {source}: {pin}, expected {APPLE_SHA}")

    path = source / CLIENT_PATH
    digest = _digest(path)
    if digest == RC10_CLIENT_SHA256:
        return digest
    if digest != APPLE_CLIENT_SHA256:
        raise RuntimeError(f"Unexpected upstream client.py at {path} (SHA-256 {digest})")

    subprocess.run([*git, "apply", "--check", str(PATCH)], check=True)
    subprocess.run([*git, "apply", str(PATCH)], check=True)
    return verify(path)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    print(parser.prog, install(parser.parse_args().source))
