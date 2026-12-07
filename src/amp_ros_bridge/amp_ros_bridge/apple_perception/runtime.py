"""Import Apple perception from the pinned tree. Nothing in this package copies that tree."""
from __future__ import annotations

import importlib
import os
import subprocess
import sys
from pathlib import Path

from . import APPLE_PIN

MODULES = (
    "amp.perception",
    "amp.perception.cloud",
    "amp.perception.pipeline",
    "amp.perception.segment",
    "amp.perception.objects",
    "amp.perception.mesh",
    "amp.perception.identity",
    "amp.perception.state",
    "amp.perception.tools",
    "amp.perception.held",
    "amp.perception.params",
    "amp.perception.views",
    "amp.perception.color",
    "amp.link.obs",
    "amp.link.pointcloud",
    "amp.geometry.embodiment",
    "amp.geometry.embodiment.description",
    "amp.geometry.embodiment.model",
    "amp.contracts.embodiment",
)

_CACHE = None


class AppleUnavailable(RuntimeError):
    """ROS Python cannot see the Apple pin. Use the 3.11 worker; do not invent a result."""


def amp_source_root():
    """Directory that contains the amp package, usually /opt/ml-amp/src."""
    candidates = []
    env = os.environ.get("AMP_ML_ROOT")
    if env:
        candidates.append(Path(env))
    candidates.extend([Path("/opt/ml-amp/src"), Path("/opt/ml-amp")])
    for path in candidates:
        if (path / "amp" / "__init__.py").is_file():
            return path
        if (path / "src" / "amp" / "__init__.py").is_file():
            return path / "src"
    return None


def repo_root(source):
    for path in (source, source.parent):
        if (path / ".git").exists():
            return path
    return None


def read_pin(source):
    repo = repo_root(source)
    if repo is None:
        return None
    try:
        out = subprocess.check_output(["git", "-C", str(repo), "rev-parse", "HEAD"], text=True, timeout=10)
    except (OSError, subprocess.CalledProcessError):
        return None
    return out.strip()


def ensure_apple():
    """Import the pin. Raises AppleUnavailable instead of substituting another detector."""
    global _CACHE
    if _CACHE is not None:
        return _CACHE
    source = amp_source_root()
    if source is None:
        raise AppleUnavailable(
            "Apple AMP is not on this interpreter. Set AMP_ML_ROOT or run "
            "python3.11 of rc10_amp-amp-agent-1 where the pin lives at /opt/ml-amp. "
            f"This process is Python {sys.version.split()[0]}."
        )
    pin = read_pin(source)
    if pin is not None and pin != APPLE_PIN:
        raise AppleUnavailable(f"Apple tree at {source} is {pin}, the required pin is {APPLE_PIN}")
    root = str(source)
    if root not in sys.path:
        sys.path.insert(0, root)
    loaded = {}
    try:
        for name in MODULES:
            loaded[name] = importlib.import_module(name)
        model = loaded["amp.geometry.embodiment.model"]
        # The pinned link_cover reads GRIPPER_CELL, which this commit does not define.
        # The value is only a cache key. Finger radii are capped afterwards for RC10.
        if not hasattr(model, "GRIPPER_CELL"):
            model.GRIPPER_CELL = 0.01
    except Exception as exc:
        raise AppleUnavailable(
            f"importing {name} from {source} on Python {sys.version.split()[0]} failed: "
            f"{type(exc).__name__}: {exc}"
        ) from exc
    _CACHE = {
        "modules": loaded,
        "source": source,
        "pin": pin,
        "python": sys.version.split()[0],
    }
    return _CACHE
