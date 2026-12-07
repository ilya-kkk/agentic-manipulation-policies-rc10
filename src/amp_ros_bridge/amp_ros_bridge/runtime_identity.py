"""Identify the bridge source loaded from the Compose checkout."""
import hashlib
import subprocess


def source_identity(root, mode):
    digest = hashlib.sha256()
    for key in ("src", "compose.yaml", "Dockerfile"):
        base = root / key
        for path in sorted(base.rglob("*")) if base.is_dir() else [base]:
            if path.is_file() and "__pycache__" not in path.parts:
                digest.update(path.relative_to(root).as_posix().encode() + b"\0")
                digest.update(path.read_bytes())
    try:
        commit = subprocess.check_output(
            ["git", "-c", f"safe.directory={root}", "-C", str(root), "rev-parse", "HEAD"],
            text=True, timeout=2, stderr=subprocess.DEVNULL).strip()
    except (OSError, subprocess.SubprocessError):
        commit = None
    from .apple_perception.runtime import amp_source_root, read_pin
    apple = amp_source_root()
    return {"source_sha256": digest.hexdigest(), "commit_sha": commit,
            "bridge_apple_sha": read_pin(apple) if apple else None, "mode": mode}
