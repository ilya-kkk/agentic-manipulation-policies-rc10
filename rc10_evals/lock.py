"""Exclusive lock for a live simulator. A failed acquire is not a pass."""

from __future__ import annotations

import fcntl
import json
import os
from pathlib import Path


class SimLock:
    def __init__(self, path: Path, branch: str):
        self.path = Path(path)
        self.branch = branch
        self.held = False
        self._handle = None

    def acquire(self) -> tuple[bool, str]:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._handle = self.path.open("a+")
        try:
            fcntl.flock(self._handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            self._handle.seek(0)
            holder = self._handle.read()
            self._handle.close()
            self._handle = None
            self.held = False
            return False, holder
        payload = json.dumps({"pid": os.getpid(), "branch": self.branch})
        self._handle.seek(0)
        self._handle.truncate()
        self._handle.write(payload)
        self._handle.flush()
        self.held = True
        return True, payload

    def release(self) -> None:
        if self._handle is None:
            self.held = False
            return
        self._handle.seek(0)
        self._handle.truncate()
        self._handle.flush()
        try:
            self.path.unlink()
        except FileNotFoundError:
            pass
        fcntl.flock(self._handle.fileno(), fcntl.LOCK_UN)
        self._handle.close()
        self._handle = None
        self.held = False
