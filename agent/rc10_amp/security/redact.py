"""Redact credentials before they are written to a log or a trace.

The OpenRouter file on this machine is one line whose text matches
``sk-or-v1-`` plus a url-safe body. The control key is a url-safe token that
does not use that prefix. This module covers both shapes. It does not print
the secret it was given.
"""

from __future__ import annotations

import os
import re
from pathlib import Path

_SK = re.compile(r"sk-[A-Za-z0-9_-]{8,}")
_MIN_SECRET = 20


def _read_secret_file(path: str) -> str:
    if not path:
        return ""
    file = Path(path)
    try:
        if not file.is_file():
            return ""
        text = file.read_text(encoding="utf-8").strip()
    except OSError:
        return ""
    if len(text) < _MIN_SECRET or any(ch.isspace() for ch in text):
        return ""
    return text


def secrets_from_env(environ: dict | None = None) -> list[str]:
    """Secret values currently available to this process, longest first.

    Values shorter than 20 characters are ignored so a placeholder cannot
    blank unrelated text. The returned list is for redaction only.
    """
    env = os.environ if environ is None else environ
    found: list[str] = []
    for name in ("OPENROUTER_API_KEY", "RC10_CONTROL_KEY"):
        value = env.get(name, "").strip()
        if len(value) >= _MIN_SECRET and value not in found:
            found.append(value)
    for name in ("OPENROUTER_API_KEY_FILE", "RC10_CONTROL_KEY_FILE"):
        value = _read_secret_file(env.get(name, ""))
        if value and value not in found:
            found.append(value)
    found.sort(key=len, reverse=True)
    return found


def redact(text, secrets: list[str] | None = None):
    """Return ``text`` with known secrets and ``sk-`` tokens replaced.

    Non-strings pass through, matching the supervisor's current helper.
    """
    if not isinstance(text, str):
        return text
    for secret in secrets if secrets is not None else secrets_from_env():
        if secret and secret in text:
            text = text.replace(secret, "[redacted]")
    return _SK.sub("[redacted]", text)
