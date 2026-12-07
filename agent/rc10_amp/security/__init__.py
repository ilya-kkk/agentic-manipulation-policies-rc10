"""Security helpers owned by the infrastructure agent.

Importing this package does not change the supervisor. `rc10_amp.control` keeps
its own `redact` until the integrator applies
`docs/development/requests/infrastructure-control-redact.md`.
"""

from rc10_amp.security.redact import redact

__all__ = ["redact"]
