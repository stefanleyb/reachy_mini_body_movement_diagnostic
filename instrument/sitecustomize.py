"""Auto-applied re-exposure of the daemon target chain.

Python imports ``sitecustomize`` automatically at interpreter start‑up when it is
on ``sys.path``. ``manage.sh install`` copies this file (and ``expose_targets``)
into a dedicated directory and adds a systemd drop‑in that sets the daemon
service's ``PYTHONPATH`` to ``<that dir>:<the value it overrides>`` — composing
in the robot's existing corrected‑daemon overlay rather than dropping it — so the
running daemon picks the shim up without changing its ``ExecStart``, its other
environment, or anything on disk under ``site-packages``.

Failure here must never take the daemon down — every path is guarded.
"""

try:  # pragma: no cover - exercised only inside the daemon process
    import expose_targets

    expose_targets.apply()
except Exception:  # noqa: BLE001
    pass
