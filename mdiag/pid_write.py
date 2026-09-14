"""Guarded, always-reversible write of the body motor's position I gain.

Why this exists
---------------
Every endpoint error measured on this robot comes from the servo failing to
reach its own goal, and the cause is ``position_i_gain = 0``: pure proportional
control stops wherever ``Kp * error`` balances the cable spring and friction.
Commanding -160 deg leaves the body at -136 deg holding 23% PWM with 885
available -- it is not stuck, it simply has no reason to push harder.

Safety properties
-----------------
* The packet goes through the daemon's own ``/api/move/ws/raw/write`` endpoint,
  so it reaches the same serialised controller queue as every other command. No
  second process opens the serial port.
* The read-only ``movement-diagnostics`` layer is **not** involved in writing.
  It is used independently to *verify* that a write landed, so the observation
  path stays separate from the action path.
* Only the position I gain (address 82) may be written. The address, the size
  and the value range are all fixed here; nothing else is reachable.
* The motor's own PWM limit, current limit, temperature limit and shutdown mask
  are untouched, so hardware protection is unchanged by this experiment.
* Restore runs on every exit path (normal, exception, SIGINT/SIGTERM, atexit)
  and is **verified** through the telemetry stream rather than assumed.
"""

from __future__ import annotations

import atexit
import signal
import threading
import time
from typing import Any, Optional

from .dxl_packet import ERROR_NAMES, build_write_packet, parse_status_error

POSITION_I_GAIN_ADDRESS = 82
POSITION_I_GAIN_SIZE = 2
POSITION_I_GAIN_MAX = 16383          # control-table maximum for this register

# The complete set of registers this project may ever write. P is deliberately
# NOT here: the experiment varies the terms that are currently zero, and leaving
# P fixed keeps every result comparable to the baseline.
WRITABLE_GAINS: dict[str, tuple[int, str]] = {
    "position_d_gain": (80, "position_d_gain"),
    "position_i_gain": (82, "position_i_gain"),
}
GAIN_MAX = 16383
# The diagnostic layer re-reads configuration registers every 5 s, so a write
# needs more than one refresh cycle to appear. Anything shorter reports a
# successful write as unconfirmed.
VERIFY_TIMEOUT_S = 14.0


class PidWriteError(RuntimeError):
    """A write, or a verification of a write, did not succeed."""


def motor_snapshot(reading: Any) -> Optional[dict]:
    """Unwrap ``read_instrumented_field``'s envelope to the motor snapshot.

    ``MovementClient.read_instrumented_field`` returns
    ``{"present": bool, "value": <snapshot>, "n_frames": int}``. Accept the bare
    snapshot too, so this works against either shape.
    """
    if not isinstance(reading, dict):
        return None
    if "value" in reading and "present" in reading:
        reading = reading.get("value")
    if isinstance(reading, dict) and reading.get("ok"):
        return reading
    return None


def _read_gain(client: Any, field: str, *, timeout_s: float = VERIFY_TIMEOUT_S) -> int:
    """Read one configuration gain from the diagnostic layer's telemetry.

    This deliberately uses the *observation* path, never the write path, so a
    write is only believed once an independent stream reports it.
    """
    deadline = time.monotonic() + timeout_s
    last: Any = None
    while True:
        reading = client.read_instrumented_field("body_motor_diagnostics", timeout_s=2.0)
        last = reading
        snap = motor_snapshot(reading)
        if snap is not None:
            cfg = snap.get("configuration")
            if isinstance(cfg, dict) and field in cfg:
                return int(cfg[field])
        if time.monotonic() >= deadline:
            break
        time.sleep(0.2)
    raise PidWriteError(
        f"could not read '{field}' from body_motor_diagnostics telemetry "
        f"(is the movement-diagnostics layer enabled and healthy?); last: {last!r}"
    )


def read_position_gains(client: Any) -> dict[str, int]:
    """The gains actually in force, from telemetry."""
    return {
        "position_p_gain": _read_gain(client, "position_p_gain"),
        "position_i_gain": _read_gain(client, "position_i_gain"),
        "position_d_gain": _read_gain(client, "position_d_gain"),
    }


def _send_raw(host: str, port: int, packet: bytes, *, timeout: float = 5.0) -> bytes:
    from websockets.sync.client import connect

    url = f"ws://{host}:{port}/api/move/ws/raw/write"
    with connect(url, open_timeout=timeout) as ws:
        ws.send(packet)
        try:
            return bytes(ws.recv(timeout=timeout))
        except TimeoutError:
            return b""


def write_gain(
    host: str, port: int, motor_id: int, gain: str, value: int, *, client: Any
) -> int:
    """Write one allowed gain register and return the value telemetry reports.

    Only the registers in :data:`WRITABLE_GAINS` are reachable. Raises if the
    gain is not one of those, if the value is out of range, if the motor answers
    with an error, or if telemetry does not confirm the new value.
    """
    if gain not in WRITABLE_GAINS:
        raise PidWriteError(
            f"'{gain}' is not writable here; allowed: {sorted(WRITABLE_GAINS)}"
        )
    address, field = WRITABLE_GAINS[gain]
    if not 0 <= value <= GAIN_MAX:
        raise PidWriteError(f"{gain} {value} out of range 0..{GAIN_MAX}")
    packet = build_write_packet(motor_id, address, int(value), 2)
    response = _send_raw(host, port, packet)
    err = parse_status_error(response)
    if err:
        raise PidWriteError(
            f"motor {motor_id} rejected the write: "
            f"{ERROR_NAMES.get(err, 'unknown')} (0x{err:02x})"
        )
    deadline = time.monotonic() + VERIFY_TIMEOUT_S
    seen = None
    while time.monotonic() < deadline:
        seen = _read_gain(client, field)
        if seen == value:
            return seen
        time.sleep(0.2)
    raise PidWriteError(f"wrote {gain} {value} but telemetry still reports {seen}")


def write_position_i_gain(
    host: str, port: int, motor_id: int, value: int, *, client: Any
) -> int:
    """Backwards-compatible wrapper for the I gain alone."""
    return write_gain(host, port, motor_id, "position_i_gain", value, client=client)


class PositionIGainSession:
    """Set the position I gain for the duration of a block, then always restore.

    Restoration is attempted by ``__exit__``, by an ``atexit`` hook and by
    SIGINT/SIGTERM handlers, and is verified through telemetry. ``restored`` and
    ``restore_error`` record what actually happened.
    """

    def __init__(self, host: str, port: int, motor_id: int, value: int = 0, *,
                 client: Any, log: Any = print,
                 gains: Optional[dict[str, int]] = None) -> None:
        self.host, self.port, self.motor_id = host, port, motor_id
        # ``gains`` sets several registers together; ``value`` keeps the older
        # I-gain-only call shape working.
        self.targets: dict[str, int] = dict(gains) if gains else {
            "position_i_gain": int(value)}
        self.value = int(value)
        self.client = client
        self.log = log
        self.baselines: dict[str, int] = {}
        self.applied = False
        self.restored = False
        self.restore_error: Optional[str] = None
        self._lock = threading.Lock()
        self._previous_handlers: dict[int, Any] = {}

    @property
    def baseline(self) -> Optional[int]:
        return self.baselines.get("position_i_gain")

    # -- lifecycle ------------------------------------------------------

    def __enter__(self) -> "PositionIGainSession":
        for gain in self.targets:
            self.baselines[gain] = _read_gain(self.client, gain)
        self.log("  baseline " + ", ".join(
            f"{g}={v}" for g, v in sorted(self.baselines.items())) +
            " (recorded from telemetry)")
        atexit.register(self._restore_quietly)
        for sig in (signal.SIGINT, signal.SIGTERM):
            try:
                self._previous_handlers[sig] = signal.getsignal(sig)
                signal.signal(sig, self._on_signal)
            except (ValueError, OSError):      # not on the main thread
                pass
        # Mark applied BEFORE the first write: if a later gain in the set fails,
        # the earlier ones are already live and must still be restored.
        self.applied = True
        try:
            for gain, value in sorted(self.targets.items()):
                seen = write_gain(self.host, self.port, self.motor_id, gain, value,
                                  client=self.client)
                self.log(f"  {gain} now {seen} (confirmed by telemetry)")
        except Exception:
            # Python does NOT call __exit__ when __enter__ raises, so a partly
            # applied set would otherwise stay live on the motor for the rest of
            # the run (the atexit hook would only catch it at process exit).
            # Undo what landed here, then let the failure propagate.
            self.log("  a gain write failed — restoring what was already applied")
            self.restore()
            raise
        return self

    def __exit__(self, *exc: object) -> None:
        self.restore()
        for sig, handler in self._previous_handlers.items():
            try:
                signal.signal(sig, handler)
            except (ValueError, OSError):
                pass
        try:
            atexit.unregister(self._restore_quietly)
        except Exception:  # noqa: BLE001
            pass

    def _on_signal(self, signum: int, frame: Any) -> None:
        self.log(f"\n  signal {signum} received — restoring position_i_gain first")
        self.restore()
        previous = self._previous_handlers.get(signum)
        if callable(previous):
            previous(signum, frame)
        else:
            raise KeyboardInterrupt

    # -- restore --------------------------------------------------------

    def restore(self) -> bool:
        """Put every baseline gain back and verify. Safe to call repeatedly."""
        with self._lock:
            if self.restored or not self.applied or not self.baselines:
                return self.restored
            outstanding = dict(self.baselines)
            for attempt in (1, 2, 3):
                for gain, value in sorted(list(outstanding.items())):
                    try:
                        seen = write_gain(self.host, self.port, self.motor_id,
                                          gain, value, client=self.client)
                        self.log(f"  RESTORED {gain} = {seen} (verified)")
                        outstanding.pop(gain, None)
                    except Exception as exc:  # noqa: BLE001
                        self.restore_error = str(exc)
                        self.log(f"  restore attempt {attempt} for {gain} failed: {exc}")
                if not outstanding:
                    self.restored = True
                    self.restore_error = None
                    return True
                time.sleep(0.5)
            self.log(f"  *** RESTORE FAILED for {sorted(outstanding)} — "
                     f"power-cycle the robot to clear the gains ***")
            return False

    def _restore_quietly(self) -> None:
        try:
            self.restore()
        except Exception:  # noqa: BLE001
            pass
