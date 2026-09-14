# Re-expose diagnostic state on the daemon stream (systemd-managed)

The preserved workstream history at
`../../../coordination/archive/face_following_full_history.md` asks the
diagnostic to capture, per 50 Hz sample, the
**daemon-retained `target_body_yaw`** and the **post-IK `target_head_joints[0]`**
alongside the requested target and the measured body yaw — and to verify that
automatic body yaw is actually disabled. It now also captures the Dynamixel
control-table evidence needed to distinguish command conversion, following
error, controller effort and mechanical load.

On daemon **1.10.0**: the `/api/state/(ws/)full` handler computes the two target
fields when asked but its `FullState` model does not declare them, so pydantic
drops them; and `/ws/sdk` commands (`SetAutomaticBodyYawCmd`) are fire-and-forget
— the handler discards the response — so the diagnostic can never confirm from a
reply that the disable took effect.

## What the shim does

`expose_targets.apply()`:

1. swaps the state router's model for a subclass that **explicitly declares**
   `target_body_yaw` and `target_head_joints` and coerces the daemon's real
   runtime types (`target_head_joint_positions` is a **NumPy array**) to
   JSON-safe values in a `mode="before"` validator, so `model_dump_json()` — the
   exact call the full-state WebSocket makes — succeeds. (Earlier `extra="allow"`
   versions preserved the NumPy array and raised `PydanticSerializationError`,
   which the daemon catches by skipping the frame — no samples at all.)
2. wraps `get_full_state` so every frame also carries
   **`automatic_body_yaw_enabled`**, read straight from
   `backend.head_kinematics.automatic_body_yaw` — the value **actually applied
   to the kinematics engine**, not any value the diagnostic sent. If the backend
   cannot report it the field is **serialised as `null`** (never a fabricated
   boolean); `verify_overlay.py`, `check_targets.py` and the diagnostic
   precondition all require an actual `true` / `false` and treat `null` as a
   failure that rolls the install back.
3. resolves `body_rotation` from the backend's runtime name→ID mapping (ID 10
   is only a recorded fallback), then reads it through
   `backend.c.async_read_raw_bytes`, which serializes the
   read through the daemon's existing motor-controller queue. It opens no second
   serial connection and writes no motor register. One controller-bound
   background poller owns all reads, including failures, at no more than 5 Hz;
   WebSocket consumers only copy its cache. Identity, firmware, active mode,
   limits and PID/feedforward settings refresh every 5 seconds and carry a
   fingerprint/revision. Goal Position, trajectories, Present
   Position/Velocity/PWM/Current, signed Bus Watchdog, voltage, temperature and
   decoded Moving Status refresh at 5 Hz. An over-period read is followed by at
   least 20 ms idle time rather than another immediate queue submission. Poll
   counters expose distinct successes/failures and the 50 Hz stream carries
   snapshot age.

It changes no robot behaviour, writes nothing under `site-packages`, and affects
only the **`/api/state/ws/full` WebSocket** stream (what the diagnostic and
`verify_overlay.py` consume; the REST `/api/state/full` route keeps its
`-> FullState` response-model stripping, which the diagnostic does not use).

`sitecustomize.py` applies it automatically at interpreter start-up when its
directory is on `PYTHONPATH`.

## Composing with the corrected-daemon overlay

This robot runs the corrected daemon via the `frame_pose_sync.conf` drop-in,
which **also** assigns `PYTHONPATH` (to the patched `reachy_mini` source dir).
systemd applies drop-ins in lexicographic filename order and keeps the **last**
`Environment=` for a variable, so the shim's drop-in:

- is named **`zz-movement-diagnostic-targets.conf`** so it sorts *after*
  `frame_pose_sync.conf` — its `PYTHONPATH` is the one systemd keeps;
- sets `PYTHONPATH` to `<shim dir>:<the value it overrides>`, i.e. it **composes
  in** the `frame_pose_sync` dir rather than dropping it. `dropin_plan.py` holds
  that logic (and is unit‑tested).

`frame_pose_sync.conf` is never read‑modify‑written or removed by this tool.

## Install / status / uninstall (on the daemon host, as root)

```
sudo ./manage.sh install    [--unit reachy-mini-daemon.service] [--host 127.0.0.1]
                            [--port 8000] [--daemon-python /venvs/mini_daemon/bin/python]
     ./manage.sh status      [--unit ...]
sudo ./manage.sh uninstall  [--unit ...]
```

`install`:

1. copies `expose_targets.py` + `sitecustomize.py` to `/opt/movement-diagnostic-instrument/`;
2. reads the service's current effective `PYTHONPATH` and the `frame_pose_sync`
   dir; records `reachy_mini.__file__` **before** any change;
3. writes `<unit>.d/zz-movement-diagnostic-targets.conf` with
   `Environment=PYTHONPATH=<shim dir>:<current effective value>` — composing in
   the corrected‑overlay dir; it changes no other variable and not `ExecStart` /
   `User` / `WorkingDirectory`;
4. `systemctl daemon-reload && restart`, then **live‑verifies with the daemon's
   own Python** (`--daemon-python`, default `/venvs/mini_daemon/bin/python`)
   **and the service's resolved `PYTHONPATH`** — so `verify_overlay.py`'s own
   `import reachy_mini` resolves exactly as the running daemon does.
   `verify_overlay.py` must confirm the target fields,
   `automatic_body_yaw_enabled`, and at least five distinct motor polls with
   ≥80% success plus a fresh successful final `body_motor_diagnostics` snapshot
   on the stream
   **and** that `reachy_mini` still resolves under the corrected‑overlay dir
   (unchanged from step 2). `dropin_plan.py verify` also checks the resolved
   `PYTHONPATH` still contains both dirs;
5. **any verification failure rolls back**: the drop-in and install dir are
   removed, the service is reloaded/restarted, and `install` exits non‑zero.

`status` shows the `frame_pose_sync` state, the drop-in, the effective
`PYTHONPATH`, and a live `verify_overlay.py` probe (daemon Python).

`uninstall` removes only the shim drop-in and install dir (never
`frame_pose_sync.conf` or unrelated service config), restarts, and verifies the
instrumented fields are gone while the corrected overlay is still active.

Add `--dry-run` to print every step (incl. the composed `PYTHONPATH` and the
drop-in name) without changing anything.

## Verify by hand

```
/venvs/mini_daemon/bin/python verify_overlay.py <host> <port> [<corrected-overlay dir>]
/venvs/mini_daemon/bin/python check_targets.py  <host> <port>
```
Both exit 0 only when all required instrumented fields and poll-level health are valid;
`verify_overlay.py` additionally checks the corrected overlay is not shadowed.

## If you do not install the shim

The diagnostic **refuses to move**: `verify_measurement_preconditions` cannot
read `automatic_body_yaw_enabled` (missing field → precondition fails), and the
target chain would be `null`. The `--dry-run` and the offline test suite do not
need the shim.
