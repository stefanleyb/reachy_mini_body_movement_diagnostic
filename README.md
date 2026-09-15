# Body-movement convergence diagnostic

A separate, single-purpose local tool for the Reachy Mini body-following
workstream. It isolates body motion from face detection and compares the two
motion paths the app actually uses, at identical endpoints, recording the full
requested → daemon-retained → post-IK → measured target chain at 50 Hz.

Current workstream brief:
[`../../coordination/workstreams/face-and-body/BRIEF.md`](../../coordination/workstreams/face-and-body/BRIEF.md).
The preserved implementation account is in
[`../../coordination/archive/face_following_full_history.md`](../../coordination/archive/face_following_full_history.md)
*Body-movement convergence diagnostic — implementation plan*. This is **not** body-following
version 0.10: it never runs the handoff controller, has no face inputs, and
changes no PID / calibration / limits / daemon code. It is not a Hugging Face
Space and is not meant to be published.

## What it measures

| Method | What it is | Path |
|---|---|---|
| `A_GOTO` | the app's Zone-A 1.5 s min-jerk `goto` | `POST /api/move/goto` with **`head_pose` and `body_yaw` together** (`minjerk`); UUID + completion/failure recorded |
| `B_STEP` | the app's Zone-B one-shot absolute `set_target` | `POST /api/move/set_target` with **`target_head_pose` and `target_body_yaw` together**; the REST route returns an explicit `ok` / `ignored` ack; the target is **not** resent |
| `B_STREAM` | deterministic moving-target stress case | `set_target` (head + body together) in 1° steps at ≤ 20 Hz toward the same endpoint, then one unchanged final target |

### Every body command carries a canonical upright head pose

The 2026-09-10 robot attempt was rejected because the body `goto`s were sent
with `head=None`. The daemon's `GotoMove` then substitutes the *currently
measured* head pose and re-commands it through IK for the whole move, so a
head that had drifted was captured and driven further — the head crept down
into the body at large body yaws.

The fix: **every** body command — every setup `goto`, every measured `A_GOTO`,
the `B_STEP` one-shot, **every** `B_STREAM` step, the body hold and the
return-to-zero — is sent with an explicit canonical head pose:
`x = y = z = 0`, `roll = pitch = 0`, world-frame head **yaw = commanded body
yaw**. Head-relative yaw stays `0` (head straight forward *with* the robot) and
the Stewart platform stays at its neutral joints for the whole trajectory.
`head=None` is never sent and a head target is never built from the measured
pose. Proven offline before any run — see *Offline kinematics proof* below.

## The matrix (`mdiag/trials.py`)

Three blocks, each with an operator confirmation/rest before it:

1. **central** — ordinary central travel `0 → ±28 / ±30 / ±32°`, every variant by
   `A_GOTO`, `B_STEP` and `B_STREAM` (18 moves).
2. **direction** — the same `±45°` endpoint approached from below (starts
   `±13 / ±15 / ±17°`) and from above (starts `±47 / ±49 / ±50°`), each pair by
   `A_GOTO` and `B_STEP` (24 moves).
3. **correction** — Run-8-sized closing corrections `±43→46` (3°),
   `±44→48` (4°), `±45→50` (5°), each pair by `A_GOTO` and `B_STEP` (12 moves).

54 measured moves. Every family is mirrored left/right and is never pooled
before inspection; every family has exactly three matched occurrences (the three
predetermined variants). Within one occurrence the identical (start, target)
pair is run by every method assigned to that family, in a **counterbalanced**
order (central rotates `A,B_STEP,B_STREAM` / `B_STEP,B_STREAM,A` /
`B_STREAM,A,B_STEP`; two-method families alternate A-first / B-first per
occurrence and reverse that on the mirrored side). Every commanded target in
this legacy matrix remains within ±50°.

### Separate end-range capability profile

`./run --end-range --host <robot>` is a separate, focused profile. It runs only
slow 4.5 s `A_GOTO` movements from a measured near-zero setup to ±70°, ±80°
and ±90°, twice per side (12 measured movements). The second repetition
reverses side order. The three magnitudes are separate blocks, so live execution
requires operator confirmation and a rest before advancing from 70° to 80° and
then 90°. It keeps the same explicit upright, body-forward head pose and records
the same requested → daemon → post-IK → measured chain. Its
measured-yaw abort is ±95°; all other telemetry, pose, command, cleanup and
operator-confirmation protections remain unchanged. This profile characterizes
whether the body can move beyond the app's ±80° cap. It does not change that
cap and is not a face-following run.

### Body-yaw calibration profile

`./run --calibration-profile --host <robot>` makes one normal-speed centred movement
to each of ±10°, ±20° … ±100°. Each trial returns to measured near-zero first;
left and right remain separate in the output. It reuses the existing canonical
upright-head pose, telemetry, abort, cleanup, and operator confirmations. This
profile only measures the command-to-position curve; it applies no correction.
After the mandatory wake/head-clear confirmation, the complete sweep runs
without per-angle prompts.

The diagnostic contains no calibration correction. When the independently
managed daemon calibration layer is enabled, this same `--calibration-profile`
command supplies ordinary logical targets and records the daemon's logical
target, corrected joint-0 target, and measured endpoint. This prevents two
different correction implementations from being composed accidentally.

### Calibrated command-response profile

`./run --command-response-profile --host <robot>` is the focused follow-up for
the remaining A-goto endpoint discrepancy with the permanent calibration layer
active. It runs 18 mirrored `A_GOTO` trials in three operator-gated blocks,
varying one factor at a time:

| Block | Held fixed | Varied |
|---|---|---|
| distance | origin 0°, nominal average 20°/s | ±10°, ±30°, ±60° travel |
| velocity | origin 0°, 30° travel | 10°/s, 20°/s, 30°/s, mirrored |
| origin | 20° travel, nominal average 20°/s | starts −40°, 0°, +40°, both directions |

“Velocity” here means commanded distance divided by minimum-jerk `goto`
duration; a minimum-jerk trajectory does not have constant instantaneous
velocity. Every trial records that duration and nominal average speed alongside
the requested target, daemon-retained target, post-IK joint-0 target, motor
Goal/Present evidence and measured endpoint. The repeated 0→±30° at 20°/s
cell appears in two blocks intentionally as a small sequence/warm-up check.

Face tracking and automatic body yaw remain disabled for the entire profile.
The daemon face-loss safety layer may remain installed and active: because this
profile does not run head tracking, it has no face-loss episode to classify and
does not alter the body test path.

An invalid cell (bad/unsettled start, incomplete telemetry, ignored command,
**unsafe head pose**) is repeated **at most once**, at the end of its block.
Otherwise the missing / invalid evidence is preserved and reported — never
repeated until a preferred result appears.

## Staged execution — canary first, matrix last

The 54-trial matrix is **never** the default and **never** the first robot run.

```
./run --canary A_GOTO:pos --host <robot>    # straighten, test 0 → +10°, stop
./run --matrix --host <robot>               # the full 54-trial comparison
./run --end-range --host <robot>            # separate slow ±70/±80/±90° check
./run --command-response-profile --host <robot> # 18 origin/distance/velocity A gotos
```

`--canary METHOD:DIR` (`METHOD` = `A_GOTO` | `B_STEP` | `B_STREAM`, `DIR` =
`pos` | `neg`) first commands canonical upright head/body neutral and waits for
that setup goto to complete and settle. It then runs **one measured** movement,
fixed `0° → ±10°`, followed by return-to-neutral, sleep, and result writing.
The intended hardware sequence is: one positive `A_GOTO` canary
→ physically review; one negative → review; positive + negative `B_STEP`,
reviewed individually; positive + negative `B_STREAM`, reviewed individually.
Only after all six are physically confirmed safe may `--matrix` be considered.

With neither `--canary` nor `--matrix` (nor `--preflight`) the tool prints the
three modes and exits without moving anything. `--only-blocks` implies
`--matrix`.

## Mandatory wake and physical confirmation

The robot boots with its head folded inside the body and motors off. Before the
tool may command anything it runs the mandatory sequence from `../../AGENTS.md`:

1. set motor mode `enabled` via the daemon, and **verify** `enabled`;
2. request the standard daemon `wake_up` motion;
3. **you physically confirm the head is fully clear of the body and upright.**

An accepted wake request or a returned move UUID is *not* proof of wake — when
motors are disabled the request is accepted without the robot moving. The tool
will not proceed past step 3 without your typed confirmation. `--dry-run` skips
this (there is no robot); a real run never does.

For the whole measurement the tool disables daemon head tracking and automatic
body yaw.

Daemon 1.10.0 `/ws/sdk` commands — including `SetAutomaticBodyYawCmd` — are
**fire-and-forget**: the handler discards the response callback, so no
acknowledgement is ever sent. The tool therefore (1) **sends** the disable with
the normal SDK command — a transport/send exception is a hard failure — and then
(2) **verifies from the instrumented state stream** that the shim's
`automatic_body_yaw_enabled` field (which the shim reads straight from
`backend.head_kinematics.automatic_body_yaw` — the value *actually applied*, not
the value sent) reads `false`, within a short bounded timeout. A missing field,
a value that stays `true`, a stale/empty stream, or an unreadable stream all
refuse movement. **The instrument/ shim must be installed** for this
verification (and for the target chain) — a real run refuses to move without it.
Both the send outcome (recorded as a *send*, never an ack) and the verified
state go in `manifest.json`. During cleanup the tool restores the ordinary
default (automatic body yaw on); it does not read or restore the *prior* state.

## Safety

- refuses to move unless the daemon reports `motor_control_mode: enabled`;
- refuses to move unless the authoritative move-updates stream
  (`/api/move/ws/updates`) is connected — it is the only trustworthy source of a
  goto's terminal result;
- keeps every commanded target within ±50°;
- **every setup and measured `goto` is started non-blockingly and polled**, so
  body-yaw / head-body-separation / motor-mode / telemetry-loss checks run
  continuously *while the movement is happening*;
- a `goto` counts as done only on an authoritative `move_completed` event.
  `failed`, `cancelled`, `timeout`, or `unknown` (move gone from the running
  list with no event, or the update stream down) all **abort** — completion is
  never inferred from a move disappearing from `/api/move/running`;
- **aborts** on measured `|body yaw| > 55°` in the legacy modes or `> 95°`
  in the explicit end-range profile, raw head/body separation `> 60°`, a
  motor-mode change, an ignored/failed command, a non-authoritative goto result,
  loss of the move-updates stream, or loss of state telemetry (> 1.5 s);
- **at every safety poll** compares the complete present head pose with the
  canonical upright, body-forward pose for the measured body yaw and **aborts**
  if: head-pose or head-joint telemetry is missing/incomplete; head pitch or
  roll leaves ±12°; head translation leaves 2 cm; head-relative yaw leaves ±15°;
  or the target Stewart joints depart from the proven neutral values by
  > 0.05 rad. A trial is **never** reported `ok` if the complete robot pose was
  unsafe at any sample — its status becomes `unsafe_head_pose`;
- on normal completion **or** abort — and on any exit after a successful wake,
  including a failure in the measurement preconditions, capture start-up or the
  initial telemetry check: stops the active move, holds the measured body yaw,
  then does **one** slow body-only `goto` back to zero, then offers the normal
  sleep / motor-disable step. Sleep is offered only after measured yaw remains
  within ±4° with no more than 0.6° range over a continuous 0.8-second trailing
  window; outside that band or without stillness, cleanup remains fail-closed;
- never opens a second serial connection to the motor controller — all motion
  and diagnostic reads go through the daemon's existing serialized controller
  queue;
- the temporary diagnostic layer resolves the body motor from the daemon's
  runtime mapping and uses one controller-bound background poller. Dynamic
  registers and failures are limited to 5 Hz; identity/configuration/PID refresh
  every 5 seconds with a fingerprint and change revision. Distinct
  configurations are persisted immediately in `motor_configurations.json` and
  also included in the final session manifest; rows retain the fingerprint,
  dynamic snapshot, age and poll-health counters. The earlier manifest value is
  explicitly named `active_pid: unavailable_in_pre_capture_probe`; it points to
  the authoritative later evidence under
  `summary.capture.motor_configurations` rather than claiming the layer cannot
  obtain active gains.

**Ctrl-C** at any time interrupts safely: the current move is stopped, the body
is held, then eased back to zero through the normal cleanup.

### Offline kinematics proof (before any run)

`mdiag/kinematics_check.py` runs the **same `AnalyticalKinematics`
(`automatic_body_yaw=False`) the robot's daemon uses** over every command the
selected run will issue — setup / measured / every 1° stream step / hold /
return, *and* intermediate `GotoMove` min-jerk trajectory points — and asserts
post-IK joint 0 == commanded body yaw and joints 1–6 stay at their neutral
values. `--preflight` and every `--canary` / `--matrix` run perform this proof
and **refuse to move** if it fails or if `reachy_mini` is not importable. Run it
directly with `../../.venv/bin/python -m mdiag.kinematics_check`.

## Output

```
../../runs/body_movement/results/movement_YYYYmmdd_HHMMSS/
    manifest.json     run config, environment, daemon + kinematics identity,
                      PID status, the full planned matrix, initial tracking state
    motor_configurations.json
                      each distinct body-motor configuration, persisted when seen
    events.jsonl      timestamped events: block start/confirm, each command +
                      ack, goto UUID/status, stillness, aborts, cleanup
    samples.jsonl     raw 50 Hz rows: requested target, command ack,
                      daemon target_body_yaw, post-IK target_head_joints[0] and
                      all 7 target head joints, measured body yaw + present joint
                      0 + all 7 present head joints, complete present head pose
                      (x,y,z,roll,pitch,yaw) + head_pose_complete, head world +
                      head-relative yaw, monotonic + daemon timestamps,
                      trial/method/block/occurrence/phase, move UUID/status,
                      control mode, errors, and the latest cached body-motor
                      dynamic snapshot, configuration fingerprint, poll health
                      and age. Configurations are also included in final
                      `manifest.json` under `summary.capture.motor_configurations`
    trials.json       every trial's derived metrics, preserved individually
    summary.md        per-cell range + median (never only a pooled average),
                      matched-pair comparison, interpretation gates OBSERVED
    summary.csv       one row per trial for spreadsheet analysis
```

Derived per trial: requested→daemon and daemon→post-IK target differences,
movement onset, time to first stillness, endpoint error at first stillness and
0.5 / 1.0 / 2.0 s later, peak velocity, overshoot, reversals, whether the
daemon-retained target changed after the command, start-position validity, and
the worst canonical head-pose deviation (pitch / roll / translation /
relative-yaw / Stewart-target) with a safe/unsafe verdict.

### The instrument/ shim is required

On daemon **1.10.0** the `/api/state/(ws/)full` route computes
`target_body_yaw` / `target_head_joints` when asked but its `FullState`
response model does not declare them, so they are dropped; and `/ws/sdk` is
fire-and-forget so `SetAutomaticBodyYawCmd` is never acknowledged.

[`instrument/`](instrument/) is an **optional-to-nobody, reversible,
writes-nothing** shim that adds read-only fields to the WebSocket
full-state stream: `target_body_yaw`, `target_head_joints` (declared and coerced
from the daemon's NumPy runtime types so `model_dump_json()` succeeds), and
**`automatic_body_yaw_enabled`** — read straight from
`backend.head_kinematics.automatic_body_yaw`, the value *actually applied* by
the kinematics engine — plus cached body-motor control-table evidence from one
controller-bound 5 Hz poller. Installed
**through systemd**, preserving the daemon's
normal `ExecStart` / environment:

```
sudo instrument/manage.sh install    --unit reachy-mini-daemon.service
     instrument/manage.sh status
sudo instrument/manage.sh uninstall
```

`install` adds a drop-in (`zz-movement-diagnostic-targets.conf`, named to sort
**after** the robot's existing `frame_pose_sync.conf` corrected-daemon overlay,
which also sets `PYTHONPATH`) whose value is `<shim dir>:<the value it
overrides>` — composing in, not dropping, the corrected overlay. After restart
it **live-verifies with the daemon's own Python and effective `PYTHONPATH`**
that all required instrumented fields are valid on the stream *and* `reachy_mini`
still resolves from the corrected overlay; **any failure rolls back** and exits
non-zero. `uninstall` removes only the shim (never `frame_pose_sync.conf` or
unrelated service config) and verifies the fields are gone with the overlay
still active. See [`instrument/README.md`](instrument/README.md).

Without the shim the diagnostic **refuses to move** — it cannot verify
automatic body yaw is off or capture the target chain.

## Usage

```
./run --dry-run --canary A_GOTO:pos              # rehearse one canary, no robot
./run --preflight --host reachy-mini.local       # read-only status + kinematics proof
./run --canary A_GOTO:pos --host reachy-mini.local   # ONE staged movement (watch it)
./run --matrix --host reachy-mini.local          # full 54-trial matrix (after all canaries)
./run --end-range --host reachy-mini.local       # separate 12-trial ±70/80/90 profile
./run --calibration-profile --host reachy-mini.local # centred ±10..100 sweep
```

Flags: `--canary METHOD:DIR`, `--matrix`, `--end-range`, `--only-blocks
central,direction,correction` (implies `--matrix`), `--hardware-config PATH`,
`--results-dir PATH`, `--bell`, `--port`.

`./run` finds a Python that actually has the dependencies (`numpy`, `scipy`,
`requests`, `websockets`, `reachy_mini`) — the workspace's `../../.venv` or, **on
the Reachy Mini**, `/venvs/apps_venv/bin/python` / `/venvs/mini_daemon/bin/python`
— and prints which interpreters it tried if none qualify. Override with
`MVDIAG_PYTHON=/path/to/python ./run …`, or run
`<that python> movement_diagnostic.py …` directly. The system `python3` will
**not** work (no `numpy` / `reachy_mini`).

## Tests

```
../../.venv/bin/python -m unittest discover -s tests
```

Stdlib `unittest` only — nothing is installed into `.venv`. Covers trial
generation / repetitions / variants / counterbalancing / mirroring, 50 Hz state
capture (full head pose + all 7 present and target head joints), per-trial
metrics, validity rules, settle timeouts, every abort condition, the one-retry
rule, cleanup return-to-zero, a full dry-run session, the reversibility of the
optional instrument shim, and the 2026-09-10 correction: every client body
command carries the matching canonical head pose (`head=None` on no path);
streamed commands move head and body yaw together; the fake models a head that
stays straight *relative to the body*; missing head telemetry and injected
pitch / roll / translation / relative-yaw / Stewart-target deviations each
abort; an unsafe head pose can never yield trial status `ok`; each canary runs
one measured movement after explicit neutral setup, then cleanup; and the
complete planned trajectory passes the real `AnalyticalKinematics` invariant.

## Not done here

This tool does not perform face-following or body-following, does not tune the
controller, and does not choose the Zone-B relief / completion / latch policy.
Its `summary.md` reports each interpretation gate as an **observation**; picking
the `0.10` policy is a separate, later, evidence-backed decision
(`../../coordination/archive/face_following_full_history.md`).
