# Body-Movement Diagnostic Plan

## Responsibility

Provide bounded body-motion profiles, safety checks, capture and reporting. The
daemon instrumentation implementation belongs to the separate daemon-layer
repository; this tool consumes its telemetry contract.

## Open work

- Complete the staged calibrated A-goto command-response profile only under the
  workstream's explicit hardware preconditions.
- Correct `mdiag/metrics.py::_first_stillness()` before relying on the affected
  post-hoc endpoint metric.
- Keep raw generated sessions outside this source repository under the
  workspace `runs/body_movement/` area.

No plan entry authorizes a robot connection or movement.
