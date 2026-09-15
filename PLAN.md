# Body-Movement Diagnostic Plan

## Responsibility

Provide bounded body-motion profiles, safety checks, capture and reporting. The
daemon instrumentation implementation belongs to the separate daemon-layer
repository; this tool consumes its telemetry contract.

## Required sibling repository

This repository does **not** stand alone. `instrument/expose_targets.py`,
`verify_overlay.py` and `check_targets.py` are symbolic links into the
`movement-diagnostics` layer of `platform/reachy_mini_daemon_layers`, so the
file deployed here and the file the layer manager installs cannot drift apart.
A clone without that sibling has three dangling links, and `instrument/manage.sh`
reads them as `${HERE}/<name>` — so the failure would otherwise appear part-way
through a robot deployment.

Provide the catalog as the workspace sibling, or set `REACHY_LAYER_CATALOG_DIR`.
`tests/test_instrument_layer_links.py` checks this locally and up front.

## Open work

- Complete the staged calibrated A-goto command-response profile only under the
  workstream's explicit hardware preconditions.
- Correct `mdiag/metrics.py::_first_stillness()` before relying on the affected
  post-hoc endpoint metric.
- Keep raw generated sessions outside this source repository under the
  workspace `runs/body_movement/` area.

No plan entry authorizes a robot connection or movement.
