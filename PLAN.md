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
- Done (2026-12-05): `mdiag/metrics.py::_first_stillness()` already requires
  2 s of continued stillness (test
  `test_brief_quiet_window_mid_move_is_not_reported_as_settled`). The
  2026-09-11 speed-profile run (`movement_20260911_202908`, now in the
  2026-09-14 archive folder) was recomputed from its saved samples with
  `tools_offline/recompute_speed_profile.py`: the unreliable
  `speed|neg|slow|single` cell is +7.91° (was a false-early 87.36°), in the
  same band as the other -90° cells (+7.91° to +8.17°); `pos|slow|stepped`
  and `neg|slow|stepped` at-stillness errors also move from a false-early
  ∓16.4° to -7.65° / +7.91°. Conclusion unchanged: ±90° ends about 8° short,
  independent of speed and path (superseded for calibration by the later
  ±10°…±100° curve).
- Keep raw generated sessions outside this source repository under the
  workspace `runs/body_movement/` area.

No plan entry authorizes a robot connection or movement.
