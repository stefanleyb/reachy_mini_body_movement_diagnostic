# Technical review · Body movement diagnostic

Reviewed the December 5 recomputation in `494542b`. I ran the new script on the archived `movement_20260911_202908` data. It reproduced +7.91° for `speed|neg|slow|single` and the +7.91° to +8.17° range for the negative-side cells. The change adds an offline analysis entry point. The stillness fix was already in `mdiag/metrics.py`, and all 17 targeted metric tests passed.

## Findings

### P3 · Fail the recomputation when required evidence is missing

The helper silently succeeds when no qualifying speed-profile trials are present. If a matching command event is missing or duplicated, it prints a line and continues, and can still return exit 0 for a partial table. I verified the zero-trial case with empty diagnostic inputs. For reuse, require a non-empty set of qualifying trials and one matching event per trial. Print a completeness summary, return a nonzero status for incomplete evidence, and retain the values computed from valid trials for investigation. The archived inputs used for the December conclusion produced all eight rows. [Recompute helper](tools_offline/recompute_speed_profile.py#L9) · [Recorded conclusion](PLAN.md#L29)

### P3 · Update the instrument test for the current stock state schema

The legacy test requires the stock `FullState` model to discard `target_body_yaw`. The field survived validation and serialization with both the shared SDK and the exported `v1.15.1` source. Test the extension-only field and the relevant stock route options explicitly, with any genuine version difference documented. This test predates the December recomputation. [Instrument test](tests/test_instrument.py#L271) · [Stock state route](../../upstream/reachy_mini/src/reachy_mini/daemon/app/routers/state.py)

## Verification boundary

The fail-fast repository run stopped at the instrument test after 71 passes. The targeted metric suite and direct archived-data replay cover the December deliverable. All checks ran offline.
