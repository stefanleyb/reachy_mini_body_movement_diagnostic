"""Recompute the speed-profile last-leg metrics of a saved run with the current mdiag code.

    python3 -I tools_offline/recompute_speed_profile.py <this folder> <results/movement_...>
"""
import json, sys
sys.path.insert(0, sys.argv[1])
from mdiag.metrics import TrialContext, derive_trial_metrics
R = sys.argv[2]
trials = json.load(open(R + "/trials.json"))["trials"]
samples = [json.loads(l) for l in open(R + "/samples.jsonl")]
cmds = [json.loads(l) for l in open(R + "/events.jsonl")]
cmds = [e for e in cmds if e.get("kind") == "command" and e.get("method") == "SPEED_PROFILE"]
for tr in trials:
    if tr["method"] != "SPEED_PROFILE" or tr.get("leg_index") != tr.get("n_legs"):
        continue
    tid = tr["pair_id"]
    ev = [e for e in cmds if e["trial_id"] == tid and e["leg_index"] == tr["leg_index"]]
    if len(ev) != 1:
        print(tid, "command event not found", len(ev)); continue
    t_cmd = ev[0]["t_cmd_mono"]
    rows = [s for s in samples if s.get("trial_id") == tid and isinstance(s.get("t_mono"), (int, float))
            and s["t_mono"] >= t_cmd - 1.0]
    ctx = TrialContext(trial_id=tr["trial_id"], method="SPEED_PROFILE", block="speed_profile",
        family_key=tr["family_key"], direction=tr["direction"], start_deg=tr["intended_start_deg"],
        target_deg=tr["intended_target_deg"], occurrence=1, pair_id=tid, t_cmd_mono=t_cmd,
        move_uuid=tr["move_uuid"], move_status=tr["move_status"], command_acks=tr["command_acks"],
        requested_target_deg=tr["intended_target_deg"])
    m = derive_trial_metrics(rows, ctx)
    print(f'{tr["family_key"]:26} old: settled {tr["settled"]!s:5} t {tr["time_to_stillness_s"]!s:7} err {tr["endpoint_error_at_still_deg"]!s:8}'
          f' | new: settled {m["settled"]!s:5} t {m["time_to_stillness_s"]!s:7} err {m["endpoint_error_at_still_deg"]!s:8} +2s {m["endpoint_error_plus_2p0s_deg"]}'
          f' | samples {len(rows)} final {tr["final_body_yaw_deg"]}')
