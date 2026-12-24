"""Execution guard for tube transfers (T006): the final authority on every step.

Port of the earlier supervisor's V0.1 execution guard (`live_fusion_guard/fusion_live.py` allowlist and
`fusion_gate.validate_reply`): continue only on an explicitly allowed fused state; anything
else stops the step. In T006 the response to a stop is the T005 policy (skip the slot, or
retract and halt); recovery actions are added in T007.
"""
ALLOW = {
    "pre_pick": {"present", "unclear"},                                         # unclear: physical grasp gate decides
    "grasp": {"retained"},
    "pre_place": {"retained_destination_free", "retained_destination_unclear"},  # unclear: lower monitor decides
    "release": {"released_ok"},
    "grip": {"grip_firm"},                                                       # D40
}
ON_STOP = {
    "pre_pick": "skip",      # nothing touched yet
    "grasp": "skip",         # open and retract
    "pre_place": "halt",     # holding a tube that cannot be placed: retract and halt
    "release": "halt",
    "grip": "reseat",        # D40: a weak grip may have let the tube slide; place it, then pick it up and place again
}


def decide(checkpoint, fused):
    if fused["state"] in ALLOW[checkpoint]:
        return {"checkpoint": checkpoint, "decision": "continue", "state": fused["state"]}
    return {"checkpoint": checkpoint, "decision": ON_STOP[checkpoint], "state": fused["state"]}
