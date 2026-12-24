"""Supervised rim pinch. Actions describe intent, never replay stored joints."""
from pathlib import Path
import runpy

TASK = "stand-tape"
TITLE = "Stand a flat tape roll on its edge"
guards = runpy.run_path(str(Path(__file__).with_name("pick_place_block_face_up.py")))
STEPS = {
    "preflight": ("check_ready", "home_empty", {}),
    "observe": ("measure rim, bore, table and clear landing area", "fit_verified", {}),
    "plan": ("check IK, joint limits, tape envelope and swept clearance", "path_verified", {}),
    "align": ("one open finger in bore, one outside", "aligned", {}),
    "grip": ("pinch wall, verify five settled widths", "wall_held", {"goal_m":.006,"effort":650}),
    "lift": ("test lift with width monitoring", "lift_verified", {"rise_mm":21}),
    "turn": ("rotate held side uppermost with clearance", "vertical", {"increments_deg":[15]*6}),
    "lower": ("lower until rim just above surface", "low_verified", {}),
    "loosen": ("stage one, check support", "supported", {"width_m":.026,"pause_s":.5}),
    "open": ("stage two, check roll settled", "settled", {"width_m":.078,"pause_s":.8}),
    "withdraw": ("withdraw along bore axis", "clear", {"travel_mm":[30,64]}),
    "verify": ("confirm upright and stationary on two fresh views", "upright_stable", {}),
}
PHASES = (*STEPS, "complete", "abort")


def new_state(params=None):
    return dict(task=TASK, phase="preflight", history=[], version=1)


def next_action(state, obs, *, initial=False):
    phase = state["phase"]
    action, check, params = STEPS.get(phase, ("none", "", {}))
    return dict(phase=phase, action=action, params=params, checks=[check] if check else [])


def validate_result(state, obs):
    phase = state["phase"]
    issues = guards["safety_problems"](obs, strict=True, require_vision=True)
    if issues:
        return ", ".join(issues)
    if obs.get(STEPS[phase][1]) is not True:
        return "missing phase confirmation"
    w = guards["get_width"](obs)
    if phase == "observe":
        if not (103 <= obs.get("outer_mm",0) <= 114 and 75 <= obs.get("bore_mm",0) <= 86
                and 38 <= obs.get("height_mm",0) <= 49):
            return "remeasure and replan for this roll"
    if phase in ("grip","lift","turn","lower"):
        if phase == "grip":
            samples = obs.get("widths", [])
            if len(samples)<5 or not all(.010<x<.020 for x in samples) or max(samples)-min(samples)>.0007:
                return "unstable pinch"
            state["reference"] = samples[-1]
        if not (.010<w<.020 and abs(w-state["reference"])<=.0012):
            return "grip changed"
    elif phase == "loosen":
        if not .023<w<.029:
            return "check support"
    elif w<.075:
        return "need open jaws"


def transition(state, obs):
    return PHASES[PHASES.index(state["phase"])+1]
