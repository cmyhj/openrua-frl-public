"""Supervised board capture and offline joint calibration. No motion on import."""
TASK = "stereo-calibration"
TITLE = "NERO fixed and wrist camera extrinsics and table plane"
PHASES = ("preflight","observe","act","verify","log","complete","abort")
CHECKS = {
    "preflight": "Check current status, empty jaws, clear scene, live TF and CameraInfo.",
    "observe": "Confirm fixed 11x8 inner corners, 30 mm pitch, 5 mm plate. Generate fresh elevated viewpoints.",
    "act": "Check each path and workspace. Capture stationary pairs with nero_calibration_capture.Capture.collect.",
    "verify": "Run scripts/nero_stereo.py on capture directory. Check joint.json, holdout and split heights.",
    "log": "Record candidate transforms, uncertainty and hardware state. No automatic deployment."
}


def new_state(params=None):
    return dict(task=TASK,phase="preflight",params=params or {},history=[],plan=None,retries=0,max_retries=0)


def next_action(state,obs,*,initial=False):
    p=state["phase"]
    return dict(phase=p, action=dict(preflight="check_ready",observe="plan_views",
                act="capture",verify="solve",log="record").get(p,"none"),
                checks=[CHECKS[p]] if p in CHECKS else [], params=state.get("plan") or {})


def validate_result(state,obs):
    p=state["phase"]
    if (obs.get("estop") or obs.get("workspace_clear") is False or obs.get("cameras_ok") is False):
        return "unsafe scene"
    if p in ("preflight","observe","act"):
        if not all(obs.get(k) is True for k in ("ready","workspace_clear","cameras_ok")):
            return "fresh camera and workspace checks required"
        if "enabled=True arm_status=0 err=0" not in obs.get("status","") or not 0<=obs.get("width_m",-1)<=.081:
            return "check driver status and width"
    if p=="observe":
        if obs.get("square_mm")!=30 or obs.get("thickness_mm")!=5:
            return "board mismatch"
        state["plan"]=dict(square_mm=30,thickness_mm=5)
    if p=="act" and (obs.get("views",0)<5 or not obs.get("directory")):
        return "need stationary multi-view observations"
    if p=="act":
        state["plan"]["directory"]=obs["directory"]
    if p=="verify" and not (obs.get("verified") and obs.get("holdout_checked")):
        return "check holdout results"
    if p=="log" and not obs.get("recorded"):
        return "record outcome"


def transition(state,obs):
    return PHASES[PHASES.index(state["phase"])+1]


def describe():
    return dict(task=TASK,title=TITLE,phases=PHASES,checks=CHECKS)
