"""Generic compiled procedure template.

Copy this file (or run ``python3 scripts/new_procedure.py <task-id>``) when a
new repeatable task is learned.  Replace the phase logic with the verified
steps, keep constants here (not in prose), and add tests under scripts/tests/.

The runner calls:
    new_state(params) -> state
    next_action(state, obs, *, initial) -> action dict
    validate_result(state, obs) -> error string | None
    transition(state, obs) -> next phase name
"""

from __future__ import annotations

from datetime import datetime, timezone

TASK = "TASK_SLUG"
TITLE = "TITLE_TEXT"
PHASES = ("preflight", "observe", "act", "verify", "log", "complete", "abort")

CHECKS = {
    "preflight": [
        "robot/app state is ready; cameras deliver fresh frames",
        "workspace_clear=true (no person or hand near the robot)",
    ],
    "observe": [
        "read only the observations this task needs; return them as JSON",
        "reuse existing helper scripts instead of re-deriving geometry",
    ],
    "act": [
        "execute exactly the returned action parameters",
        "stop on any error or safety guard",
    ],
    "verify": [
        "re-check the measured outcome with a fresh observation",
    ],
    "log": [
        "append a short timestamped result to notes/; encode new constants here",
    ],
}


def new_state(params: dict | None = None) -> dict:
    params = params or {}
    return {
        "version": 1,
        "task": TASK,
        "phase": "preflight",
        "params": params,
        "plan": None,
        "retries": 0,
        "max_retries": int(params.get("max_retries", 1)),
        "history": [],
        "updated_at": datetime.now(timezone.utc).isoformat(),
    }


def _safety_reasons(obs: dict, *, vision: bool = False) -> list[str]:
    reasons = []
    if obs.get("estop") or obs.get("estop_active") or obs.get("emergency_stop"):
        reasons.append("急停/estop active")
    if obs.get("workspace_clear") is False:
        reasons.append("workspace_clear=false")
    if obs.get("cameras_ok") is False:
        reasons.append("cameras_ok=false")
    if vision:
        if obs.get("cameras_ok") is not True:
            reasons.append("need cameras_ok=true")
        if obs.get("workspace_clear") is not True:
            reasons.append("need workspace_clear=true")
    if obs.get("ready") is False:
        reasons.append("ready=false")
    return reasons


def next_action(state: dict, obs: dict, *, initial: bool = False) -> dict:
    phase = state["phase"]
    if phase == "complete":
        return {"phase": "complete", "action": "none",
                "message": "任务完成，无需再动作；已记录结果。"}
    if phase == "abort":
        return {"phase": "abort", "action": "none",
                "message": state.get("abort_reason", "aborted")}

    if obs:
        reasons = _safety_reasons(obs, vision=phase == "preflight")
        if reasons:
            state["phase"] = "abort"
            state["abort_reason"] = "; ".join(reasons)
            return {"phase": "abort", "action": "none",
                    "message": "安全/状态检查未通过: " + state["abort_reason"],
                    "reasons": reasons}

    action = {"phase": phase, "checks": CHECKS.get(phase, [])}
    if phase == "preflight":
        action.update({
            "action": "check_ready",
            "params": {"required": ["ready", "cameras_ok", "workspace_clear"]},
            "on_ok": "observe",
        })
    elif phase == "observe":
        action.update({
            "action": "observe",
            "params": {"plan": state.get("plan")},
            "on_ok": "act",
        })
    elif phase == "act":
        action.update({
            "action": "execute_plan",
            "params": {"plan": state.get("plan"), "task_params": state.get("params", {})},
            "on_ok": "verify",
        })
    elif phase == "verify":
        action.update({
            "action": "verify_outcome",
            "params": {"plan": state.get("plan"),
                       "target": state.get("params", {}).get("target")},
            "on_ok": "log",
        })
    elif phase == "log":
        action.update({
            "action": "record_result",
            "params": {"task": TASK},
            "on_ok": "complete",
        })
    return action


def validate_result(state: dict, obs: dict) -> str | None:
    phase = state["phase"]
    reasons = _safety_reasons(obs, vision=phase == "preflight")
    if reasons:
        return "; ".join(reasons)
    if phase == "preflight":
        if obs.get("ready") is False:
            return "preflight reported ready=false"
        return None
    if phase == "observe":
        plan = obs.get("plan", obs.get("observation"))
        if not isinstance(plan, dict):
            return "observe requires a plan object in obs"
        state["plan"] = plan
        return None
    if phase == "act":
        if obs.get("success") is False:
            return obs.get("error") or "act reported success=false"
        return None
    if phase == "verify":
        if "verified" not in obs:
            return "verify requires verified=true/false"
        return None
    if phase == "log":
        if obs.get("recorded") is False:
            return "log reported recorded=false"
        return None
    return None


def transition(state: dict, obs: dict) -> str:
    phase = state["phase"]
    if phase == "preflight":
        return "observe"
    if phase == "observe":
        return "act"
    if phase == "act":
        return "verify"
    if phase == "verify":
        if obs.get("verified"):
            return "log"
        retries = int(state.get("retries", 0)) + 1
        if retries <= int(state.get("max_retries", 1)):
            state["retries"] = retries
            return "observe"
        return "abort"
    if phase == "log":
        return "complete"
    return "abort"


def describe() -> dict:
    return {"task": TASK, "title": TITLE, "phases": list(PHASES), "checks": CHECKS}
