"""Executable procedure: pick up a block and place it with a chosen face up.

This is the compiled form of the lessons in notes/lessons.md and
.agents/skills/pick-place-block-face-up/SKILL.md.  The OpenRUA agent runs this
state machine via scripts/task_procedure.py instead of re-deriving the same
plan in every turn.  When a new repeatable branch or measured constant is
learned, change this file and its tests.
"""

from __future__ import annotations

import json
import math
import re
from datetime import datetime, timezone

TASK = "pick-place-block-face-up"
TITLE = "Pick up a block and place it with a chosen face up"
PHASES = (
    "preflight", "locate", "pregrasp", "grasp", "lift", "orient",
    "place", "release", "withdraw", "verify", "log", "complete", "abort",
)

# Learned values (see notes/lessons.md and the SKILL.md).
OPEN_WIDTH_M = 0.078
OPEN_OK_M = 0.075
GRASP_CLOSE_M = 0.0
GRASP_EFFORT_MN = 750.0
HELD_MIN_M = 0.038
HELD_MAX_M = 0.055
MISSED_GRASP_M = 0.020
RELEASE_STAGE1_M = 0.056
RELEASE_STAGE2_M = 0.078
PREGRASP_OFFSET_M = 0.090
GRASP_BELOW_TOP_M = 0.010
GRASP_ABOVE_TABLE_M = 0.008
LIFT_OFFSET_M = 0.090
RELEASE_REF_Z_M = 0.033       # recorded success at 125 mm axial reference
ORIENT_Z_REF_M = 0.115        # recorded flip waypoints above the board
DEFAULT_FLIP_PITCHES = (210.0, 240.0, 262.0)
MAX_STATUS_AGE_MS = 50.0

STATUS_PATTERNS = {
    "enabled": r"enabled=(True|False)",
    "arm_status": r"arm_status=(-?\d+)",
    "err": r"err=(-?\d+)",
    "age_ms": r"age=(\d+(?:\.\d+)?)ms",
    "width_m": r"width_m=([0-9]*\.?[0-9]+)",
}

PHASE_CHECKS = {
    "preflight": [
        "/nero/status: enabled=True arm_status=0 err=0 age<=50ms",
        "/joint_states fresh; both base and wrist cameras deliver frames",
        "workspace_clear=true (no person/hand near the arm)",
    ],
    "locate": [
        "use /base/color/image_raw + /base/depth/image_raw",
        "raw unprojection: ((u-cx)/fx*z, (v-cy)/fy*z, z) with color K",
        "apply base extrinsics; never rotate points with depth_color_alignment.json",
        "cross-check the block with the wrist camera",
    ],
    "pregrasp": [
        "open width >= 0.075 m",
        "MoveIt plan and FK/IK residuals pass; no joint-limit proximity",
        "vision clearance clear before descending",
    ],
    "grasp": [
        "descend to grasp z; close to 0.0 m with ~750 mN effort",
        "judge by measured width only: 0.038-0.055 m = held; <0.020 m = missed",
        "ignore stalled/reached_goal false positives",
    ],
    "lift": [
        "lift about 0.09 m; width remains in 0.038-0.055 m",
        "no unexpected contact or block motion",
    ],
    "orient": [
        "keep gripped width in 0.038-0.055 m",
        "use recorded waypoints; check joint margins and wrist view",
        "verify the exposed face with wrist/base camera when visible",
    ],
    "place": [
        "move above placement point; lower until the block is just above the surface",
        "reference release z=0.033 m (125 mm axial reference); do not drop from height",
        "use fresh depth/wrist view for clearance",
    ],
    "release": [
        "stage 1 width 0.056 m (measured 0.052-0.062 m), pause 0.4 s",
        "stage 2 width 0.078 m (measured >= 0.075 m), wait 0.8 s to settle",
    ],
    "withdraw": [
        "lift about 0.09 m; width stays >= 0.075 m",
        "confirm block did not bounce/roll",
    ],
    "verify": [
        "take fresh base + wrist images after withdrawal",
        "check the required face is up; do not infer from R alone",
    ],
    "log": [
        "append timestamped outcome + measured values to notes/arm.md",
        "append a lesson only for a failure or parameter change",
        "encode any new repeatable branch in the procedure module + tests",
    ],
}


# ---------------------------------------------------------------------------
# Observation helpers
# ---------------------------------------------------------------------------

def parse_float(value):
    try:
        out = float(value)
    except (TypeError, ValueError):
        return None
    return out if math.isfinite(out) else None


def parse_observation(obs: dict) -> dict:
    """Extract status fields from a raw /nero/status string or explicit keys."""
    fields = {}
    raw = obs.get("status") or obs.get("nero_status") or obs.get("status_text")
    if isinstance(raw, dict):
        fields.update(raw)
    elif isinstance(raw, str):
        for key, pattern in STATUS_PATTERNS.items():
            match = re.search(pattern, raw)
            if not match:
                continue
            value = match.group(1)
            if key == "enabled":
                fields[key] = value == "True"
            elif key == "width_m":
                fields[key] = float(value)
            elif key == "age_ms":
                fields[key] = float(value)
            else:
                fields[key] = int(value)
    for key in ("enabled", "arm_status", "err", "age_ms", "width_m"):
        if key in obs and obs[key] is not None:
            value = obs[key]
            if key == "enabled":
                fields[key] = bool(value)
            else:
                parsed = parse_float(value)
                if parsed is not None:
                    fields[key] = parsed if key in ("age_ms", "width_m") else int(parsed)
    for alias in ("gripper_width_m", "width_m"):
        if alias in obs and obs[alias] is not None and "width_m" not in fields:
            parsed = parse_float(obs[alias])
            if parsed is not None:
                fields["width_m"] = parsed
    return fields


def safety_problems(obs: dict, *, strict: bool = True,
                    require_vision: bool = False) -> list:
    """Common guards.  Returns compact reasons; empty means safe to continue."""
    reasons = []
    if obs.get("estop") or obs.get("estop_active") or obs.get("emergency_stop"):
        reasons.append("急停/estop active")
    if obs.get("workspace_clear") is False:
        reasons.append("workspace_clear=false")
    if obs.get("cameras_ok") is False:
        reasons.append("cameras_ok=false")
    if require_vision:
        if obs.get("cameras_ok") is not True:
            reasons.append("need cameras_ok=true")
        if obs.get("workspace_clear") is not True:
            reasons.append("need workspace_clear=true")
    if not strict:
        return reasons
    fields = parse_observation(obs)
    missing = [k for k in ("enabled", "arm_status", "err", "age_ms", "width_m")
               if k not in fields]
    if missing:
        reasons.append("missing status fields: " + ",".join(missing))
        return reasons
    if not fields["enabled"]:
        reasons.append("arm not enabled")
    if fields["arm_status"] != 0:
        reasons.append(f"arm_status={fields['arm_status']}")
    if fields["err"] != 0:
        reasons.append(f"err={fields['err']}")
    if fields["age_ms"] > MAX_STATUS_AGE_MS:
        reasons.append(f"status stale age={fields['age_ms']:.0f}ms")
    return reasons


def get_width(obs: dict):
    return parse_observation(obs).get("width_m")


def in_held_range(width) -> bool:
    return width is not None and HELD_MIN_M <= width <= HELD_MAX_M


# ---------------------------------------------------------------------------
# State and planning
# ---------------------------------------------------------------------------

def new_state(params: dict | None = None) -> dict:
    params = params or {}
    return {
        "version": 1,
        "task": TASK,
        "phase": "preflight",
        "target_face": str(params.get("target_face") or ""),
        "plan": None,
        "cycles_done": 0,
        "flips_required": 0,
        "retries": 0,
        "max_retries": int(params.get("max_retries", 1)),
        "history": [],
        "updated_at": datetime.now(timezone.utc).isoformat(),
    }


def _block_obs(obs: dict) -> dict:
    block = obs.get("block")
    return block if isinstance(block, dict) else {}


def build_plan(obs: dict, state: dict):
    """Compute concrete geometry values from the localization observation."""
    block = _block_obs(obs)
    target = obs.get("target_face") or block.get("target_face") or state.get("target_face")
    needed = ("x", "y", "top_z", "table_z", "yaw_deg")
    missing = [key for key in needed if parse_float(block.get(key)) is None]
    if missing:
        return None
    x = float(block["x"])
    y = float(block["y"])
    z_top = float(block["top_z"])
    z_table = float(block["table_z"])
    yaw = float(block["yaw_deg"])
    face_up = obs.get("face_up", block.get("face_up"))
    if face_up is None:
        face_up = ""

    flips_raw = obs.get("flips_required", block.get("flips_required"))
    if (target and face_up
            and str(face_up).strip().lower() == str(target).strip().lower()):
        flips = 0
        route = "target_already_up"
    elif flips_raw is not None:
        flips = max(0, int(flips_raw))
        route = "flip" if flips else "target_already_up"
    else:
        # Observed barcode-from-blank route needed two controlled turns; the
        # localization script should override this when it knows the faces.
        flips = 2
        route = "flip"

    place_x = parse_float(block.get("place_x", obs.get("place_x")))
    place_y = parse_float(block.get("place_y", obs.get("place_y")))
    if place_x is None:
        place_x = x
    if place_y is None:
        place_y = y
    release_z = parse_float(block.get("release_z_m", obs.get("release_z_m")))
    if release_z is None:
        release_z = RELEASE_REF_Z_M

    destination = parse_float(block.get("place_table_z"))
    if block.get("stereo_source"):
        if destination is None or not all(map(math.isfinite,(z_table,z_top,destination))):
            return None
        if not 0.038 <= z_top-z_table <= 0.055 or abs(destination-z_table)>.010:
            return None
        # Keep the demonstrated absolute tool floor. Compensate uphill transfer.
        release_z = max(RELEASE_REF_Z_M,release_z,RELEASE_REF_Z_M+destination-z_table)
    if block.get("visual_hover"):
        if (destination is None or not -0.018 < destination < -0.010
                or block.get("stereo_source")!="visual_plane"
                or block.get("flip_pitches_deg") != [210,240,254]):
            return None
        # Low inspection waypoint only. Check jaw and block clearance before opening.
        release_z=max(.023, destination+.037)
    place_yaw = float(block.get("place_yaw_deg", yaw))
    grasp_z = max(z_table + GRASP_ABOVE_TABLE_M, z_top - GRASP_BELOW_TOP_M)
    pregrasp_z = z_top + PREGRASP_OFFSET_M
    lift_z = grasp_z + LIFT_OFFSET_M
    withdraw_z = release_z + LIFT_OFFSET_M

    pitches = block.get("flip_pitches_deg", obs.get("flip_pitches_deg"))
    if not isinstance(pitches, (list, tuple)) or not pitches:
        pitches = list(DEFAULT_FLIP_PITCHES)

    return {
        "continuous": bool(block.get("continuous") and block.get("visual_hover") and flips),
        "target_face": target or "",
        "face_up": face_up,
        "route": route,
        "flips_required": flips,
        "block": {"x": x, "y": y, "top_z": z_top, "table_z": z_table,
                  "yaw_deg": yaw},
        "pregrasp": {"x": x, "y": y, "z": round(pregrasp_z, 4),
                     "pitch_deg": 180.0, "yaw_deg": yaw},
        "grasp": {"x": x, "y": y, "z": round(grasp_z, 4),
                  "pitch_deg": 180.0, "yaw_deg": yaw},
        "lift": {"x": x, "y": y, "z": round(lift_z, 4)},
        "orient": {
            "mode": "none" if flips == 0 else "flip_sequence",
            "z_ref_m": ORIENT_Z_REF_M,
            "pitch_deg": [float(p) for p in pitches],
            "yaw_deg": place_yaw,
        },
        "place": {"x": round(place_x, 4), "y": round(place_y, 4),
                  "z_ref_m": round(release_z, 4), "table_z": destination,
                  "pitch_deg": float(pitches[-1]) if flips else 180.0,
                  "yaw_deg": place_yaw},
        "release": {
            "open_m": OPEN_WIDTH_M,
            "stages_m": [RELEASE_STAGE1_M, RELEASE_STAGE2_M],
            "pause_s": 0.4, "settle_s": 0.8,
        },
        "withdraw": {"x": round(place_x, 4), "y": round(place_y, 4),
                     "z": round(withdraw_z, 4)},
    }


# ---------------------------------------------------------------------------
# Next action
# ---------------------------------------------------------------------------

def _preflight_action() -> dict:
    return {"phase": "preflight", "action": "check_ready",
            "checks": PHASE_CHECKS["preflight"],
            "params": {"required": ["status", "cameras_ok", "workspace_clear"]},
            "on_ok": "locate"}


def next_action(state: dict, obs: dict, *, initial: bool = False) -> dict:
    phase = state["phase"]
    if initial and phase == "preflight":
        return _preflight_action()
    if phase == "complete":
        return {"phase": "complete", "action": "none",
                "message": "任务完成，无需再动作；已记录结果。"}
    if phase == "abort":
        return {"phase": "abort", "action": "none",
                "message": state.get("abort_reason", "aborted")}

    if obs:
        require_vision = phase in ("preflight", "locate")
        reasons = safety_problems(obs, strict=True, require_vision=require_vision)
        if reasons:
            state["phase"] = "abort"
            state["abort_reason"] = "; ".join(reasons)
            return {"phase": "abort", "action": "none",
                    "message": "安全/状态检查未通过: " + state["abort_reason"],
                    "reasons": reasons}

    if phase == "locate":
        plan = build_plan(obs, state)
        if plan is None:
            return {
                "phase": "locate",
                "action": "observe_block",
                "message": "定位并规划：缺少方块观测字段，请用深度图计算后重试。",
                "required": ["block.x", "block.y", "block.top_z", "block.table_z",
                             "block.yaw_deg", "block.face_up"],
                "optional": ["block.flips_required", "block.place_x",
                             "block.place_y", "target_face"],
                "checks": PHASE_CHECKS["locate"],
                "on_ok": "pregrasp",
            }
        state["plan"] = plan
        state["target_face"] = plan["target_face"]
        state["flips_required"] = plan["flips_required"]

    plan = state.get("plan")
    if phase in ("pregrasp", "grasp", "lift", "orient", "place", "release",
                 "withdraw") and not plan:
        return {"phase": "locate", "action": "observe_block",
                "message": "尚无规划，请先完成 locate。",
                "checks": PHASE_CHECKS["locate"]}

    base = {"phase": phase, "checks": PHASE_CHECKS.get(phase, [])}
    if phase == "preflight":
        base = _preflight_action()
    elif phase == "locate":
        base.update({
            "action": "localize_and_plan",
            "params": {"plan": plan, "target_face": plan["target_face"]},
            "message": "观察方块；坐标直接用米。观测成功后调用 done --ok 并带上 block。",
            "on_ok": "pregrasp",
        })
    elif phase == "pregrasp":
        base.update({
            "action": "open_gripper_and_move",
            "params": {
                "open_width_m": OPEN_WIDTH_M,
                "pre_grasp": plan["pregrasp"],
                "lift_after_grasp": plan["lift"],
            },
            "message": "张口到 0.078 m 并移到预抓取位；确认宽度 >= 0.075 m、规划通过。",
            "on_ok": "grasp",
        })
    elif phase == "grasp":
        base.update({
            "action": "descend_and_close",
            "params": {
                "grasp_pose": plan["grasp"],
                "close_width_m": GRASP_CLOSE_M,
                "effort_mn": GRASP_EFFORT_MN,
                "settle_s": 0.45,
                "expected_width_m": [HELD_MIN_M, HELD_MAX_M],
            },
            "message": "下降到抓取高度并闭合；只按实测宽度判定是否夹住。",
            "on_ok": "lift",
        })
    elif phase == "lift" and plan.get("continuous"):
        base.update(action="carry_to_low_pose", on_ok="release",
                    params={k:plan[k] for k in ("lift","orient","place")})
    elif phase == "lift":
        base.update({
            "action": "lift_and_verify",
            "params": {"lift_pose": plan["lift"],
                       "expected_width_m": [HELD_MIN_M, HELD_MAX_M]},
            "on_ok": "orient",
        })
    elif phase == "orient":
        orient = dict(plan["orient"])
        if orient["mode"] == "none":
            orient["message"] = "目标面已朝上，无需翻转，直接到放置步骤。"
        base.update({
            "action": "orient_to_target_face",
            "params": {
                "orientation": orient,
                "holding_width_m": [HELD_MIN_M, HELD_MAX_M],
                "target_face": plan["target_face"],
                "cycle": state.get("cycles_done", 0) + 1,
                "flips_required": plan["flips_required"],
            },
            "on_ok": "place",
        })
    elif phase == "place":
        base.update({
            "action": "lower_to_release_pose",
            "params": {
                "place_pose": plan["place"],
                "release_ref_z_m": plan["place"]["z_ref_m"],
                "clearance_rule": "lower until the held block is just above the surface; never drop",
                "note": "z=0.033 m is the recorded 125 mm-reference success; verify with wrist/base view",
            },
            "on_ok": "release",
        })
    elif phase == "release":
        base.update({
            "action": "release_two_stage",
            "params": dict(plan["release"]),
            "message": "先 0.056 m 停 0.4 s，再 0.078 m 等 0.8 s 落稳。",
            "on_ok": "withdraw",
        })
    elif phase == "withdraw":
        base.update({
            "action": "withdraw_up",
            "params": {"withdraw_pose": plan["withdraw"],
                       "expected_open_m": OPEN_OK_M},
            "on_ok": "verify",
        })
    elif phase == "verify":
        base.update({
            "action": "fresh_face_check",
            "params": {
                "target_face": plan["target_face"],
                "cycles_done": state.get("cycles_done", 0),
                "flips_required": plan["flips_required"],
                "retries": state.get("retries", 0),
                "max_retries": state.get("max_retries", 1),
            },
            "message": "撤爪后用新图像检查目标面；done 时带 face_up 或 face_verified。",
            "on_ok": "log",
            "on_mismatch": "locate (another flip)" if plan["flips_required"] > 1
                           else "abort after retry",
        })
    elif phase == "log":
        base.update({
            "action": "record_result",
            "params": {
                "target_face": plan.get("target_face", state.get("target_face", "")),
                "cycles_done": state.get("cycles_done", 0),
                "outcome": "success",
            },
            "message": "追加 notes/arm.md；新规则写 lessons 并更新本脚本+测试；成功时按规则提速。",
            "on_ok": "complete",
        })
    return base


# ---------------------------------------------------------------------------
# Phase result validation and transitions
# ---------------------------------------------------------------------------

def _face_matches(obs: dict, state: dict):
    plan = state.get("plan") or {}
    target = (plan.get("target_face") or state.get("target_face") or "").strip().lower()
    verified = obs.get("face_verified")
    if isinstance(verified, bool) and not target:
        return verified, "face_verified"
    face = obs.get("face_up")
    if face is None:
        block = obs.get("block")
        if isinstance(block, dict):
            face = block.get("face_up")
    if isinstance(face, str) and face and target:
        return face.strip().lower() == target, f"face_up={face}"
    if isinstance(verified, bool):
        return verified, "face_verified"
    return None, "missing face_up/face_verified"


def validate_result(state: dict, obs: dict):
    """Return an error string or None (mutating state where needed)."""
    phase = state["phase"]
    reasons = safety_problems(obs, strict=True,
                              require_vision=phase in ("preflight", "locate"))
    if reasons:
        return "; ".join(reasons)
    fields = parse_observation(obs)
    width = fields.get("width_m")
    if width is None:
        width = get_width(obs)

    if phase == "preflight":
        if obs.get("cameras_ok") is not True:
            return "preflight requires cameras_ok=true"
        if obs.get("workspace_clear") is not True:
            return "preflight requires workspace_clear=true"
        return None
    if phase == "locate":
        plan = build_plan(obs, state)
        if plan is None:
            return "locate requires block.x/y/top_z/table_z/yaw_deg"
        state["plan"] = plan
        state["target_face"] = plan["target_face"]
        state["flips_required"] = plan["flips_required"]
        return None
    if phase == "pregrasp":
        if width is None or width < OPEN_OK_M:
            return f"pregrasp not open enough: width={width}"
        return None
    if phase == "grasp":
        if width is None:
            return "grasp requires measured width"
        if width < MISSED_GRASP_M:
            return f"grasp missed: width={width:.4f} m < {MISSED_GRASP_M} m"
        if not in_held_range(width):
            return f"grasp width outside expected {HELD_MIN_M}-{HELD_MAX_M}: {width:.4f}"
        return None
    if phase == "lift" and (state.get("plan") or {}).get("continuous"):
        ev = obs.get("carry") or {}
        if (ev.get("crossed") != 7 or ev.get("samples",0)<3 or width is None
                or not measured_grasp([width,ev.get("low",0),ev.get("high",0)])):
            return "continuous carry incomplete or grip changed"
    if phase in ("lift", "orient", "place"):
        if not in_held_range(width):
            return f"{phase}: block not held (width={width})"
        return None
    if phase == "release":
        if width is None or width < OPEN_OK_M:
            return f"release not fully open: width={width}"
        return None
    if phase == "withdraw":
        if width is None or width < OPEN_OK_M:
            return f"withdraw expected open gripper: width={width}"
        if obs.get("holding") is True:
            return "withdraw reports holding=true"
        return None
    if phase == "verify":
        matched, _source = _face_matches(obs, state)
        if matched is None:
            return "verify requires face_up or face_verified"
        return None
    if phase == "log":
        if obs.get("recorded") is False:
            return "log reported recorded=false"
        return None
    return None


def transition(state: dict, obs: dict) -> str:
    """Compute the next phase after a validated phase result."""
    phase = state["phase"]
    mapping = {
        "preflight": "locate", "locate": "pregrasp", "pregrasp": "grasp",
        "grasp": "lift", "lift": "orient", "orient": "place",
        "place": "release", "release": "withdraw", "withdraw": "verify",
        "log": "complete",
    }
    if phase == "lift" and (state.get("plan") or {}).get("continuous"):
        return "release"
    if phase in mapping:
        return mapping[phase]
    if phase == "verify":
        matched, _ = _face_matches(obs, state)
        plan = state.get("plan") or {}
        flips = int(plan.get("flips_required", state.get("flips_required", 0)) or 0)
        cycles = int(state.get("cycles_done", 0) or 0)
        if matched:
            cycles += 1
            state["cycles_done"] = cycles
            if flips == 0 or cycles >= flips:
                return "log"
            return "locate"
        if flips > 0 and cycles + 1 < flips:
            state["cycles_done"] = cycles + 1
            # Reuse the fresh verify observation. No extra locate round trip.
            if (obs.get("face_up")=="R" and obs.get("workspace_clear") is True
                    and obs.get("cameras_ok") is True and stable_release(obs.get("release_motion"))
                    and obs.get("block",{}).get("flips_required")==1):
                next_plan=build_plan(obs,state)
                if next_plan and next_plan["route"]=="flip":
                    state["plan"]=next_plan
                    state["flips_required"]=1
                    return "pregrasp"
            return "locate"
        retries = int(state.get("retries", 0) or 0) + 1
        if retries <= int(state.get("max_retries", 1) or 0):
            state["retries"] = retries
            return "locate"
        return "abort"
    return "abort"


def describe() -> dict:
    return {
        "task": TASK,
        "title": TITLE,
        "phases": list(PHASES),
        "checks": PHASE_CHECKS,
        "constants": {
            "open_width_m": OPEN_WIDTH_M,
            "open_ok_m": OPEN_OK_M,
            "held_width_m": [HELD_MIN_M, HELD_MAX_M],
            "missed_grasp_m": MISSED_GRASP_M,
            "release_stages_m": [RELEASE_STAGE1_M, RELEASE_STAGE2_M],
            "release_ref_z_m": RELEASE_REF_Z_M,
            "orient_pitches_deg": list(DEFAULT_FLIP_PITCHES),
        },
    }


def practice_fit_action(yaw_deg, retried=False):
    """Supervised dual-turn board drill only. Require fresh fit at boundary."""
    if -41 < yaw_deg < -7:
        return "withdrawn_seed" if yaw_deg <= -35 else "standard_seed"
    return "stop" if retried else "refit"


def practice_gain(previous, current):
    if not (previous > 0 and current > 0):
        raise ValueError("positive durations required")
    return previous - current


def initial_open_recheck(width_m):
    """Reobserve near-open width once while stationary, never issue another goal."""
    return 0.074 <= width_m < OPEN_OK_M


def segment_seconds(delta_rad, min_z_mm):
    """Max joint displacement over measured start to target, in radians."""
    speed = 0.296 if min_z_mm >= 95 else 0.26
    return max(0.65, delta_rad / speed)


HOME_SPEED_RAD_S = 0.52  # 2x the 0.26 rad/s low-path rate; probe cap is 30 deg/s


def home_segment_seconds(delta_rad, min_z_mm):
    """Return-home timing: twice the normal planned speed, capped by the probe."""
    normal = 0.296 if min_z_mm >= 95 else 0.26
    return max(0.325, delta_rad / min(HOME_SPEED_RAD_S, 2 * normal))


def settled_joints(error_rad, change_rad):
    return error_rad < 0.012 and change_rad <= 0.0015


def fresh_pair(stamps, after, now):
    return min(stamps) > after and max(stamps) <= now and now-min(stamps) < .35 and max(stamps)-min(stamps) < .15


def grip_review_action(before, after, age, evidence):
    """Carry one supervised close review across a vertical lift only."""
    if not (0.04 < after < 0.051):
        return "stop"
    if not (0.04 < before < 0.051 and abs(before-after) <= .0006 and 0 < age < 12):
        return "review"
    if (evidence.get("wrist_match") and evidence.get("base_rise")
            and evidence.get("surroundings_match")):
        return "confirmed"
    return "review"


def measured_grasp(samples):
    """Specific to the yellow cube. Reject uncertain widths before lifting."""
    if len(samples)<3 or not all(0.040 < w <= 0.050 for w in samples):
        return False
    return max(samples)-min(samples) <= .0006


def grasp_window(points, started, ack):
    """Use only contiguous recent jaw samples from this goal."""
    window = [(t, w) for t, w in points if started <= t <= ack and ack-t <= .55]
    if (len(window) < 3 or ack-window[0][0] < .42 or ack-window[-1][0] > .075
            or any(not 0 < b[0]-a[0] <= .075 for a,b in zip(window,window[1:]))
            or not measured_grasp([w for _,w in window])):
        return []
    return window


def stable_release(evidence):
    if not evidence or evidence.get("tracks",0)<5:
        return False
    return (0 <= evidence.get("shift_px",999) <= 3 and
            0 <= evidence.get("spread_px",999) <= 1.5)


def checked_edge_yaw(fit, other, edge_angles, lengths):
    """Operator-selected top edges in base coordinates for a borderline regrasp."""
    if not (-43 <= fit <= -41 and -43 <= other <= -41 and abs(fit-other)<=2):
        raise ValueError("inconsistent boundary observations")
    if len(lengths)!=4 or len(edge_angles)!=4 or not all(37<=v<=53 for v in lengths):
        raise ValueError("check top corners")
    if not all(abs(a-fit)<4 and abs(a-other)<4 for a in edge_angles):
        raise ValueError("yaw disagrees with projected edges")
    return round(sum(edge_angles)/4,1)


def release_delta(before, after, table_mm=0):
    """Observed top drift, never an automatic tool-height correction."""
    from statistics import median
    from math import isfinite
    centers = []
    for group in (before, after):
        good = [p for p in group if p is not None and len(p)==3 and all(map(isfinite,p))]
        if len(good)<3 or len(good)*2 <= len(group):
            return None
        axes = list(zip(*good))
        if any(max(a)-min(a)>5 for a in axes):
            return None
        centers.append([median(a) for a in axes])
    if not 38 < centers[1][2]-table_mm < 55:
        return None
    return [round(b-a,2) for a,b in zip(*centers)]


REGRASP_SEED = [58,40,-55,78,45,35,75]


def boundary_regrasp(fits, table_heights=None):
    """Supervised R-up regrasp near the measured board position only."""
    if table_heights is not None:
        if len(table_heights)!=len(fits):
            return None
        fits=[(x,y,z-t,h) for (x,y,z,h),t in zip(fits,table_heights)]
    low,high=(42,51) if table_heights is not None else (49,53)
    if len(fits)!=4 or not all(
        -389<=x<=-381 and -176<=y<=-168 and low<=z<=high and -43<=yaw<=-41
        for x,y,z,yaw in fits
    ) or any(max(col)-min(col)>2 for col in zip(*fits)):
        return None
    return REGRASP_SEED.copy()


def observed_top_change(records, opened, settled, table_mm=0):
    """Diagnostic only. Preserve independent Z evidence when XY is noisy."""
    from statistics import median
    groups = [[p[2] for t,_,_,p in records if p and start<t<end]
              for start,end in ((opened-3,opened),(settled,float("inf")))]
    if any(len(g)<3 or max(g)-min(g)>4 for g in groups):
        return None
    before, after = map(median,groups)
    if 38<after-table_mm<55:
        return round(after-before,2)


def learn_lowering(changes, free_plane_mm=None, board_upper_mm=None):
    """Same setup, same face and reference only. Never accumulate corrections."""
    from statistics import median
    drops = [-v for v in changes[-5:] if v is not None and math.isfinite(v) and -25 <= v <= 0]
    result = dict(samples=len(drops), drop_mm=None, target_mm=None, trial_mm=0)
    if drops:
        result["drop_mm"] = round(median(drops), 2)
        # Diagnostic target only, independent of available robot clearance.
        result["target_mm"] = math.floor(0.8 * median(drops))
    if (free_plane_mm is None or board_upper_mm is None
            or not all(map(math.isfinite, (free_plane_mm,board_upper_mm)))
            or free_plane_mm-board_upper_mm < 4):
        return dict(result, reason="clearance_unverified")
    if len(drops)<3 or len(drops)!=len(changes[-5:]) or max(drops)-min(drops)>3:
        return dict(result, reason="need_repeatable_depth")
    # Reserve 3 mm on both constraints. One supervised trial at a time.
    step = max(0, min(result["target_mm"], math.floor(min(drops)-3),
                      math.floor(free_plane_mm-board_upper_mm-3)))
    return dict(result, trial_mm=step, reason="trial" if step else "hold")


def measured_table_mm(plane, fit):
    """Do not substitute a nominal board height when local depth is missing."""
    if not plane or plane["points"] < 350 or not 0 <= plane["p90_mm"] <= 2.5:
        raise ValueError("unreliable local board")
    x, y, top, _ = fit
    z = plane["z_mm"]
    if (plane["x_mm"] != x or plane["y_mm"] != y
            or not 38 <= top-z <= 55):
        raise ValueError("board and cube disagree")
    return round(z, 2)


def front_pick(x,y,h):
    return -425<x<-416 and -158<y<-146 and 5<h<12


def visual_turn(fit, source, remaining, surfaces):
    """Supervised two-turn drill with four ordered top corners and side check."""
    x,y,z,h=fit
    standard = -436<x<-345 and -225<y<-112 and (20<h<60 or -55<h<-3)
    edge_pick = (source=="blank" and remaining==2 and -450<x<-436
                 and -120<y<-106 and 35<h<46)
    far_pick = (source=="blank" and remaining==2 and -461<x<-451 and -223<y<-212 and 23<h<32)
    near_pick = (source=="blank" and remaining==2 and -379<x<-368 and -103<y<-92 and 47<h<58)
    if not (standard or edge_pick or far_pick or near_pick or (source=="blank" and remaining==2 and front_pick(x,y,h))):
        raise ValueError("outside supervised visual approach")
    pick,place=surfaces
    if not 38<z-pick["planning_mm"]<55 or not -18<place["planning_mm"]<-10:
        raise ValueError("inspect visual table")
    return dict(x=x/1000,y=y/1000,top_z=z/1000,table_z=pick["planning_mm"]/1000,
                yaw_deg=h,face_up=source,flips_required=remaining,
                place_x=place["x_mm"]/1000,place_y=place["y_mm"]/1000,
                place_table_z=place["planning_mm"]/1000,place_yaw_deg=-23,
                flip_pitches_deg=[210,240,254],visual_hover=True,stereo_source="visual_plane")


def visual_approach(fit, side):
    """Select which adjacent face to lift only after reviewing the fresh image."""
    if side not in ("positive","negative"):
        raise ValueError("explicit side required")
    x,y,z,yaw=fit
    if side=="negative":
        yaw-=90
    if not (20<yaw<60 or -55<yaw<-3 or front_pick(x,y,yaw)):
        raise ValueError("check chosen side and yaw")
    if -375<x<-366 and -200<y<-191 and -44<yaw<-39:
        return (x,y,z,yaw), REGRASP_SEED.copy()
    return (x,y,z,yaw), ([20,37,-2,75,-9,-25,66] if yaw>0 else None)


def transfer_waypoint():
    return [-371,-193,153,218,-19]


def carry_sample(closed, width, dt):
    if not (0 < dt <= .18 and measured_grasp([closed,width,width])):
        raise RuntimeError("stale feedback or unstable grip during carry")


def low_pose_ready(place, error_mm, angle_deg, width, matched):
    return (matched and place["pitch_deg"] == 254 and place["yaw_deg"] == -23
            and (place["x"],place["y"],place["z_ref_m"]) == (-.366,-.191,.023)
            and -.015 < place["table_z"] < -.013 and 0 <= error_mm < 1
            and 0 <= angle_deg < .5 and .0465 < width < .048)


PROFICIENT_REVIEW_STREAK = 3


def review_skippable(streak, *, geometry_unchanged, programmatic_ok,
                     last_error=False):
    """True when a repeated confirmation review may be skipped (AGENTS.md).

    Proficiency-gated: only after a verified success streak on unchanged
    geometry and only when a programmatic check covers the outcome. Never
    applies to safety interlocks (grip width, clearance, camera freshness,
    stop on fault).
    """
    return (int(streak) >= PROFICIENT_REVIEW_STREAK and bool(geometry_unchanged)
            and bool(programmatic_ok) and not last_error)
