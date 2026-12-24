#!/usr/bin/env python3
"""Run a task's compiled procedure as a deterministic state machine.

Why this exists
---------------
OpenRUA should not spend most of a task turn re-deriving the same plan.  Every
repeatable task gets a procedure module in ``.agents/procedures/<task>.py``.
The agent calls this tool with a compact observation and gets exactly the next
action and its pass/fail checks.  New lessons become procedure code + tests,
so the next session is faster and consistent.

Procedure module interface
--------------------------
``TASK`` (str), ``PHASES`` (sequence of str),
``new_state(params: dict) -> dict``,
``next_action(state: dict, obs: dict, *, initial: bool) -> dict``,
``validate_result(state: dict, obs: dict) -> str | None``,
``transition(state: dict, obs: dict) -> str``,
optional ``describe() -> dict`` and ``TITLE`` (str).

Usage
-----
    python3 scripts/task_procedure.py list
    python3 scripts/task_procedure.py reset <task> --params '{"target_face":"barcode"}'
    python3 scripts/task_procedure.py next <task> --obs '{"status":"...", ...}'
    python3 scripts/task_procedure.py done <task> --ok --obs '{"...": ...}'
    python3 scripts/task_procedure.py done <task> --fail --reason "stop"

State is stored in ``logs/tasks/<task>.json`` by default (override with
``--state`` or ``OPENRUA_TASK_STATE``).
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import os
import sys
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PROCEDURES_DIR = Path(
    os.environ.get("OPENRUA_PROCEDURES_DIR", ROOT / ".agents/procedures"))
DEFAULT_STATES_DIR = Path(
    os.environ.get("OPENRUA_TASK_STATE_DIR", ROOT / "logs/tasks"))


# ---------------------------------------------------------------------------
# Discovery and loading
# ---------------------------------------------------------------------------

def _load_module(path: Path):
    name = "openrua_procedure_" + path.stem
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"无法加载流程模块: {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def _validate_module(module, path: Path) -> str:
    for attr in ("TASK", "PHASES", "new_state", "next_action",
                 "validate_result", "transition"):
        if not hasattr(module, attr):
            raise RuntimeError(f"流程模块 {path} 缺少 {attr}")
    return str(module.TASK)


def discover(procedures_dir: Path | None = None) -> dict[str, tuple[object, Path]]:
    directory = Path(procedures_dir or DEFAULT_PROCEDURES_DIR)
    found: dict[str, tuple[object, Path]] = {}
    if not directory.is_dir():
        return found
    # Allow procedure modules to import shared helpers from this directory.
    sys.path.insert(0, str(directory))
    try:
        for path in sorted(directory.glob("*.py")):
            if path.name.startswith("_"):
                continue
            try:
                module = _load_module(path)
                task = _validate_module(module, path)
            except Exception as exc:      # noqa: BLE001 - list should report bad files
                print(f"[task_procedure] skip {path}: {exc}", file=sys.stderr)
                continue
            found[task] = (module, path)
    finally:
        try:
            sys.path.remove(str(directory))
        except ValueError:
            pass
    return found


def _normalize(task: str) -> str:
    return task.strip()


def load_procedure(task: str, procedures_dir: Path | None = None):
    tasks = discover(procedures_dir)
    if task not in tasks:
        aliases = {
            "pick_place_block_face_up": "pick-place-block-face-up",
            "nero": "pick-place-block-face-up",
        }
        task = aliases.get(task, task)
    if task not in tasks:
        available = ", ".join(sorted(tasks)) or "(none)"
        raise SystemExit(f"未找到任务流程 {task!r}；可用: {available}")
    return tasks[task][0]


# ---------------------------------------------------------------------------
# State storage
# ---------------------------------------------------------------------------

def state_path_for(task: str, explicit: str | None = None) -> Path:
    if explicit:
        return Path(explicit).expanduser()
    default = DEFAULT_STATES_DIR / f"{task}.json"
    env = os.environ.get("OPENRUA_TASK_STATE")
    return Path(env).expanduser() if env else default


def load_state(path: Path, module) -> dict:
    if not path.exists():
        return module.new_state({})
    try:
        state = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return module.new_state({})
    if not isinstance(state, dict) or state.get("task") != module.TASK:
        return module.new_state({})
    return state


def save_state(path: Path, state: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    state["updated_at"] = datetime.now(timezone.utc).isoformat()
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(state, indent=2, ensure_ascii=False) + "\n",
                   encoding="utf-8")
    tmp.replace(path)


def record(state: dict, phase: str, action: str, result: str) -> None:
    state.setdefault("history", []).append({
        "at": datetime.now(timezone.utc).isoformat(),
        "phase": phase,
        "action": action,
        "result": result,
    })
    history = state.get("history", [])
    if len(history) > 80:
        state["history"] = history[-80:]


# ---------------------------------------------------------------------------
# Argument helpers
# ---------------------------------------------------------------------------

def load_json_arg(value: str | None, what: str = "JSON") -> dict:
    if value is None:
        return {}
    text = str(value).strip()
    if not text:
        return {}
    if text[0] in "{[":
        data = json.loads(text)
    else:
        path = Path(text).expanduser()
        if path.exists():
            data = json.loads(path.read_text(encoding="utf-8"))
        else:
            data = json.loads(text)
    if not isinstance(data, dict):
        raise SystemExit(f"{what} 必须是 JSON 对象")
    return data


def _print_json(value: dict) -> None:
    print(json.dumps(value, ensure_ascii=False, separators=(",", ":")))


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def _build_parser() -> argparse.ArgumentParser:
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--state", default=None,
                        help="state file (default: logs/tasks/<task>.json)")
    common.add_argument("--procedures-dir", default=None,
                        help="procedure directory (default: .agents/procedures)")
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
        parents=[common])
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("list", parents=[common], help="list available procedures")

    p_reset = sub.add_parser("reset", parents=[common],
                             help="start a fresh task state")
    p_reset.add_argument("task", help="procedure id, e.g. pick-place-block-face-up")
    p_reset.add_argument("--params", default="{}",
                         help="JSON object passed to new_state(), e.g. {\"target_face\":\"barcode\"}")
    p_reset.add_argument("--obs", default=None, help="optional initial observation")
    p_reset.add_argument("--json", action="store_true",
                         help="print only phase/state, not the next action")

    p_next = sub.add_parser("next", parents=[common], help="show the next action")
    p_next.add_argument("task")
    p_next.add_argument("--obs", default=None)

    p_done = sub.add_parser("done", parents=[common],
                            help="record the phase result and show the next action")
    p_done.add_argument("task")
    p_done.add_argument("--ok", action="store_true")
    p_done.add_argument("--fail", action="store_true")
    p_done.add_argument("--obs", default=None)
    p_done.add_argument("--reason", default="")

    p_status = sub.add_parser("status", parents=[common],
                              help="show state and next action")
    p_status.add_argument("task")
    p_status.add_argument("--obs", default=None)

    return parser


def main(argv: list[str] | None = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)
    procedures_dir = (Path(args.procedures_dir).expanduser()
                      if args.procedures_dir else None)

    if args.command == "list":
        tasks = discover(procedures_dir)
        listing = []
        for task, (module, path) in sorted(tasks.items()):
            info = module.describe() if hasattr(module, "describe") else {}
            info = dict(info)
            info.setdefault("task", task)
            info.setdefault("phases", list(getattr(module, "PHASES", ())))
            info["file"] = str(path)
            listing.append(info)
        _print_json({"procedures": listing})
        return 0

    module = load_procedure(args.task, procedures_dir)
    state_path = state_path_for(module.TASK, args.state)

    if args.command == "reset":
        params = load_json_arg(args.params, "params")
        obs = load_json_arg(args.obs, "obs")
        state = module.new_state(params)
        save_state(state_path, state)
        if args.json:
            _print_json({"phase": state["phase"], "state": str(state_path)})
            return 0
        action = module.next_action(state, obs, initial=True)
        save_state(state_path, state)
        _print_json(action)
        return 0

    state = load_state(state_path, module)

    if args.command in ("next", "status"):
        obs = load_json_arg(args.obs, "obs")
        before = state.get("phase")
        action = module.next_action(state, obs, initial=False)
        if state.get("phase") != before:
            record(state, str(before), action.get("action", ""),
                   "abort: " + state.get("abort_reason", ""))
        save_state(state_path, state)
        _print_json(action)
        return 0

    # done
    obs = load_json_arg(args.obs, "obs")
    if args.ok == args.fail:
        raise SystemExit("done 需要且只能指定 --ok 或 --fail 之一")
    phase = str(state.get("phase", ""))
    if phase in ("complete", "abort"):
        _print_json(module.next_action(state, obs, initial=False))
        return 0

    if args.fail:
        state["abort_reason"] = args.reason or f"{phase} failed"
        record(state, phase, phase, "fail: " + state["abort_reason"])
        state["phase"] = "abort"
    else:
        error = module.validate_result(state, obs)
        if error:
            state["abort_reason"] = error
            record(state, phase, phase, "invalid: " + error)
            state["phase"] = "abort"
        else:
            next_phase = module.transition(state, obs)
            record(state, phase, phase, f"ok -> {next_phase}")
            if next_phase == "abort":
                state.setdefault("abort_reason",
                                 "transition returned abort")
            state["phase"] = next_phase
    save_state(state_path, state)
    # The observation belongs to the phase that just ended; render the next
    # phase's action without re-validating that old observation against the
    # new phase's safety requirements.
    action = module.next_action(state, {}, initial=False)
    save_state(state_path, state)
    _print_json(action)
    return 0


if __name__ == "__main__":
    sys.exit(main())
