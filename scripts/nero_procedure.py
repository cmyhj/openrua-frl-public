#!/usr/bin/env python3
"""Convenience wrapper for the pick-place block face-up procedure.

The generic runner is ``scripts/task_procedure.py`` and the actual procedure
lives in ``.agents/procedures/pick_place_block_face_up.py``.  This wrapper keeps
the short commands used by older notes/tests and translates the legacy
``--target-face`` / ``--max-retries`` flags into ``--params``.

    python3 scripts/nero_procedure.py reset --target-face barcode
    python3 scripts/nero_procedure.py done --ok --obs '{"status": "..."}'
    python3 scripts/nero_procedure.py --state /tmp/s.json next
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import task_procedure  # noqa: E402

TASK = "pick-place-block-face-up"


def _translate(argv: list[str]) -> list[str]:
    state: str | None = None
    procedures_dir: str | None = None
    params: dict = {}
    rest: list[str] = []
    i = 0
    while i < len(argv):
        arg = argv[i]
        if arg == "--state" and i + 1 < len(argv):
            state = argv[i + 1]
            i += 2
            continue
        if arg.startswith("--state="):
            state = arg.split("=", 1)[1]
            i += 1
            continue
        if arg == "--procedures-dir" and i + 1 < len(argv):
            procedures_dir = argv[i + 1]
            i += 2
            continue
        if arg.startswith("--procedures-dir="):
            procedures_dir = arg.split("=", 1)[1]
            i += 1
            continue
        if arg == "--target-face" and i + 1 < len(argv):
            params["target_face"] = argv[i + 1]
            i += 2
            continue
        if arg.startswith("--target-face="):
            params["target_face"] = arg.split("=", 1)[1]
            i += 1
            continue
        if arg == "--max-retries" and i + 1 < len(argv):
            params["max_retries"] = int(argv[i + 1])
            i += 2
            continue
        if arg.startswith("--max-retries="):
            params["max_retries"] = int(arg.split("=", 1)[1])
            i += 1
            continue
        rest.append(arg)
        i += 1

    if not rest:
        rest = ["status"]
    command = rest[0]
    if command == "list":
        out = ["list"]
    else:
        out = [command, TASK, *rest[1:]]
        if command == "reset" and params:
            out += ["--params", json.dumps(params)]
    if state is not None:
        out += ["--state", state]
    if procedures_dir is not None:
        out += ["--procedures-dir", procedures_dir]
    return out


def main(argv: list[str] | None = None) -> int:
    raw = list(sys.argv[1:] if argv is None else argv)
    return task_procedure.main(_translate(raw))


if __name__ == "__main__":
    sys.exit(main())
