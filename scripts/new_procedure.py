#!/usr/bin/env python3
"""Scaffold a compiled task procedure and its smoke test.

Usage:
    python3 scripts/new_procedure.py my-task --title "Do the thing"

Creates:
    .agents/procedures/my_task.py
    scripts/tests/test_my_task_procedure.py

The generated module follows the ``scripts/task_procedure.py`` interface; fill
in the real phases and verified constants as the task is learned.  An existing
procedure is extended rather than copied when the task is only a variant.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TEMPLATE = ROOT / ".agents/procedures/_template.py"


def slugify(value: str) -> str:
    slug = re.sub(r"[^a-z0-9]+", "-", value.strip().lower()).strip("-")
    if not slug:
        raise SystemExit("task id 不能为空")
    return slug


def module_name(slug: str) -> str:
    return slug.replace("-", "_")


TEST_TEMPLATE = '''#!/usr/bin/env python3
"""Smoke test for the __SLUG__ compiled procedure (no robot needed)."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RUNNER = ROOT / "scripts" / "task_procedure.py"
TASK = "__SLUG__"


def call(*args: str) -> dict:
    out = subprocess.check_output(
        [sys.executable, str(RUNNER), *args], text=True, cwd=ROOT)
    return json.loads(out)


class __CLASS__Test(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.state = Path(self.tmp.name) / "state.json"

    def tearDown(self):
        self.tmp.cleanup()

    def done(self, obs: dict, ok: bool = True) -> dict:
        args = ["done", TASK, "--state", str(self.state),
                "--ok" if ok else "--fail", "--obs", json.dumps(obs)]
        return call(*args)

    def test_smoke_path(self):
        a = call("reset", TASK, "--state", str(self.state))
        self.assertEqual(a["phase"], "preflight")
        self.assertEqual(a["action"], "check_ready")

        a = self.done({"ready": True, "cameras_ok": True,
                       "workspace_clear": True})
        self.assertEqual(a["phase"], "observe")

        a = self.done({"plan": {"example": 1}})
        self.assertEqual(a["phase"], "act")

        a = self.done({"success": True})
        self.assertEqual(a["phase"], "verify")

        a = self.done({"verified": True})
        self.assertEqual(a["phase"], "log")

        a = self.done({"recorded": True})
        self.assertEqual(a["phase"], "complete")


if __name__ == "__main__":
    unittest.main()
'''


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", help="task id, e.g. my-task")
    parser.add_argument("--title", default="")
    parser.add_argument("--force", action="store_true",
                        help="overwrite existing files")
    args = parser.parse_args(argv)

    slug = slugify(args.task)
    mod = module_name(slug)
    title = args.title.strip() or slug.replace("-", " ").capitalize()
    target = ROOT / ".agents" / "procedures" / f"{mod}.py"
    test_target = ROOT / "scripts" / "tests" / f"test_{mod}_procedure.py"

    for path in (target, test_target):
        if path.exists() and not args.force:
            print(f"exists: {path} (use --force to overwrite)", file=sys.stderr)
            return 1

    text = TEMPLATE.read_text(encoding="utf-8")
    text = text.replace("TASK_SLUG", slug).replace("TITLE_TEXT", title)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(text, encoding="utf-8")
    target.chmod(0o755)

    class_name = "".join(part.capitalize() for part in mod.split("_"))
    test_target.parent.mkdir(parents=True, exist_ok=True)
    test_target.write_text(
        TEST_TEMPLATE.replace("__SLUG__", slug).replace("__CLASS__", class_name),
        encoding="utf-8")
    test_target.chmod(0o755)
    print(json.dumps({"task": slug, "procedure": str(target),
                      "test": str(test_target)}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
