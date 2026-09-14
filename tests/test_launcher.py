"""The convenience launcher must parse and its no-interpreter fallback must run."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import tempfile
import unittest


HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RUN = os.path.join(HERE, "run")


class LauncherTest(unittest.TestCase):
    def test_bash_syntax(self) -> None:
        subprocess.run(["bash", "-n", RUN], check=True)

    def test_no_interpreter_fallback_is_valid_shell(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            copied = os.path.join(tmp, "run")
            launcher = Path(RUN).read_text()
            launcher = launcher.replace(
                "/venvs/apps_venv/bin/python", "/masked/apps_venv/bin/python"
            ).replace(
                "/venvs/mini_daemon/bin/python", "/masked/mini_daemon/bin/python"
            )
            Path(copied).write_text(launcher)
            env = os.environ.copy()
            env["MVDIAG_PYTHON"] = "/definitely/not/a/python"
            env["PATH"] = "/usr/bin:/bin"
            proc = subprocess.run(
                ["bash", copied, "--preflight"],
                env=env,
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                check=False,
            )
        self.assertEqual(proc.returncode, 1)
        self.assertIn("No Python with the diagnostic's dependencies", proc.stderr)
        self.assertIn("Interpreters tried", proc.stderr)


if __name__ == "__main__":
    unittest.main()
