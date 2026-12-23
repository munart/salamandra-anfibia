import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
import demo


class TestWindows(unittest.TestCase):
    def test_launcher(self):
        for key, sub in [
            ("ProgramFiles", "Webots/msys64/ucrt64/bin"),
            ("WEBOTS_HOME", "msys64/mingw64/bin"),
        ]:
            with (
                self.subTest(key=key),
                tempfile.TemporaryDirectory(prefix="Program Files ") as root,
            ):
                exe = Path(root) / sub / "webots.exe"
                exe.parent.mkdir(parents=True)
                exe.touch()
                with (
                    patch.dict(os.environ, {key: root}, clear=True),
                    patch.object(demo.sys, "platform", "win32"),
                    patch.object(demo.subprocess, "Popen") as run,
                ):
                    demo.apri()
                    run.assert_called_once_with(
                        [str(exe), str(demo.MONDO)], cwd=str(exe.parent)
                    )

    def test_associazione(self):
        with (
            patch.object(demo.sys, "platform", "win32"),
            patch.object(demo, "webots_windows", return_value=None),
            patch.object(os, "startfile", create=True) as start,
        ):
            demo.apri()
            start.assert_called_once_with(str(demo.MONDO))
