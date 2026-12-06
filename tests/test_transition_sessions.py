import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from ship_landing.simulation import transition_sessions as sessions


class SharedSessionsTest(unittest.TestCase):
    def setUp(self):
        engine = Mock()
        self.names = sessions.session_names(2)
        engine.find_matlab.return_value = self.names
        self.engine = engine
        patcher = patch.dict(sys.modules, {"matlab.engine": engine})
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_missing_or_reserved_session_blocks_allocation(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(Path, "home", return_value=Path(tmp)):
            self.engine.find_matlab.return_value = self.names[:1]
            with self.assertRaisesRegex(RuntimeError, self.names[1]), sessions.reserve(self.names):
                self.fail("缺少第二个会话仍分配了分片")
            self.engine.find_matlab.return_value = self.names
            with (
                sessions.reserve(self.names),
                self.assertRaisesRegex(RuntimeError, "另一个调度任务"),
                sessions.reserve(self.names[:1]),
            ):
                self.fail("同一会话被重复分配")
            with sessions.reserve(self.names):
                self.engine.connect_matlab.assert_not_called()

    def test_start_reuses_existing_terminal_and_creates_interactive_login(self):
        self.engine.find_matlab.return_value = self.names[:1]
        with (
            patch.dict(sessions.os.environ, {"MATLAB_BIN": "/matlab/bin/matlab"}),
            patch.object(sessions.shutil, "which", return_value="/matlab/bin/matlab"),
            patch.object(sessions.subprocess, "run") as invoke,
        ):
            invoke.side_effect = [Mock(returncode=0), Mock(returncode=1), Mock(returncode=0)]
            sessions.start_sessions(self.names, "online")
        cmd = invoke.call_args.args[0]
        self.assertEqual(invoke.call_count, 3)
        self.assertIn("new-session", cmd)
        self.assertIn(self.names[1], cmd)
        self.assertEqual(cmd[cmd.index("-licmode") + 1], "online")
        self.assertIn(f"shareEngine('{self.names[1]}')", cmd[-1])
        self.assertNotIn("-batch", cmd)
