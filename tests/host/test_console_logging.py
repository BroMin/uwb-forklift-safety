import unittest
from copy import deepcopy
from types import SimpleNamespace
from unittest.mock import Mock, patch
from host.common.config import DEFAULT_RUN_CONFIG, parse_run_config
from host.classes.realtime_session import RealtimeSession


class ConsoleLoggingTests(unittest.TestCase):
    def test_boolean_config(self):
        config = deepcopy(DEFAULT_RUN_CONFIG)
        self.assertTrue(parse_run_config(config).print_log_console)
        config.pop("print_log_console")
        self.assertTrue(parse_run_config(config).print_log_console)
        config["print_log_console"] = False
        self.assertFalse(parse_run_config(config).print_log_console)
        for value in (0, 1, "false", None):
            config["print_log_console"] = value
            with self.assertRaisesRegex(ValueError, "print_log_console"):
                parse_run_config(config)

    def test_disabled_status_still_updates_metrics(self):
        session = SimpleNamespace(config=SimpleNamespace(print_log_console=False),
                                  terminal_fixes={"2": object()}, metrics=Mock(), viewer=Mock())
        session.viewer.system_status.snapshot.return_value = dict(cpu_pct=1, cpu_temp_c=None, ram_used=2, ram_total=3)
        with patch("builtins.print") as output:
            RealtimeSession.print_status(session, 1)
        output.assert_not_called()
        session.metrics.tick.assert_called_once_with(emit=False)
        self.assertEqual(session.metrics.value.call_count, 3)
        self.assertFalse(session.terminal_fixes)

    def test_disabled_performance_does_not_build_summary(self):
        session = SimpleNamespace(config=SimpleNamespace(print_log_console=False), performance=Mock())
        RealtimeSession.print_performance(session)
        session.performance.snapshot.assert_not_called()
