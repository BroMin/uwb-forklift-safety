import copy
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from host.common.config import DEFAULT_RUN_CONFIG, load_startup_config, parse_run_config
from host import realtime


class ExecutionConfigTests(unittest.TestCase):
    def test_legacy_config_defaults_to_processes(self):
        raw = copy.deepcopy(DEFAULT_RUN_CONFIG)
        raw.pop("execution")
        self.assertEqual(parse_run_config(raw).execution, "processes")

    def test_execution_choices(self):
        for execution in ("threads", "processes"):
            with self.subTest(execution=execution):
                self.assertEqual(parse_run_config(DEFAULT_RUN_CONFIG | {"execution": execution}).execution, execution)

    def test_invalid_execution(self):
        for execution in (None, True, 1, [], {}, "", "thread"):
            with self.subTest(execution=execution), self.assertRaisesRegex(ValueError, "execution"):
                parse_run_config(DEFAULT_RUN_CONFIG | {"execution": execution})

    def test_startup_backfills_execution_and_preserves_settings(self):
        raw = copy.deepcopy(DEFAULT_RUN_CONFIG)
        raw.pop("execution")
        raw["tag_k_m"] = 1.234
        raw["custom_setting"] = {"keep": True}
        with TemporaryDirectory() as directory:
            path = Path(directory) / "run.config"
            path.write_text(json.dumps(raw), encoding="utf-8")
            self.assertEqual(load_startup_config(path, update_missing=True).execution, "processes")
            self.assertEqual(json.loads(path.read_text(encoding="utf-8")), raw | {"execution": "processes"})

    def test_main_resolves_execution_before_start(self):
        for configured, override, expected in [
            ("threads", [], "threads"),
            ("processes", [], "processes"),
            ("threads", ["--execution", "processes"], "processes"),
            ("processes", ["--execution", "threads"], "threads"),
        ]:
            config = parse_run_config(DEFAULT_RUN_CONFIG | {"execution": configured})
            with self.subTest(configured=configured, override=override), \
                    patch.object(sys, "argv", ["realtime.py", *override]), \
                    patch.object(realtime, "load_startup_config", return_value=config), \
                    patch.object(realtime, "start_realtime") as start:
                realtime.main()
            self.assertEqual(start.call_args.args[0].execution, expected)
            self.assertEqual(start.call_args.args[1].execution, expected)
            self.assertEqual(config.execution, configured)
