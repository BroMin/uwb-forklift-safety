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
    def test_dynamic_delay_control_default_and_boolean_validation(self):
        raw = copy.deepcopy(DEFAULT_RUN_CONFIG)
        self.assertIs(raw.pop("dynamic_delay_control"), True)
        self.assertIs(parse_run_config(raw).dynamic_delay_control, True)
        for value in (True, False):
            with self.subTest(value=value):
                self.assertIs(parse_run_config(raw | {"dynamic_delay_control": value}).dynamic_delay_control, value)
        for value in (None, 0, 1, 0.0, 1.0, "true", "false", [], {}):
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "dynamic_delay_control"):
                parse_run_config(raw | {"dynamic_delay_control": value})

    def test_dynamic_delay_control_startup_migration_preserves_custom_and_false(self):
        for configured in (None, False, True):
            raw = copy.deepcopy(DEFAULT_RUN_CONFIG)
            raw.pop("dynamic_delay_control")
            if configured is not None:
                raw["dynamic_delay_control"] = configured
            raw["tag_k_m"] = 1.234
            raw["custom_setting"] = {"keep": [1, 2, 3]}
            expected = True if configured is None else configured
            with self.subTest(configured=configured), TemporaryDirectory() as directory:
                path = Path(directory) / "run.config"
                path.write_text(json.dumps(raw), encoding="utf-8")
                config = load_startup_config(path, update_missing=True)
                self.assertIs(config.dynamic_delay_control, expected)
                saved = json.loads(path.read_text(encoding="utf-8"))
                self.assertEqual(saved, raw | {"dynamic_delay_control": expected})
                self.assertIs(saved["dynamic_delay_control"], expected)
                self.assertIs(load_startup_config(path, update_missing=True).dynamic_delay_control, expected)
                self.assertEqual(json.loads(path.read_text(encoding="utf-8")), saved)

    def test_legacy_auto_skip_migration_and_new_key_precedence(self):
        for current, expected in ((None, False), (True, True), (False, False)):
            raw = copy.deepcopy(DEFAULT_RUN_CONFIG)
            raw.pop("dynamic_delay_control")
            raw["auto_skip"] = False
            raw["custom_setting"] = {"keep": True}
            if current is not None:
                raw["dynamic_delay_control"] = current
            with self.subTest(current=current), TemporaryDirectory() as directory:
                self.assertIs(parse_run_config(raw).dynamic_delay_control, expected)
                path = Path(directory) / "run.config"
                path.write_text(json.dumps(raw), encoding="utf-8")
                self.assertIs(load_startup_config(path, update_missing=True).dynamic_delay_control, expected)
                saved = json.loads(path.read_text(encoding="utf-8"))
                expected_raw = raw | {"dynamic_delay_control": expected}
                expected_raw.pop("auto_skip")
                self.assertEqual(saved, expected_raw)
                self.assertNotIn("auto_skip", saved)
                self.assertIs(saved["dynamic_delay_control"], expected)

    def test_led_matrix_default_and_validation(self):
        raw = copy.deepcopy(DEFAULT_RUN_CONFIG)
        self.assertIs(raw.pop("led_matrix"), False)
        self.assertIs(parse_run_config(raw).led_matrix, False)
        for value in (True, False):
            self.assertIs(parse_run_config(raw | {"led_matrix": value}).led_matrix, value)
        for value in (None, 0, 1, 0.0, "true", [], {}):
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "led_matrix"):
                parse_run_config(raw | {"led_matrix": value})

    def test_missing_led_matrix_is_added_on_startup(self):
        raw = copy.deepcopy(DEFAULT_RUN_CONFIG)
        raw.pop("led_matrix")
        raw.pop("multi_processing")
        raw["execution"] = "threads"
        with TemporaryDirectory() as directory:
            path = Path(directory) / "run.config"
            path.write_text(json.dumps(raw), encoding="utf-8")
            config = load_startup_config(path, update_missing=True)
            self.assertIs(config.led_matrix, False)
            saved = json.loads(path.read_text(encoding="utf-8"))
            self.assertIs(saved["led_matrix"], False)
            self.assertIs(saved["multi_processing"], False)
            self.assertNotIn("execution", saved)
            saved["led_matrix"] = True
            path.write_text(json.dumps(saved), encoding="utf-8")
            self.assertIs(load_startup_config(path, update_missing=True).led_matrix, True)
            self.assertIs(json.loads(path.read_text(encoding="utf-8"))["led_matrix"], True)

    def test_default_is_multi_processing(self):
        raw = copy.deepcopy(DEFAULT_RUN_CONFIG)
        self.assertIs(raw["multi_processing"], True)
        raw.pop("multi_processing")
        config = parse_run_config(raw)
        self.assertIs(config.multi_processing, True)
        self.assertFalse(hasattr(config, "execution"))

    def test_multi_processing_accepts_only_booleans(self):
        for value in (True, False):
            with self.subTest(value=value):
                self.assertIs(parse_run_config(DEFAULT_RUN_CONFIG | {"multi_processing": value}).multi_processing, value)
        for value in (None, 0, 1, 0.0, 1.0, "true", "false", "threads", "processes", [], {}):
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "multi_processing"):
                parse_run_config(DEFAULT_RUN_CONFIG | {"multi_processing": value})

    def test_legacy_execution_is_migrated_and_removed(self):
        for legacy, expected in ((None, True), ("threads", False), ("processes", True)):
            raw = copy.deepcopy(DEFAULT_RUN_CONFIG)
            raw.pop("multi_processing")
            if legacy is not None:
                raw["execution"] = legacy
            raw["tag_k_m"] = 1.234
            raw["custom_setting"] = {"keep": True}
            with self.subTest(legacy=legacy), TemporaryDirectory() as directory:
                path = Path(directory) / "run.config"
                path.write_text(json.dumps(raw), encoding="utf-8")
                self.assertIs(load_startup_config(path, update_missing=True).multi_processing, expected)
                saved = json.loads(path.read_text(encoding="utf-8"))
                expected_raw = raw | {"multi_processing": expected}
                expected_raw.pop("execution", None)
                self.assertEqual(saved, expected_raw)

    def test_explicit_new_key_wins_and_legacy_is_removed(self):
        for value in (True, False):
            for legacy in ("threads", "processes", "invalid", None):
                raw = DEFAULT_RUN_CONFIG | {"multi_processing": value, "execution": legacy}
                with self.subTest(value=value, legacy=legacy), TemporaryDirectory() as directory:
                    self.assertIs(parse_run_config(raw).multi_processing, value)
                    path = Path(directory) / "run.config"
                    path.write_text(json.dumps(raw), encoding="utf-8")
                    self.assertIs(load_startup_config(path, update_missing=True).multi_processing, value)
                    expected = raw.copy()
                    expected.pop("execution")
                    self.assertEqual(json.loads(path.read_text(encoding="utf-8")), expected)

    def test_invalid_legacy_execution_alone_is_rejected(self):
        for value in (None, True, 1, [], {}, "", "thread"):
            raw = copy.deepcopy(DEFAULT_RUN_CONFIG)
            raw.pop("multi_processing")
            raw["execution"] = value
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "execution"):
                parse_run_config(raw)

    def test_main_resolves_execution_before_start(self):
        for configured, override, expected in [
            (False, [], "threads"),
            (True, [], "processes"),
            (False, ["--execution", "processes"], "processes"),
            (True, ["--execution", "threads"], "threads"),
        ]:
            config = parse_run_config(DEFAULT_RUN_CONFIG | {"multi_processing": configured})
            with self.subTest(configured=configured, override=override), \
                    patch.object(sys, "argv", ["realtime.py", *override]), \
                    patch.object(realtime, "load_startup_config", return_value=config), \
                    patch.object(realtime, "start_realtime") as start:
                realtime.main()
            self.assertEqual(start.call_args.args[0].execution, expected)
            self.assertIs(start.call_args.args[1].multi_processing, expected == "processes")
            self.assertIs(config.multi_processing, configured)
