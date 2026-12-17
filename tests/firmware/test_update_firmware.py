"""장비 없이 승인·대상 선택·원본 보존·임시 SDK 정리와 실패 시 중단을 검증한다."""

import contextlib
import importlib.util
import io
import json
import os
from pathlib import Path
import stat
import subprocess
import tempfile
import unittest
from unittest.mock import patch
import zipfile


SCRIPT = Path(__file__).resolve().parents[2] / "firmware/update_firmware.py"
SPEC = importlib.util.spec_from_file_location("update_firmware", SCRIPT)
updater = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(updater)


class UpdateFirmwareTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name).resolve()
        self.sdk = self.root / "sdk with spaces"
        self.source = self.root / "firmware"
        self.source.mkdir()
        self.data = self.root / "data"
        self.calibration = self.data / "calib" / "config.json"
        self.calibration.parent.mkdir(parents=True)
        self.calibration.write_bytes(b"keep calibration")
        for name, value in (("DIRECTORY_SOURCE", self.source), ("DIRECTORY_SDK", self.sdk),
                            ("DIRECTORY_DATA", self.data)):
            setting = patch.object(updater, name, value)
            setting.start()
            self.addCleanup(setting.stop)
        for relative in (
            updater.DIRECTORY_TARGET / "CMakeLists.txt",
            Path("Projects/Common/cmakefiles/arm-none-eabi-gcc.cmake"),
            Path("Projects/FreeRTOS/CLI/Common/cmakefiles/CLI-FreeRTOS.cmake"),
            Path("SDK_BSP/Nordic/CMakeLists.txt"),
            Path("SDK_BSP/Nordic/custom/config.h"),
            Path("SDK_BSP/Nordic/SDK_17_1_0/external/freertos/source/tasks.c"),
            Path("SDK_BSP/Nordic/SDK_17_1_0/modules/nrfx/nrfx.h"), Path("Libs/test.a"),
        ):
            target = self.sdk / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(b"fake SDK\n")
        self.excluded = [
            Path("BuildOutput/old.hex"), Path(".venv/bin/python"),
            Path("Src/__pycache__/cache.pyc"),
        ]
        self.preserved = list(map(Path, (
            "Projects/FreeRTOS/UCI/unrelated.c",
            "SDK_BSP/Nordic/SDK_17_1_0/documentation/manual.txt",
            "SDK_BSP/Nordic/SDK_17_1_0/examples/example.c",
            "SDK_BSP/Nordic/SDK_17_1_0/external_tools/tool.txt",
        )))
        for relative in self.excluded + self.preserved:
            target = self.sdk / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(b"do not copy")
        self.firmware_paths = tuple(map(Path, (
            "Src/HAL/Src/nrfx/HAL_uart.c",
            "Src/Apps/Src/listener/listener_fn.c",
            "Src/Apps/Src/listener/task_listener.c",
            "Src/Apps/Src/simpletx/simpletx.c",
            "Src/Apps/Src/simpletx/simpletx.h",
            "Src/Apps/Src/simpletx/task_simpletx.c",
            "Src/Apps/Src/simpletx/CMakeLists.txt",
            "Src/Apps/Src/common/cmd/cmd_fn.c",
            "Src/Apps/Src/common/CMakeLists.txt",
            "Projects/FreeRTOS/CLI/DWM3001CDK/project_CLI.cmake",
            "Projects/FreeRTOS/CLI/Common/cmakefiles/CLI-FreeRTOS.cmake",
        )))
        for relative in self.firmware_paths:
            source = self.source / relative
            source.parent.mkdir(parents=True, exist_ok=True)
            source.write_bytes(b"new firmware\n")
            target = self.sdk / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(b"existing SDK firmware\n")
        self.stages = []
        self.output = ""

    def run_main(self, answers=("2", "Y")):
        output = io.StringIO()
        with patch("builtins.input", side_effect=answers), \
             contextlib.redirect_stdout(output), contextlib.redirect_stderr(output):
            result = updater.main()
        self.output = output.getvalue()
        return result

    def snapshot(self):
        return {
            str(path.relative_to(self.sdk)): (path.read_bytes(), path.stat().st_mtime_ns)
            for path in self.sdk.rglob("*") if path.is_file()
        }

    def assert_cleaned(self):
        expected = {self.calibration.parent}
        cache = self.data / "sdk-cache"
        if cache.exists():
            expected.add(cache)
            self.assertEqual(list(cache.glob("firmware-update-*")), [])
        self.assertEqual(set(self.data.iterdir()), expected)
        self.assertEqual(self.calibration.read_bytes(), b"keep calibration")
        for stage in self.stages:
            self.assertFalse(stage.exists())

    def fake_build(self, sdk, cmake, make, jobs):
        self.stages.append(sdk)
        self.assertEqual(sdk.parent, self.data)
        self.assertNotEqual(sdk, self.sdk)
        for relative in self.firmware_paths:
            self.assertEqual((sdk / relative).read_bytes(), b"new firmware\n")
        hex_file = updater.build_directory(sdk) / updater.FIRMWARE_HEX
        hex_file.parent.mkdir(parents=True)
        hex_file.write_bytes(b":00000001FF\n")
        return hex_file

    @contextlib.contextmanager
    def external_tools(self):
        with patch.object(updater, "find_tool", return_value="JLinkExe"), \
             patch.object(updater, "scan_boards", return_value={"111": "first", "222": "second"}) as scan, \
             patch.object(updater, "check_build_tools", return_value=("cmake", "make")) as tools, \
             patch.object(updater, "build_sdk", side_effect=self.fake_build) as build, \
             patch.object(updater, "flash_boards") as flash:
            yield scan, tools, build, flash

    def test_windows_tool_path_keeps_path_first_and_discovers_local_tools(self):
        programs = self.root / "Program Files"
        tools = self.data / "firmware-validation-tools-123"
        executables = [
            programs / "SEGGER/JLink_V1012/JLink.exe",
            tools / "cmake/cmake-3/bin/cmake.exe",
            tools / "arm/gcc-arm-none-eabi-10/bin/arm-none-eabi-gcc.exe",
            tools / "ninja/ninja.exe",
        ]
        for path in executables:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.touch()
        env = {"PATH": "existing", "ProgramFiles": str(programs), "ProgramW6432": str(programs)}
        with patch.dict(os.environ, env, clear=True):
            paths = updater.windows_tool_path().split(os.pathsep)
            self.assertEqual(os.environ["PATH"], "existing")
        self.assertEqual(paths, ["existing", *(str(path.parent) for path in executables)])

    def test_ninja_generator_matches_executable_and_preserves_make_support(self):
        for name, generator in (("ninja.EXE", "Ninja"),
                                ("mingw32-make.exe", "MinGW Makefiles" if os.name == "nt" else "Unix Makefiles")):
            with self.subTest(name=name):
                make = self.root / "bin with spaces" / name
                configure, _ = updater.build_commands(self.sdk, make=str(make))
                self.assertEqual(configure[configure.index("-G") + 1], generator)
                self.assertIn("-DCMAKE_MAKE_PROGRAM=" + make.as_posix(), configure)

    def test_windows_falls_back_to_ninja_when_mingw_is_missing(self):
        def locate(name):
            return None if name == "mingw32-make" else name

        with patch.object(updater.os, "name", "nt"), patch.object(updater.shutil, "which", side_effect=locate):
            self.assertEqual(updater.check_build_tools(), ("cmake", "ninja"))
        with patch.object(updater.os, "name", "nt"), patch.object(updater.shutil, "which", side_effect=lambda name: name):
            self.assertEqual(updater.check_build_tools(), ("cmake", "mingw32-make"))

    def test_parse_multiple_probes_and_ignore_duplicates(self):
        output = (
            "J-Link[0]: Connection: USB, Serial number: 760197764, ProductName: Qorvo\n"
            "J-Link[1]: Connection: USB, Serial number: 760144486, ProductName: Qorvo\n"
            "S/N: 760197764\n"
        )
        self.assertEqual(list(updater.parse_boards(output)), ["760197764", "760144486"])
        self.assertEqual(updater.parse_boards("Version: 812\nUSB address: 123\n"), {})

    def test_missing_json_is_created_from_current_source_defaults(self):
        config = self.source / "update_firmware.json"
        self.assertFalse(config.exists())
        with contextlib.redirect_stdout(io.StringIO()):
            updater.load_settings()
        settings = json.loads(config.read_text(encoding="utf-8"))
        self.assertEqual(settings, {
            "DIRECTORY_SDK": str(self.sdk),
            "DIRECTORY_TARGET": updater.DIRECTORY_TARGET.as_posix(),
            "BUILD_TYPE": updater.BUILD_TYPE,
            "BUILD_JOBS": updater.BUILD_JOBS,
            "DEVICE": updater.DEVICE,
            "FIRMWARE_HEX": updater.FIRMWARE_HEX,
        })
        self.assertNotIn(config, updater.discover_firmware())

    def test_existing_json_values_are_used_without_overwriting_config(self):
        config = self.source / "update_firmware.json"
        config.write_text(json.dumps({
            "DIRECTORY_SDK": str(self.sdk), "BUILD_TYPE": "Release", "BUILD_JOBS": 2,
            "DEVICE": "nrf52840_xxaa", "FIRMWARE_HEX": "custom.hex",
        }), encoding="utf-8-sig")
        before = config.read_bytes()
        with patch.multiple(updater, BUILD_TYPE=updater.BUILD_TYPE, BUILD_JOBS=updater.BUILD_JOBS,
                            DEVICE=updater.DEVICE, FIRMWARE_HEX=updater.FIRMWARE_HEX), \
             self.external_tools() as (_, _, build, flash):
            self.assertEqual(self.run_main(), 0)
            self.assertEqual(build.call_args.args[3], 2)
            self.assertEqual(updater.DEVICE, "nrf52840_xxaa")
            self.assertIn("Release", str(flash.call_args.args[2]))
            self.assertEqual(flash.call_args.args[2].name, "custom.hex")
        self.assertEqual(config.read_bytes(), before)
        self.assert_cleaned()

    def test_invalid_json_settings_stop_before_device_access_and_are_preserved(self):
        config = self.source / "update_firmware.json"
        cases = ["{invalid JSON", "[]", '{"BUILD_JOBS": 0}', '{"BUILD_JOBS": true}',
                 '{"DIRECTORY_SDK": ""}', '{"DIRECTORY_TARGET": "../escape"}',
                 '{"FIRMWARE_HEX": "../elsewhere.hex"}', '{"unknown_setting": 1}']
        for content in cases:
            with self.subTest(content=content), patch.object(updater, "find_tool") as tool:
                config.write_text(content, encoding="utf-8")
                self.assertEqual(self.run_main(()), 1)
                tool.assert_not_called()
                self.assertEqual(config.read_text(encoding="utf-8"), content)
        self.assert_cleaned()

    def test_selection_accepts_numbers_and_all_without_other_targets(self):
        boards = {"111": "a", "222": "b", "333": "c"}
        for answer, expected in (("3,1,3", ["333", "111"]), ("all", list(boards)), ("q", [])):
            with self.subTest(answer=answer), patch("builtins.input", return_value=answer):
                self.assertEqual(updater.select_boards(boards), expected)
        for answer in ("0", "4", "", "invalid"):
            with self.subTest(answer=answer), patch("builtins.input", return_value=answer):
                with self.assertRaises(updater.UpdateError):
                    updater.select_boards(boards)
        with self.assertRaises(updater.UpdateError):
            updater.select_boards(boards, ["444"])

    def test_one_confirmation_flashes_only_selected_device_and_cleans_sdk(self):
        before = self.snapshot()
        with self.external_tools() as (_, _, build, flash):
            self.assertEqual(self.run_main(), 0)
        build.assert_called_once()
        self.assertEqual(flash.call_args.args[1], ["222"])
        self.assertTrue(flash.call_args.args[2].is_relative_to(self.stages[0]))
        self.assertIn("SDK 절대경로 (원본, 읽기 전용)", self.output)
        self.assertIn(f"원본 SDK와 내용이 다른 펌웨어 파일: {len(self.firmware_paths)}개", self.output)
        self.assertEqual(self.snapshot(), before)
        self.assert_cleaned()

    def test_all_updates_every_detected_probe(self):
        with self.external_tools() as (_, _, _, flash):
            self.assertEqual(self.run_main(("all", "Y")), 0)
        self.assertEqual(flash.call_args.args[1], ["111", "222"])
        self.assertIn("펌웨어 기록 완료 2/2대 (SN: 111, 222)", self.output)
        self.assert_cleaned()

    def test_cancel_never_copies_builds_or_flashes(self):
        before = self.snapshot()
        for answers in (("1", "N"), ("q",)):
            with self.subTest(answers=answers), self.external_tools() as (_, tools, build, flash), \
                 patch.object(updater, "copy_sdk") as copy:
                self.assertEqual(self.run_main(answers), 0)
                copy.assert_not_called()
                tools.assert_not_called()
                build.assert_not_called()
                flash.assert_not_called()
        self.assertEqual(self.snapshot(), before)
        self.assert_cleaned()

    def test_preview_compares_content_and_marks_unchanged_files(self):
        relative = self.firmware_paths[0]
        (self.source / relative).write_bytes((self.sdk / relative).read_bytes())
        with self.external_tools():
            self.assertEqual(self.run_main(("1", "N")), 0)
        self.assertIn(f"[동일] {relative.as_posix()}", self.output)
        self.assertIn(f"원본 SDK와 내용이 다른 펌웨어 파일: {len(self.firmware_paths) - 1}개", self.output)
        self.assert_cleaned()

    def test_staging_prepares_whole_sdk_and_preserves_original(self):
        before = self.snapshot()
        files = updater.prepare_files(self.sdk)
        with contextlib.redirect_stdout(io.StringIO()), updater.temporary_sdk(self.sdk, files) as staging:
            self.stages.append(staging)
            self.assertEqual(staging.parent, self.data)
            self.assertTrue((staging / "SDK_BSP/Nordic/custom/config.h").is_file())
            self.assertTrue((staging / "SDK_BSP/Nordic/SDK_17_1_0/modules/nrfx/nrfx.h").is_file())
            for relative in self.excluded:
                self.assertFalse((staging / relative).exists(), relative)
            for relative in self.preserved:
                self.assertEqual((staging / relative).read_bytes(), (self.sdk / relative).read_bytes())
            for entry in files:
                self.assertEqual((staging / entry.relative).read_bytes(), entry.content)
            (staging / "Libs/test.a").write_bytes(b"modified copy")
        self.assertEqual(self.snapshot(), before)
        self.assert_cleaned()

    def test_readonly_files_can_be_overlaid_and_removed(self):
        target = self.sdk / self.firmware_paths[0]
        target.chmod(stat.S_IREAD)
        self.addCleanup(target.chmod, stat.S_IREAD | stat.S_IWRITE)
        with self.external_tools():
            self.assertEqual(self.run_main(), 0)
        self.assertEqual(target.read_bytes(), b"existing SDK firmware\n")
        self.assert_cleaned()

    def test_errors_and_ctrl_c_clean_staging_and_prevent_flash(self):
        before = self.snapshot()
        for error, status in ((updater.UpdateError("build failed"), 1),
                              (OSError("disk error"), 1), (KeyboardInterrupt(), 130)):
            with self.subTest(error=type(error).__name__), self.external_tools() as (_, _, build, flash):
                def fail(sdk, *args):
                    self.stages.append(sdk)
                    raise error
                build.side_effect = fail
                self.assertEqual(self.run_main(), status)
                flash.assert_not_called()
            self.assertEqual(self.snapshot(), before)
            self.assert_cleaned()

    def test_copy_failure_and_interruption_clean_partial_sdk(self):
        before = self.snapshot()
        for error, status in ((OSError("copy failed"), 1), (KeyboardInterrupt(), 130)):
            with self.subTest(error=type(error).__name__), self.external_tools() as (_, _, build, flash), \
                 patch.object(updater.shutil, "copytree", side_effect=error):
                self.assertEqual(self.run_main(), status)
                build.assert_not_called()
                flash.assert_not_called()
            self.assertEqual(self.snapshot(), before)
            self.assert_cleaned()

    def test_flash_failure_cleans_hex_and_sdk(self):
        with self.external_tools() as (_, _, _, flash):
            flash.side_effect = updater.UpdateError("flash failed")
            self.assertEqual(self.run_main(), 1)
        self.assert_cleaned()

    def test_disconnected_target_prevents_all_flashes_and_cleans_sdk(self):
        with self.external_tools() as (scan, _, _, flash):
            scan.side_effect = [{"111": "first", "222": "second"}, {"222": "second"}]
            self.assertEqual(self.run_main(("all", "Y")), 1)
            flash.assert_not_called()
        self.assert_cleaned()

    def test_empty_source_trees_are_rejected_before_build(self):
        for relative in self.firmware_paths:
            (self.source / relative).unlink()
        with self.external_tools() as (_, _, build, flash):
            self.assertEqual(self.run_main(("1",)), 1)
            build.assert_not_called()
            flash.assert_not_called()
        self.assert_cleaned()

    def test_two_cmake_files_keep_their_names_and_separate_sdk_destinations(self):
        expected = {
            "Src/Apps/Src/common/CMakeLists.txt": b"common build settings\n",
            "Src/Apps/Src/simpletx/CMakeLists.txt": b"simpletx build settings\n",
        }
        for relative, content in expected.items():
            (self.source / relative).write_bytes(content)
        before = self.snapshot()
        files = updater.prepare_files(self.sdk)
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            updater.show_plan(self.sdk, files, ["111"])
            with updater.temporary_sdk(self.sdk, files) as staging:
                for relative, content in expected.items():
                    self.assertEqual((staging / relative).read_bytes(), content)
        for relative in expected:
            self.assertIn(relative, output.getvalue())
        self.assertEqual(self.snapshot(), before)
        self.assert_cleaned()

    def test_new_simpletx_files_can_be_added_to_pristine_sdk(self):
        added = []
        for relative in self.firmware_paths:
            if relative.parent == Path("Src/Apps/Src/simpletx"):
                target = self.sdk / relative
                target.unlink()
                added.append(target)
        added[0].parent.rmdir()
        before = self.snapshot()
        with self.external_tools() as (_, _, _, flash):
            self.assertEqual(self.run_main(), 0)
            flash.assert_called_once()
        self.assertEqual(self.output.count("[추가]"), 4)
        self.assertEqual(self.snapshot(), before)
        self.assert_cleaned()

    def test_discovery_finds_all_firmware_files_and_excludes_updater_and_caches(self):
        added = {"Src/new/deep/extra.bin": b"new source data",
                 "Projects/Other/new/settings.json": b"new project settings",
                 "SDK_BSP/new/config.h": b"new BSP configuration",
                 "root-config.txt": b"root-level SDK configuration"}
        ignored = ("update_firmware.py", "update_firmware.json", "__pycache__/update_firmware.pyc", ".venv/bin/python")
        for relative, content in added.items():
            source = self.source / relative
            source.parent.mkdir(parents=True, exist_ok=True)
            source.write_bytes(content)
        for relative in ignored:
            source = self.source / relative
            source.parent.mkdir(parents=True, exist_ok=True)
            source.write_bytes(b"outside Src and Projects")
        before = self.snapshot()
        files = updater.prepare_files(self.sdk)
        self.assertEqual({entry.relative for entry in files}, set(self.firmware_paths) | set(map(Path, added)))
        with contextlib.redirect_stdout(io.StringIO()), updater.temporary_sdk(self.sdk, files) as staging:
            for relative, content in added.items():
                self.assertEqual((staging / relative).read_bytes(), content)
            for relative in ignored:
                self.assertFalse((staging / relative).exists())
        self.assertEqual(self.snapshot(), before)
        self.assert_cleaned()

    def test_project_files_outside_baseline_folders_are_also_copied(self):
        contents = {"Projects/Other/changed.txt": (b"original", b"edited"),
                    "Projects/Other/identical.txt": (b"same", b"same")}
        for relative, (original, local) in contents.items():
            target = self.sdk / relative
            source = self.source / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            source.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(original)
            source.write_bytes(local)
        before = self.snapshot()
        files = updater.prepare_files(self.sdk)
        with contextlib.redirect_stdout(io.StringIO()), updater.temporary_sdk(self.sdk, files) as staging:
            for relative, (_, content) in contents.items():
                self.assertEqual((staging / relative).read_bytes(), content)
        self.assertEqual(self.snapshot(), before)
        self.assert_cleaned()

    def test_source_links_are_rejected_before_traversal_or_copy(self):
        real_is_link = updater.is_link
        for relative in ("Src", "Src/Apps", "Src/HAL/Src/nrfx/HAL_uart.c"):
            forbidden = self.source / relative
            with self.subTest(relative=relative), patch.object(
                updater, "is_link", side_effect=lambda path: path == forbidden or real_is_link(path)
            ):
                with self.assertRaisesRegex(updater.UpdateError, "링크"):
                    updater.discover_firmware()

    def test_sdk_relative_paths_cannot_escape_sdk(self):
        for relative in ("../outside", self.root / "outside"):
            with self.subTest(relative=relative):
                with self.assertRaises(updater.UpdateError):
                    updater.sdk_path(self.sdk, relative)

    def test_original_zip_is_prepared_before_adding_new_firmware(self):
        archive_path = self.root / "original SDK.zip"
        with zipfile.ZipFile(archive_path, "w", compression=zipfile.ZIP_DEFLATED) as archive:
            for source in self.sdk.rglob("*"):
                if not source.is_file():
                    continue
                relative = source.relative_to(self.sdk)
                if relative.is_relative_to(Path("Src/Apps/Src/simpletx")):
                    continue
                archive.write(source, relative.as_posix())
            archive.writestr("empty-original-directory/", b"")
            copied_entries = [info for info in archive.infolist() if not info.is_dir()
                              and not any(part in updater.SDK_IGNORED_NAMES for part in Path(info.filename).parts)]
        before = archive_path.read_bytes()
        files = updater.prepare_files(archive_path)
        self.assertEqual(sum(entry.original is None for entry in files), 4)
        output = io.StringIO()
        with contextlib.redirect_stdout(output), updater.temporary_sdk(archive_path, files) as staging:
            for relative in self.firmware_paths:
                self.assertEqual((staging / relative).read_bytes(), b"new firmware\n")
            for relative in self.preserved:
                self.assertEqual((staging / relative).read_bytes(), (self.sdk / relative).read_bytes())
            for relative in self.excluded:
                self.assertFalse((staging / relative).exists())
            self.assertTrue((staging / "empty-original-directory").is_dir())
        self.assertEqual(archive_path.read_bytes(), before)
        self.assertIn("SDK 폴더 준비: 100.0% | 1/1 폴더", output.getvalue())
        self.assertIn(f"SDK 압축 해제: 100.0% | {len(copied_entries):,}/{len(copied_entries):,} 파일", output.getvalue())
        self.assertNotIn("\r", output.getvalue())
        self.assert_cleaned()

    def test_large_file_progress_updates_before_file_is_finished(self):
        clock = [0.0]

        class TimedReader(io.BytesIO):
            def read(self, size=-1):
                clock[0] += 1.0
                return super().read(size)

        content = b"x" * (2 * 1024 * 1024)
        output, copied = io.StringIO(), io.BytesIO()
        with contextlib.redirect_stdout(output), patch.object(updater.time, "monotonic", side_effect=lambda: clock[0]):
            progress = updater.SDKProgress("SDK 압축 해제", 1, len(content))
            progress.copy_stream(TimedReader(content), copied)
            progress.file_done()
            progress.finish()
        self.assertEqual(copied.getvalue(), content)
        self.assertIn("50.0% | 0/1 파일 | 1.0/2.0 MiB", output.getvalue())
        self.assertIn("100.0% | 1/1 파일 | 2.0/2.0 MiB", output.getvalue())

    def test_folder_progress_counts_only_copied_files(self):
        (self.sdk / "Libs/large.bin").write_bytes(b"a" * (1024 * 1024))
        expected = [source for source in self.sdk.rglob("*") if source.is_file()
                    and not any(part in updater.SDK_IGNORED_NAMES for part in source.relative_to(self.sdk).parts)]
        before = self.snapshot()
        output = io.StringIO()
        with contextlib.redirect_stdout(output), updater.temporary_sdk(self.sdk, updater.prepare_files(self.sdk)) as staging:
            self.assertEqual((staging / "Libs/large.bin").read_bytes(), b"a" * (1024 * 1024))
        self.assertIn(f"SDK 파일 복사: 100.0% | {len(expected):,}/{len(expected):,} 파일 | 1.0/1.0 MiB", output.getvalue())
        self.assertEqual(self.snapshot(), before)
        self.assert_cleaned()

    def test_zip_paths_cannot_escape_temporary_sdk(self):
        archive_path = self.root / "unsafe.zip"
        with zipfile.ZipFile(archive_path, "w") as archive:
            archive.writestr("../escape.c", b"must not extract")
        with self.assertRaises(updater.UpdateError):
            updater.prepare_files(archive_path)
        self.assertFalse((self.root / "escape.c").exists())
        self.assert_cleaned()

    def make_sdk_zip(self, path=None):
        archive_path = path or self.root / "cached SDK.zip"
        with zipfile.ZipFile(archive_path, "w", compression=zipfile.ZIP_DEFLATED) as archive:
            for source in self.sdk.rglob("*"):
                if source.is_file():
                    archive.write(source, source.relative_to(self.sdk).as_posix())
        return archive_path

    def test_zip_cache_is_reused_and_never_patched_with_project_firmware(self):
        archive = self.make_sdk_zip()
        files = updater.prepare_files(archive)
        real_extract = updater.extract_sdk
        with patch.object(updater, "extract_sdk", wraps=real_extract) as extract, \
             contextlib.redirect_stdout(io.StringIO()):
            with updater.temporary_sdk(archive, files):
                pass
            cache = next((self.data / "sdk-cache").glob("*/sdk"))
            before = {path.relative_to(cache): path.read_bytes() for path in cache.rglob("*") if path.is_file()}
            for entry in files:
                self.assertEqual((cache / entry.relative).read_bytes(), entry.original)
            with updater.temporary_sdk(archive, files) as staging:
                self.assertEqual((staging / files[0].relative).read_bytes(), files[0].content)
            extract.assert_called_once()
            self.assertEqual({path.relative_to(cache): path.read_bytes() for path in cache.rglob("*") if path.is_file()}, before)
        self.assert_cleaned()

    def test_changed_zip_uses_a_new_original_cache(self):
        archive = self.make_sdk_zip()
        with contextlib.redirect_stdout(io.StringIO()):
            with updater.temporary_sdk(archive, updater.prepare_files(archive)):
                pass
            (self.sdk / "Libs/test.a").write_bytes(b"updated original library")
            self.make_sdk_zip(archive)
            with updater.temporary_sdk(archive, updater.prepare_files(archive)) as staging:
                self.assertEqual((staging / "Libs/test.a").read_bytes(), b"updated original library")
        self.assertEqual(len(list((self.data / "sdk-cache").glob("*/complete.json"))), 2)
        self.assert_cleaned()

    def test_cache_publication_retries_temporary_windows_lock(self):
        archive = self.make_sdk_zip()
        rename = Path.rename
        attempts = []

        def locked_once(source, destination):
            attempts.append(source)
            if len(attempts) == 1:
                raise PermissionError("temporary cache file lock")
            return rename(source, destination)

        with patch.object(Path, "rename", new=locked_once), patch.object(updater.time, "sleep"), \
             contextlib.redirect_stdout(io.StringIO()):
            with updater.temporary_sdk(archive, updater.prepare_files(archive)):
                pass
        self.assertEqual(len(attempts), 2)
        self.assert_cleaned()

    def test_incomplete_cache_is_rebuilt(self):
        archive = self.make_sdk_zip()
        with contextlib.redirect_stdout(io.StringIO()):
            with updater.temporary_sdk(archive, updater.prepare_files(archive)):
                pass
            cache = next((self.data / "sdk-cache").glob("*/sdk"))
            (cache / "Libs/test.a").unlink()
            with updater.temporary_sdk(archive, updater.prepare_files(archive)) as staging:
                self.assertTrue((staging / "Libs/test.a").is_file())
                self.assertTrue((cache / "Libs/test.a").is_file())
        self.assert_cleaned()

    def test_interrupted_extraction_is_not_saved_as_a_complete_cache(self):
        archive = self.make_sdk_zip()
        files = updater.prepare_files(archive)
        with patch.object(updater, "extract_sdk", side_effect=KeyboardInterrupt), \
             contextlib.redirect_stdout(io.StringIO()), self.assertRaises(KeyboardInterrupt):
            with updater.temporary_sdk(archive, files):
                self.fail("Extraction should have stopped")
        self.assertEqual(list((self.data / "sdk-cache").iterdir()), [])
        self.assert_cleaned()

    def test_cleanup_retries_temporary_windows_file_locks(self):
        files = updater.prepare_files(self.sdk)
        real_rmtree = updater.shutil.rmtree
        calls = []

        def temporarily_locked(path, **kwargs):
            calls.append(path)
            if len(calls) == 1:
                raise PermissionError("temporary sharing violation")
            return real_rmtree(path, **kwargs)

        with patch.object(updater.shutil, "rmtree", side_effect=temporarily_locked), \
             patch.object(updater.time, "sleep") as wait, contextlib.redirect_stdout(io.StringIO()):
            with updater.temporary_sdk(self.sdk, files) as staging:
                self.stages.append(staging)
        self.assertEqual(len(calls), 2)
        wait.assert_called_once_with(0.5)
        self.assert_cleaned()

    def test_cleanup_never_deletes_existing_data_or_sdk(self):
        for target in (self.data, self.calibration.parent, self.sdk):
            with self.subTest(target=target), self.assertRaises(updater.UpdateError):
                updater.remove_temporary_sdk(target, self.data)
        self.assertTrue(self.sdk.exists())
        self.assert_cleaned()

    def test_staging_cannot_write_inside_original_sdk(self):
        before = self.snapshot()
        with patch.object(updater, "DIRECTORY_DATA", self.sdk / "data"), self.external_tools():
            self.assertEqual(self.run_main(), 1)
        self.assertEqual(self.snapshot(), before)
        self.assertFalse((self.sdk / "data").exists())

    def test_approved_firmware_snapshot_is_used_if_source_changes_later(self):
        files = updater.prepare_files(self.sdk)
        files[0].source.write_bytes(b"changed after confirmation")
        with contextlib.redirect_stdout(io.StringIO()), updater.temporary_sdk(self.sdk, files) as staging:
            self.assertEqual((staging / files[0].relative).read_bytes(), b"new firmware\n")
        self.assert_cleaned()

    def test_sdk_changed_since_preview_aborts_and_cleans_staging(self):
        files = updater.prepare_files(self.sdk)
        (self.sdk / files[0].relative).write_bytes(b"SDK changed after preview")
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(updater.UpdateError):
            with updater.temporary_sdk(self.sdk, files):
                self.fail("SDK change must stop before building")
        self.assert_cleaned()

    def test_confirm_reprompts_until_y_or_n(self):
        with patch("builtins.input", side_effect=["", "maybe", "y"]) as answer, \
             contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(updater.confirm_path("진행?"))
        self.assertEqual(answer.call_count, 3)

    def test_build_commands_and_hex_are_inside_staged_sdk(self):
        files = updater.prepare_files(self.sdk)
        with contextlib.redirect_stdout(io.StringIO()), updater.temporary_sdk(self.sdk, files) as staging:
            configure, compile_command = updater.build_commands(staging, jobs=2)
            self.assertIn("-DPROJECT_BASE=" + staging.as_posix(), configure)
            self.assertIn("-DMY_TARGET_SCRIPT=" + (staging / updater.DIRECTORY_TARGET / "project_CLI.cmake").as_posix(), configure)
            self.assertNotIn(self.sdk.as_posix(), " ".join(configure))
            self.assertIn("--clean-first", compile_command)
            self.assertEqual(compile_command[-2:], ["--parallel", "2"])
            with patch.object(updater, "run_command") as command:
                with self.assertRaises(updater.UpdateError):
                    updater.build_sdk(staging, "cmake", "make", 4)
                self.assertEqual(command.call_count, 2)
        self.assert_cleaned()

    def test_flash_failure_stops_remaining_boards_and_reports_completed_serial(self):
        with patch.object(updater, "run_jlink", side_effect=["ok", updater.UpdateError("write failed")]) as jlink, \
             contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(updater.UpdateError, "SN=222 기록 실패.*완료 1/3대.*111"):
                updater.flash_boards("JLinkExe", ["111", "222", "333"], self.root / "new.hex")
        self.assertEqual(jlink.call_count, 2)

    def test_jlink_pins_serial_and_contains_no_role_commands(self):
        def inspect(command, **kwargs):
            self.assertEqual(command[command.index("-USB") + 1], "222")
            self.command_script = Path(command[command.index("-CommandFile") + 1])
            script = self.command_script.read_text(encoding="utf-8")
            self.assertIn('loadfile "', script)
            for forbidden in ("SETAPP", "SAVE", "SYNCM"):
                self.assertNotIn(forbidden, script)
            return "Downloading file...\nO.K.\n"
        with patch.object(updater, "run_command", side_effect=inspect), contextlib.redirect_stdout(io.StringIO()):
            updater.flash_boards("JLinkExe", ["222"], self.root / "firmware with spaces.hex")
        self.assertFalse(self.command_script.parent.exists())

    def test_commander_errors_are_not_success_or_empty_device_list(self):
        for output in ("ERROR: Cannot connect\n", "J-Link>Unknown command. '?' for help.\n"):
            with self.subTest(output=output), patch.object(updater, "run_command", return_value=output):
                with self.assertRaises(updater.UpdateError):
                    updater.scan_boards("JLinkExe")

    def test_scan_lists_devices_without_connecting_to_target(self):
        def inspect(command, **kwargs):
            self.assertNotIn("-USB", command)
            self.assertNotIn("-Device", command)
            self.assertEqual(command[command.index("-AutoConnect") + 1], "0")
            script = Path(command[command.index("-CommandFile") + 1]).read_text(encoding="utf-8")
            self.assertEqual(script, "ShowEmuList USB\nexit\n")
            return "J-Link[0]: Connection: USB, Serial number: 111, ProductName: Qorvo\n"
        output = io.StringIO()
        with patch.object(updater, "run_command", side_effect=inspect), contextlib.redirect_stdout(output):
            self.assertEqual(list(updater.scan_boards("JLinkExe")), ["111"])
        self.assertIn("1. SN=111", output.getvalue())

    def test_nonzero_external_exit_is_not_success(self):
        failed = subprocess.CompletedProcess(["tool"], 1, "build failed\n")
        with patch.object(updater.subprocess, "run", return_value=failed), contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaises(updater.UpdateError):
                updater.run_command(["tool"], capture=True)


if __name__ == "__main__":
    unittest.main()
