"""Offline startup/path regression: no camera, device scanning or motion."""
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
from urllib.parse import urlsplit

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'upper/src'), str(ROOT / 'upper')]
import launch
import tooling
import vision_service
import probe_upgrade
import motion_model


class StartupPathTests(unittest.TestCase):
    @unittest.skipUnless(os.name == 'nt', 'Windows batch entry points')
    def test_batch_entries_from_unrelated_cwd_after_relocation(self):
        with tempfile.TemporaryDirectory(prefix='robotfish-path-') as folder:
            base = Path(folder)
            upper = base / '中文 project' / 'upper'
            upper.mkdir(parents=True)
            for name in ('start.cmd', 'stop.cmd'):
                shutil.copy2(ROOT / 'upper' / name, upper / name)
            (upper / 'launch.py').touch()
            cwd = base / 'unrelated cwd'
            cwd.mkdir()
            bindir = base / 'bin'
            bindir.mkdir()
            report = base / 'args.json'
            (bindir / 'capture.py').write_text(
                "import json,os,sys\nfrom pathlib import Path\n"
                "Path(os.environ['TEST_ARGS']).write_text(json.dumps(sys.argv[1:]),encoding='utf-8')\n",
                encoding='utf-8')
            env = dict(os.environ, TEST_ARGS=str(report), PYTHONIOENCODING='utf-8',
                       PATH=str(bindir) + os.pathsep + str(Path(os.environ['SystemRoot']) / 'System32'))
            for interpreter in ('py', 'python'):
                stub = bindir / (interpreter + '.cmd')
                stub.write_text(
                    f'@echo off\n"{sys.executable}" -B "%~dp0capture.py" %*\n',
                    encoding='utf-8')
                for name, extra in (('start.cmd', []), ('stop.cmd', ['--stop'])):
                    result = subprocess.run(
                        [os.environ['COMSPEC'], '/d', '/c', str(upper / name), '--no-browser'],
                        cwd=cwd, env=env, capture_output=True, timeout=10)
                    self.assertEqual(result.returncode, 0, result.stderr)
                    args = json.loads(report.read_text(encoding='utf-8'))
                    expected = (['-3'] if interpreter == 'py' else [])
                    self.assertEqual(args, expected + ['-B', '-X', 'utf8',
                                     str(upper / 'launch.py'), *extra, '--no-browser'])
                stub.unlink()

    def test_backend_import_and_configuration_ignore_cwd(self):
        script = (
            "import json,sys; sys.path.insert(0,sys.argv[1]); import server,tooling; "
            "print(json.dumps({'root':str(server.ROOT),'workspace':str(tooling.WORKSPACE),"
            "'model':server.VISION.configuration()['default_model']}))"
        )
        env = dict(os.environ, ROBOFISH_WORKSPACE='.')
        with tempfile.TemporaryDirectory() as cwd:
            result = subprocess.run(
                [sys.executable, '-B', '-X', 'utf8', '-c', script, str(ROOT / 'upper/src')],
                cwd=cwd, env=env, capture_output=True, text=True, encoding='utf-8', timeout=15)
        self.assertEqual(result.returncode, 0, result.stderr)
        data = json.loads(result.stdout)
        self.assertEqual(Path(data['root']), ROOT / 'upper')
        self.assertEqual(Path(data['workspace']), ROOT)
        self.assertTrue((ROOT / data['model']).is_file())

    def test_static_resources_and_launcher_targets_exist(self):
        for name in ('src/server.py', 'launch.py', 'start.cmd', 'stop.cmd'):
            self.assertTrue((ROOT / 'upper' / name).is_file(), name)
        for name in ('index.html', 'dynamics.html'):
            source = (ROOT / 'upper/web' / name).read_text(encoding='utf-8')
            for asset in re.findall(r'(?:src|href)=["\']([^"\']+)', source):
                if asset.startswith(('http:', 'https:', '#', 'data:')):
                    continue
                path = urlsplit(asset).path.lstrip('/') or 'index.html'
                if path.startswith('api/'):
                    continue  # Download links are HTTP handlers, not static files.
                self.assertTrue((ROOT / 'upper/web' / path).is_file(), asset)

    def test_desktop_vision_paths_without_opening_camera(self):
        script = (
            "import json,os,sys; sys.path.insert(0,sys.argv[1]); before=os.getcwd(); "
            "import vision_app as app; "
            "print(json.dumps({'cwd_unchanged':os.getcwd()==before,"
            "'pool':app.POOL_CALIBRATION_PATH,'record':app.RECORD_DIR,'model':app.MODEL_PATH}))"
        )
        env = dict(os.environ)
        for name in ('ROBOFISH_VISION_CONFIG', 'ROBOFISH_VISION_OUTPUT', 'PYTHONHOME', 'PYTHONPATH'):
            env.pop(name, None)
        with tempfile.TemporaryDirectory() as cwd:
            for config, output in ((None, None), ('vision/configs', 'build/records/vision')):
                if config is not None:
                    env.update(ROBOFISH_VISION_CONFIG=config, ROBOFISH_VISION_OUTPUT=output)
                result = subprocess.run(
                    [str(vision_service.vision_python()), '-B', '-X', 'utf8', '-c', script,
                     str(ROOT / 'vision/src')],
                    cwd=cwd, env=env, capture_output=True, text=True, encoding='utf-8', timeout=20)
                self.assertEqual(result.returncode, 0, result.stderr)
                data = json.loads(result.stdout)
                self.assertTrue(data['cwd_unchanged'])
                self.assertEqual(Path(data['pool']), ROOT / 'vision/configs/pool_calibration.local.json')
                self.assertEqual(Path(data['record']), ROOT / 'build/records/vision')
                self.assertTrue(Path(data['model']).is_file())

    def test_relative_tool_and_sample_paths_use_workspace(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / 'samples').mkdir()
            (root / 'samples/example.mp4').touch()
            (root / 'runtime').mkdir()
            (root / 'runtime/python.exe').touch()
            with patch.object(tooling, 'WORKSPACE', root), \
                    patch.dict(os.environ, {'ROBOFISH_VISION_PYTHON': 'runtime/python.exe',
                                            'ROBOFISH_VISION_SAMPLES': 'samples'}):
                self.assertEqual(vision_service.vision_python(), root / 'runtime/python.exe')
                self.assertEqual(vision_service.sample_video(), root / 'samples/example.mp4')
            with patch.object(vision_service, 'WORKSPACE', root / 'project'), \
                    patch.dict(os.environ, {}, clear=True):
                (root / 'videos').mkdir()
                sample = root / 'videos/屏幕录制 2026-10-18 115851.mp4'
                sample.touch()
                self.assertEqual(vision_service.sample_video(), sample)
                sample.unlink()
                with self.assertRaisesRegex(RuntimeError, 'ROBOFISH_VISION_SAMPLES'):
                    vision_service.sample_video()

    def test_spawn_uses_absolute_script_and_owned_cwd(self):
        with tempfile.TemporaryDirectory() as folder, \
                patch.object(launch, 'LOG', Path(folder) / 'server.log'), \
                patch.object(launch.subprocess, 'Popen') as spawn:
            launch.spawn()
        self.assertEqual(spawn.call_args.args[0],
                         [sys.executable, str(ROOT / 'upper/src/server.py')])
        self.assertEqual(spawn.call_args.kwargs['cwd'], ROOT / 'upper')

    def test_absent_legacy_components_fail_before_spawning(self):
        with patch.object(probe_upgrade, 'PYTHON', sys.executable), \
                patch.object(probe_upgrade.subprocess, 'run') as run:
            with self.assertRaisesRegex(ValueError, 'ROBOFISH_FLASH_HOME'):
                probe_upgrade.command(ROOT / 'missing-legacy-tool.py')
            run.assert_not_called()
        with patch.object(motion_model, '_loaded_function', None), \
                patch.object(motion_model, '_needs_rebuild', return_value=True), \
                patch.object(motion_model.subprocess, 'run') as run:
            with self.assertRaisesRegex(RuntimeError, '旧 STM32'):
                motion_model.allocator()
            run.assert_not_called()

    def test_portable_templates_reject_source_layout_before_initializing(self):
        with tempfile.TemporaryDirectory() as cwd:
            for name, action in (('portable.py', 'start'), ('portable_training.py', 'smoke')):
                result = subprocess.run(
                    [sys.executable, '-B', '-X', 'utf8', str(ROOT / 'tools' / name), action],
                    cwd=cwd, capture_output=True, text=True, encoding='utf-8', timeout=10)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn('便携包', result.stdout + result.stderr)


if __name__ == '__main__':
    unittest.main()
