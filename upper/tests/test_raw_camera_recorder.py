"""Synthetic frames and a fake camera only: never enumerate/open real hardware."""
from contextlib import redirect_stderr, redirect_stdout
import csv
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools'))
import record_camera as recorder


class RawCameraRecorderTests(unittest.TestCase):
    def test_raw_frames_timestamps_unicode_path_and_two_distinct_clips(self):
        with tempfile.TemporaryDirectory() as folder, redirect_stdout(io.StringIO()):
            output = Path(folder) / '中文 raw camera'
            clip = recorder.RawRecording(output, 2, 20., (96, 64), 120.)
            originals = [np.full((64, 96, 3), value, np.uint8) for value in (30, 70, 110, 150, 190, 230)]
            for i, frame in enumerate(originals):
                clip.write(frame, 100.+i*.05)
            clip.close()
            metadata = json.loads(clip.path.with_suffix('.json').read_text(encoding='utf-8'))
            self.assertEqual(metadata['frames'], len(originals))
            self.assertEqual(metadata['generated_duplicate_frames'], 0)
            self.assertFalse(metadata['overlays'])
            self.assertTrue(metadata['video_verified'])
            self.assertAlmostEqual(metadata['actual_receipt_fps'], 20.)
            with clip.path.with_suffix('.csv').open(encoding='utf-8', newline='') as handle:
                rows = list(csv.DictReader(handle))
            self.assertEqual(len(rows), len(originals))
            self.assertAlmostEqual(float(rows[-1]['elapsed_s']), .25)
            capture = cv2.VideoCapture(str(clip.path))
            try:
                for original in originals:
                    ok, image = capture.read()
                    self.assertTrue(ok)
                    self.assertLess(np.abs(image.astype(float)-original).mean(), 5.)
                self.assertFalse(capture.read()[0])
            finally:
                capture.release()
            other = recorder.RawRecording(output, 2, 20., (96, 64), 120.)
            other.write(originals[0], 200.)
            other.close()
            self.assertNotEqual(other.path, clip.path)
            self.assertTrue(clip.path.is_file())

    def test_preview_text_never_modifies_source_frame(self):
        original = np.zeros((80, 360, 3), np.uint8)
        before = original.copy()
        image = recorder.preview_image(original, 1, 30., None)
        np.testing.assert_array_equal(original, before)
        self.assertTrue(np.any(image != before))

    def test_invalid_arguments_do_not_open_camera(self):
        with patch.object(recorder.cv2, 'VideoCapture') as capture, redirect_stderr(io.StringIO()):
            for args in (['--camera', '-1'], ['--camera', '1', '--width', '640'],
                         ['--camera', '0', '--fps', 'nan']):
                with self.assertRaises(SystemExit) as error:
                    recorder.main(args)
                self.assertEqual(error.exception.code, 2)
            capture.assert_not_called()

    def test_encoder_failure_releases_writer_without_creating_csv(self):
        with tempfile.TemporaryDirectory() as folder, \
                patch.object(recorder.cv2, 'VideoWriter') as factory:
            writer = factory.return_value
            writer.isOpened.return_value = False
            with self.assertRaisesRegex(RuntimeError, '编码器'):
                recorder.RawRecording(Path(folder), 0, 30., (96, 64), 30.)
            writer.release.assert_called_once()
            self.assertFalse(list(Path(folder).glob('*.csv')))

    def test_camera_selection_record_stop_and_error_cleanup(self):
        real_capture = cv2.VideoCapture
        for disconnect, fps, interactive in ((False, 30, False), (True, 30, False), (False, 240, True)):
            with self.subTest(disconnect=disconnect, fps=fps, interactive=interactive), tempfile.TemporaryDirectory() as folder, \
                    redirect_stdout(io.StringIO()):
                source = np.full((80, 96, 3), 100, np.uint8)
                keys = [-1]*(fps+2) + [ord('r'), -1, ord('r'), ord('q')]
                reads = [(True, source)]*len(keys)
                if disconnect:
                    reads[-2] = (False, None)
                with patch.object(recorder.cv2, 'VideoCapture') as factory, \
                        patch.object(recorder.cv2, 'namedWindow'), \
                        patch.object(recorder.cv2, 'imshow'), \
                        patch.object(recorder.cv2, 'destroyAllWindows') as destroy, \
                        patch.object(recorder.cv2, 'getWindowProperty', return_value=1), \
                        patch.object(recorder.cv2, 'waitKey', return_value=-1), \
                        patch.object(recorder.tk, 'Tk') as window, \
                        patch.object(recorder.tk, 'StringVar') as status, \
                        patch.object(recorder.tk, 'Label'), \
                        patch.object(recorder.tk, 'Button') as buttons, \
                        patch.object(recorder.messagebox, 'showerror') as show_error, \
                        patch.object(recorder.messagebox, 'showinfo'), \
                        patch('builtins.input', return_value='3') as prompt, \
                        patch.object(recorder.time, 'monotonic', side_effect=[i/fps for i in range(len(keys))]):
                    camera = factory.return_value
                    camera.isOpened.return_value = True
                    camera.get.return_value = 120.
                    camera.read.side_effect = reads
                    factory.side_effect = lambda target, *args: camera if isinstance(target, int) else real_capture(target, *args)
                    def click_buttons():
                        key = keys[window.return_value.update.call_count-1]
                        if key == ord('r'):
                            buttons.call_args_list[0].kwargs['command']()
                        elif key == ord('q'):
                            buttons.call_args_list[1].kwargs['command']()
                    window.return_value.update.side_effect = click_buttons
                    args = ['--output', folder] + ([] if interactive else ['--camera', '3'])
                    if disconnect:
                        with self.assertRaisesRegex(RuntimeError, '读取失败'):
                            recorder.main(args)
                    else:
                        self.assertEqual(recorder.main(args), 0)
                    self.assertEqual(factory.call_args_list[0].args[0], 3)
                    self.assertEqual(prompt.call_count, int(interactive))
                    camera.release.assert_called_once()
                    destroy.assert_called_once()
                    window.return_value.destroy.assert_called_once()
                    self.assertEqual(show_error.call_count, int(disconnect))
                    messages = [call.args[0] for call in status.return_value.set.call_args_list]
                    self.assertTrue(any('录制中' in text for text in messages))
                    if not disconnect:
                        self.assertTrue(any('保存成功' in text for text in messages))
                        self.assertEqual(buttons.return_value.configure.call_args.kwargs['text'], '● 开始新录像')
                np.testing.assert_array_equal(source, np.full_like(source, 100))
                files = list(Path(folder).glob('*.json'))
                self.assertEqual(len(files), 1)
                metadata = json.loads(files[0].read_text(encoding='utf-8'))
                self.assertTrue(metadata['video_verified'])
                self.assertEqual(metadata['frames'], 1 if disconnect else 2)
                self.assertEqual(metadata['stop_reason'], 'interrupted' if disconnect else 'stopped')
                self.assertAlmostEqual(metadata['encoder_fps'], fps)


if __name__ == '__main__':
    unittest.main()
