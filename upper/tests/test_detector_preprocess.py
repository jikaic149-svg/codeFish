"""Image-only checks: no model, camera or hardware."""
from pathlib import Path
import sys
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'vision/src'))
from detector_preprocess import ImagePreprocessor, MODES


class DetectorPreprocessTests(unittest.TestCase):
    def test_every_mode_preserves_geometry_type_and_original_pixels(self):
        rng = np.random.default_rng(42)
        image = rng.integers(0, 256, (80, 100, 3), np.uint8)
        before = image.copy()
        calibration = dict(frame_width=100, frame_height=80,
                           points_tl_tr_br_bl=[[20, 20], [80, 20], [80, 60], [20, 60]])
        for mode in MODES:
            with self.subTest(mode=mode):
                result = ImagePreprocessor(mode, calibration).apply(image)
                self.assertEqual(result.shape, image.shape)
                self.assertEqual(result.dtype, np.uint8)
                np.testing.assert_array_equal(image, before)
        self.assertIs(ImagePreprocessor().apply(image), image)

    def test_pool_margin_and_mismatched_camera_are_explicit(self):
        calibration = dict(frame_width=100, frame_height=80,
                           points_tl_tr_br_bl=[[20, 20], [80, 20], [80, 60], [20, 60]])
        processor = ImagePreprocessor('pool_none', calibration)
        image = np.zeros((80, 100, 3), np.uint8)
        image[15:65, 15:85] = (50, 100, 150)
        result = processor.apply(image)
        np.testing.assert_array_equal(result[15:65, 15:85], image[15:65, 15:85])
        with self.assertRaisesRegex(ValueError, 'size changed'):
            processor.apply(np.zeros((160, 200, 3), np.uint8))
        with self.assertRaises(ValueError):
            ImagePreprocessor('unknown')
        with self.assertRaises(ValueError):
            ImagePreprocessor('pool_none')


if __name__ == '__main__':
    unittest.main()
