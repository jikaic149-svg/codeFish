"""Geometry-preserving detector-only preprocessing; original frames stay unchanged."""
import cv2
import numpy as np

MODES = ('none', 'clahe15', 'clahe20', 'gamma085', 'gamma115', 'log',
         'blur3', 'bilateral', 'unsharp', 'pool_none', 'pool_clahe15', 'pool_gamma085')


class ImagePreprocessor:
    def __init__(self, mode='none', calibration=None):
        if mode not in MODES:
            raise ValueError(f'Unknown detector preprocessing: {mode}')
        self.mode = mode
        self.pool = mode.startswith('pool_')
        self.color = mode[5:] if self.pool else mode
        self.mask = None
        self.shape = None
        if self.pool:
            if calibration is None:
                raise ValueError('Pool masking needs an explicit camera calibration')
            width, height = calibration['frame_width'], calibration['frame_height']
            points = np.asarray(calibration['points_tl_tr_br_bl'], dtype=np.float32)
            if (type(width) is not int or type(height) is not int or min(width, height) < 2
                    or points.shape != (4, 2) or not np.isfinite(points).all()
                    or not cv2.isContourConvex(points)):
                raise ValueError('Invalid pool masking calibration')
            self.shape = (height, width)
            mask = np.zeros(self.shape, np.uint8)
            cv2.fillConvexPoly(mask, np.rint(points).astype(np.int32), 255)
            # Keep a 15px margin for fins/tails and non-planar projection near edges.
            mask = cv2.dilate(mask, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (31, 31)))
            if not np.any(mask):
                raise ValueError('Empty pool mask')
            self.mask = mask > 0
        self.clahe = cv2.createCLAHE(clipLimit=1.5 if self.color == 'clahe15' else 2., tileGridSize=(8, 8))
        values = np.arange(256, dtype=np.float32)/255
        if self.color in ('gamma085', 'gamma115'):
            values = values**(.85 if self.color == 'gamma085' else 1.15)
        elif self.color == 'log':
            values = np.log1p(3*values)/np.log(4)
        self.lut = np.clip(np.rint(values*255), 0, 255).astype(np.uint8)

    def apply(self, frame):
        if frame.dtype != np.uint8 or frame.ndim != 3 or frame.shape[2] != 3:
            raise ValueError('Detector preprocessing requires uint8 BGR input')
        result = frame
        if self.pool:
            if frame.shape[:2] != self.shape:
                raise ValueError('Pool mask camera size changed; re-calibrate instead of reusing this profile')
            result = frame.copy()
            result[~self.mask] = np.median(frame[self.mask], axis=0).astype(np.uint8)
        if self.color.startswith('clahe'):
            lab = cv2.cvtColor(result, cv2.COLOR_BGR2LAB)
            lab[:, :, 0] = self.clahe.apply(lab[:, :, 0])
            return cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)
        if self.color in ('gamma085', 'gamma115', 'log'):
            return cv2.LUT(result, self.lut)
        if self.color == 'blur3':
            return cv2.GaussianBlur(result, (3, 3), .65)
        if self.color == 'bilateral':
            return cv2.bilateralFilter(result, 5, 25, 25)
        if self.color == 'unsharp':
            return cv2.addWeighted(result, 1.3, cv2.GaussianBlur(result, (0, 0), 1.), -.3, 0)
        return result
