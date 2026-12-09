"""Round-trip user annotation without opening the GUI or promoting unchecked suggestions."""
from contextlib import redirect_stdout
import hashlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
import label_incremental_yolo as labeling
import prepare_incremental_yolo as incremental


class IncrementalLabelingTests(unittest.TestCase):
    def test_native_rectangle_round_trip_including_four_corner_order(self):
        data = labeling.native_label('a.jpg', 640, 480, [[0, .5, .5, .2, .4]],
                                     dict(id='a', role='train1', time_s=0.))
        self.assertFalse(data['flags'][labeling.REVIEW_FLAG])
        self.assertEqual(labeling.to_yolo(data), '0 0.50000000 0.50000000 0.20000000 0.40000000\n')
        data['shapes'][0]['points'].reverse()
        self.assertEqual(labeling.to_yolo(data), '0 0.50000000 0.50000000 0.20000000 0.40000000\n')
        data['shapes'] = []
        self.assertEqual(labeling.to_yolo(data), '')

    def test_invalid_shape_class_and_bounds_are_rejected(self):
        for key, value in (('label', 'reflection'), ('shape_type', 'polygon'),
                           ('points', [[0, 0], [700, 480]])):
            data = labeling.native_label('a.jpg', 640, 480, [[0, .5, .5, .2, .4]],
                                         dict(id='a', role='train1', time_s=0.))
            data['shapes'][0][key] = value
            with self.assertRaises(ValueError):
                labeling.to_yolo(data)

    def test_subpixel_rounding_at_image_edge_is_clipped_without_editing_native_data(self):
        data = labeling.native_label('a.jpg', 640, 480, [[0, .5, .5, .2, .4]],
                                     dict(id='a', role='train1', time_s=0.))
        points = [[586.4169312, 163.9665672], [640.0000032, 282.4935]]
        data['shapes'][0]['points'] = points
        values = [float(value) for value in labeling.to_yolo(data).split()]
        self.assertLessEqual(values[1]+values[3]/2, 1.+1e-8)
        self.assertEqual(data['shapes'][0]['points'], points)
        data['shapes'][0]['points'] = [[639., 10.], [640.1, 30.]]
        with self.assertRaises(ValueError):
            labeling.to_yolo(data)

    def test_only_explicit_review_imports_labels_and_all_reviewed_can_approve(self):
        with tempfile.TemporaryDirectory() as folder, redirect_stdout(io.StringIO()):
            run = Path(folder)
            image = run / 'review/pending/images/train1/a.jpg'
            image.parent.mkdir(parents=True)
            image.write_bytes(b'immutable source image')
            label = run / 'review/pending/labels/train1/a.txt'
            label.parent.mkdir(parents=True)
            label.write_text('0 .1 .1 .1 .1\n', encoding='utf-8')
            record = dict(id='a', role='train1', image=str(image.relative_to(run)),
                          label=str(label.relative_to(run)),
                          image_sha256=hashlib.sha256(image.read_bytes()).hexdigest(), time_s=0.)
            incremental.write_json(run / 'review/candidates.json', [record])
            target = labeling.workspace_image(run, record)
            target.parent.mkdir(parents=True)
            target.write_bytes(image.read_bytes())
            data = labeling.native_label('a.jpg', 640, 480, [[0, .5, .5, .2, .4]], record)
            incremental.write_json(target.with_suffix('.json'), data)
            self.assertEqual(labeling.import_review(run)['reviewed'], 0)
            self.assertEqual(label.read_text(encoding='utf-8'), '0 .1 .1 .1 .1\n')
            with self.assertRaisesRegex(ValueError, '未勾选'):
                labeling.import_review(run, approve=True)
            self.assertFalse((run / 'review/approval.json').exists())
            data['flags'][labeling.REVIEW_FLAG] = True
            incremental.write_json(target.with_suffix('.json'), data)
            self.assertEqual(labeling.import_review(run, approve=True)['reviewed'], 1)
            self.assertTrue(incremental.require_review(run)['confirmed_by_user'])
            self.assertEqual(label.read_text(encoding='utf-8'), '0 0.50000000 0.50000000 0.20000000 0.40000000\n')
            data['source_role'] = 'test_new'
            incremental.write_json(target.with_suffix('.json'), data)
            with self.assertRaisesRegex(RuntimeError, '标注器内'):
                incremental.require_review(run)
            with self.assertRaisesRegex(ValueError, '身份'):
                labeling.collect_reviewed(run)

    def test_explicit_training_batch_confirmation_never_confirms_holdout_and_expires_on_edit(self):
        with tempfile.TemporaryDirectory() as folder:
            run = Path(folder)
            records = []
            for role, name in (('train1', 'a'), ('test_new', 'b')):
                source = run / f'review/pending/images/{role}/{name}.jpg'
                source.parent.mkdir(parents=True)
                source.write_bytes(b'source image')
                row = dict(id=name, role=role, time_s=0., image=str(source.relative_to(run)),
                           image_sha256=hashlib.sha256(source.read_bytes()).hexdigest())
                image = labeling.workspace_image(run, row)
                image.parent.mkdir(parents=True, exist_ok=True)
                image.write_bytes(source.read_bytes())
                incremental.write_json(image.with_suffix('.json'),
                                       labeling.native_label(image.name, 640, 480, [[0, .5, .5, .2, .2]], row))
                records.append(row)
            incremental.write_json(run / 'review/candidates.json', records)
            labeling.confirm_batch(run, 'train', '用户明确表示训练图片标好了')
            _, reviewed, pending = labeling.collect_reviewed(run)
            self.assertEqual([row['id'] for row, _ in reviewed], ['a'])
            self.assertEqual(pending, ['b'])
            path = labeling.workspace_image(run, records[0]).with_suffix('.json')
            data = json.loads(path.read_text(encoding='utf-8'))
            self.assertFalse(data['flags'][labeling.REVIEW_FLAG])
            data['description'] = 'changed after confirmation'
            incremental.write_json(path, data)
            self.assertEqual(len(labeling.collect_reviewed(run)[1]), 0)


if __name__ == '__main__':
    unittest.main()
