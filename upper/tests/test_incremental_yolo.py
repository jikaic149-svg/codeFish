"""Dataset/review gates only; do not load a model or run training."""
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
import prepare_incremental_yolo as incremental


class IncrementalYoloTests(unittest.TestCase):
    def test_deployment_preserves_previous_delivery_and_checks_audited_weights(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            active = root / 'vision/models/fish_body_yolo/best.pt'
            active.parent.mkdir(parents=True)
            active.write_bytes(b'old-model')
            (active.parent / 'selection.json').write_text('{"old":true}', encoding='utf-8')
            run = root / 'run'
            weights = run / 'train/weights'
            weights.mkdir(parents=True)
            (weights / 'best.pt').write_bytes(b'new-best')
            (weights / 'last.pt').write_bytes(b'new-last')
            incremental.write_json(run / 'manifest.yaml', {})
            incremental.write_json(run / 'audit.json', dict(candidate_sha256=incremental.digest(weights / 'best.pt')))
            incremental.write_json(run / 'evaluation.json', dict(incremental=dict(new_holdout={})))
            fake_model = SimpleNamespace(YOLO=lambda _: SimpleNamespace(task='detect', names={0: 'fish'}))
            with patch.object(incremental, 'ROOT', root), patch.object(incremental, 'INITIAL', active), \
                    patch.object(incremental, 'require_review'), patch.object(incremental, 'environment'), \
                    patch.dict(sys.modules, {'ultralytics': fake_model}):
                incremental.deploy(run)
                self.assertEqual(active.read_bytes(), b'new-best')
                selected = json.loads((active.parent / 'selection.json').read_text(encoding='utf-8'))
                backup = root / selected['backup']
                self.assertEqual((backup / 'best.pt').read_bytes(), b'old-model')
                self.assertEqual((backup / 'selection.json').read_text(encoding='utf-8'), '{"old":true}')
                self.assertTrue(json.loads((run / 'manifest.yaml').read_text(encoding='utf-8'))['deployed'])
                (weights / 'best.pt').write_bytes(b'changed-after-audit')
                with self.assertRaisesRegex(RuntimeError, '审计不一致'):
                    incremental.deploy(run)
                self.assertEqual(active.read_bytes(), b'new-best')

    def test_labels_accept_reviewed_fish_and_empty_background_but_reject_invalid_boxes(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'label.txt'
            for valid in ('', '0 0.5 0.5 0.2 0.3\n'):
                path.write_text(valid, encoding='utf-8')
                incremental.label_rows(path)
            for invalid in ('1 .5 .5 .2 .3', '0 nan .5 .2 .3', '0 0 0 .5 .5', '0 .5 .5 0 .1'):
                path.write_text(invalid, encoding='utf-8')
                with self.assertRaises(ValueError):
                    incremental.label_rows(path)

    def test_old_relative_split_paths_are_resolved_from_split_file(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'splits/train.txt'
            path.parent.mkdir()
            path.write_text('./../images/fish.jpg\n', encoding='utf-8')
            self.assertEqual(incremental.split_images(path), [(Path(folder) / 'images/fish.jpg').resolve()])

    def test_training_review_gate_requires_explicit_approval_of_current_label_hash(self):
        with tempfile.TemporaryDirectory() as folder:
            run = Path(folder)
            labels = run / 'review/pending/labels/train1'
            labels.mkdir(parents=True)
            label = labels / 'a.txt'
            label.write_text('0 .5 .5 .2 .2\n', encoding='utf-8')
            with self.assertRaisesRegex(RuntimeError, '尚未启动'):
                incremental.train(run, 1)
            approval = run / 'review/approval.json'
            approval.write_text(json.dumps(dict(confirmed_by_user=True,
                                               annotation_sha256=incremental.annotation_digest(run))), encoding='utf-8')
            self.assertTrue(incremental.require_review(run)['confirmed_by_user'])
            (run / 'train').mkdir()
            with self.assertRaisesRegex(FileExistsError, '保留已有训练结果'):
                incremental.train(run, 1)
            label.write_text('0 .5 .5 .3 .3\n', encoding='utf-8')
            with self.assertRaisesRegex(RuntimeError, '内容已变化'):
                incremental.require_review(run)


if __name__ == '__main__':
    unittest.main()
