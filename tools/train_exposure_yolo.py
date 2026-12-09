"""Exposure/pose fine-tuning using approved labels only; never deploy automatically."""
import argparse
from contextlib import redirect_stderr, redirect_stdout
from datetime import datetime, timezone
import importlib.util
import json
from pathlib import Path
import shutil
import sys

from prepare_incremental_yolo import (
    DEFAULT_RUN as APPROVED, INITIAL, OLD, ROOT, digest, environment, label_rows,
    require_review, split_images, write_json,
)

DEFAULT_RUN = ROOT / 'vision/experiments/fish_body_yolo/runs/yolov8n-960-exposure-20261209'
PROFILES = ('dark', 'bright', 'contrast_cw', 'motion_ccw')


def label_path(image):
    return image.parents[2] / 'labels' / image.parent.name / (image.stem+'.txt')


def transform(image, rows, profile):
    import cv2
    import numpy as np
    result, labels = image.copy(), [list(row) for row in rows]
    if profile in ('dark', 'bright'):
        gamma, gain = (1.45, .70) if profile == 'dark' else (.75, 1.35)
        lut = np.clip(np.rint((np.arange(256)/255.)**gamma*gain*255), 0, 255).astype(np.uint8)
        result = cv2.LUT(result, lut)
    elif profile == 'contrast_cw':
        mean = image.mean(axis=(0, 1), keepdims=True)
        result = np.clip(.55*image+.45*mean, 0, 255).astype(np.uint8)
        result = cv2.rotate(result, cv2.ROTATE_90_CLOCKWISE)
        labels = [[c, 1-y, x, h, w] for c, x, y, w, h in labels]
    elif profile == 'motion_ccw':
        kernel = np.zeros((5, 5), np.float32)
        kernel[2] = .2
        result = cv2.filter2D(result, -1, kernel)
        result = cv2.rotate(result, cv2.ROTATE_90_COUNTERCLOCKWISE)
        labels = [[c, y, 1-x, h, w] for c, x, y, w, h in labels]
    else:
        raise ValueError(profile)
    return result, labels


def self_check():
    import numpy as np
    image = np.full((40, 60, 3), 100, np.uint8)
    rows = [[0, .25, .4, .2, .3]]
    for profile in PROFILES:
        result, labels = transform(image, rows, profile)
        assert labels[0][0] == 0 and np.array_equal(image, np.full_like(image, 100))
        assert result.dtype == np.uint8
    assert transform(image, rows, 'dark')[0].mean() < 100
    assert transform(image, rows, 'bright')[0].mean() > 100
    cw, labels = transform(image, rows, 'contrast_cw')
    assert cw.shape == (60, 40, 3) and labels == [[0, .6, .25, .3, .2]]
    _, restored = transform(cw, labels, 'motion_ccw')
    assert np.allclose(restored, rows)
    assert transform(image, [], 'dark')[1] == []


def verify_sources():
    approval = require_review(APPROVED)
    proof = json.loads((OLD / 'label_approval.json').read_text(encoding='utf-8'))
    if not proof['confirmed_by_user'] or digest(OLD / 'annotations.json') != proof['annotation_sha256']:
        raise ValueError('Original label approval no longer matches')
    for row in json.loads((APPROVED / 'old_data_provenance.json').read_text(encoding='utf-8')):
        image = APPROVED / row['copied']
        if digest(image) != row['image_sha256'] or digest(label_path(image)) != row['label_sha256']:
            raise ValueError(f'Approved historical data changed: {image}')
    for row in json.loads((APPROVED / 'review/candidates.json').read_text(encoding='utf-8')):
        group = 'new_test' if row['role'] == 'test_new' else 'new_train'
        image = APPROVED / 'dataset/images' / group / (row['id']+'.jpg')
        if (digest(image) != row['image_sha256'] or
                digest(label_path(image)) != digest(APPROVED / row['label'])):
            raise ValueError(f'Approved incremental data changed: {image}')
    return approval


def prepare(run):
    import cv2
    import numpy as np
    approval = verify_sources()
    run.mkdir(parents=True, exist_ok=False)
    environment(run)
    shutil.copy2(INITIAL, run / 'initial_best.pt')
    inputs = {name: split_images(APPROVED / 'dataset/splits' / (filename+'.txt'))
              for name, filename in [('train', 'train'), ('val', 'old_val'),
                                     ('old_test', 'old_test'), ('new_test', 'new_test')]}
    seen, provenance, outputs = {}, [], {}
    previews = []
    for split, images in inputs.items():
        entries = []
        for image in images:
            source_label = label_path(image)
            rows = label_rows(source_label)
            image_hash = digest(image)
            if image_hash in seen and seen[image_hash] != split:
                raise ValueError('Identical source pixels cross dataset splits')
            seen[image_hash] = split
            provenance.append(dict(source=str(image), image_sha256=image_hash,
                                   label=str(source_label), label_sha256=digest(source_label), split=split))
            profiles = ['base']
            if split == 'val' or split == 'train' and (
                    image.stem.endswith(('_source', '_negative')) or image.parent.name == 'new_train'):
                profiles += list(PROFILES)
            raw = cv2.imdecode(np.frombuffer(image.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
            if raw is None:
                raise ValueError(f'Cannot decode {image}')
            panels = []
            for profile in profiles:
                group = split + ('_base' if profile == 'base' else '_aug')
                target = run / 'dataset/images' / group / (image.stem+'_'+profile+'.jpg')
                target_label = label_path(target)
                target.parent.mkdir(parents=True, exist_ok=True)
                target_label.parent.mkdir(parents=True, exist_ok=True)
                if profile == 'base':
                    shutil.copy2(image, target)
                    shutil.copy2(source_label, target_label)
                    result, transformed_rows = raw, rows
                else:
                    result, transformed_rows = transform(raw, rows, profile)
                    ok, encoded = cv2.imencode('.jpg', result, [cv2.IMWRITE_JPEG_QUALITY, 95])
                    if not ok:
                        raise RuntimeError('JPEG encoding failed')
                    encoded.tofile(str(target))
                    text = ''.join('0 '+' '.join(f'{v:.8f}' for v in row[1:])+'\n'
                                   for row in transformed_rows)
                    target_label.write_text(text, encoding='utf-8')
                label_rows(target_label)
                entries.append('./../'+target.relative_to(run / 'dataset').as_posix())
                if image.parent.name == 'new_train' and len(previews) < 4:
                    panel = result.copy()
                    height, width = panel.shape[:2]
                    for _, x, y, w, h in transformed_rows:
                        cv2.rectangle(panel, (round((x-w/2)*width), round((y-h/2)*height)),
                                      (round((x+w/2)*width), round((y+h/2)*height)), (0, 220, 255), 2)
                    panel = cv2.resize(panel, (256, 240))
                    cv2.putText(panel, profile, (8, 20), 0, .5, (255, 255, 255), 1)
                    panels.append(panel)
            if panels:
                previews.append(np.hstack(panels))
        outputs[split] = entries
    split_dir = run / 'dataset/splits'
    split_dir.mkdir()
    for split, entries in outputs.items():
        (split_dir / (split+'.txt')).write_text('\n'.join(entries)+'\n', encoding='utf-8')
    config = dict(path=(run / 'dataset').as_posix(), train='splits/train.txt',
                  val='splits/val.txt', test='splits/new_test.txt', names={0: 'fish'})
    write_json(run / 'dataset/dataset.yaml', config)
    write_json(run / 'dataset/old_eval.yaml', dict(config, test='splits/old_test.txt'))
    write_json(run / 'source_provenance.json', provenance)
    frozen = {path.relative_to(run).as_posix(): digest(path)
              for folder in ('images', 'labels', 'splits')
              for path in (run / 'dataset' / folder).rglob('*') if path.is_file()}
    write_json(run / 'dataset_hashes.json', frozen)
    if previews:
        cv2.imencode('.jpg', np.vstack(previews))[1].tofile(str(run / 'augmentation-preview.jpg'))
    latest = ROOT / 'build/records/raw-camera/raw-camera1-20261209-092112-448211.mp4'
    manifest = dict(created_utc=datetime.now(timezone.utc).isoformat(),
                    purpose='Exposure, low contrast, motion blur and rotated-pose strengthening',
                    initial_model=str(INITIAL), initial_model_sha256=digest(INITIAL),
                    approved_source_run=str(APPROVED), approval_sha256=approval['annotation_sha256'],
                    class_names={0: 'fish'}, original_counts={k: len(v) for k, v in inputs.items()},
                    training_view_counts={k: len(v) for k, v in outputs.items()},
                    synthetic_profiles=list(PROFILES), training_started=False, status='prepared',
                    latest_video=dict(path=str(latest), sha256=digest(latest), used_for_gradients=False,
                                      note='71 suggestions have NOT been accepted as human labels'),
                    validation_policy='12 old validation originals plus four fixed synthetic views each; 60 views are not 60 independent scenes.',
                    holdout_policy='Old 13 and new 25 human-reviewed holdouts remain out of gradient training and early stopping.',
                    limitations=['Same-scene small historical holdouts; not a new independent field acceptance.',
                                 'No newly reviewed reflection/edge cases from the latest recording.'])
    write_json(run / 'manifest.yaml', manifest)
    print(json.dumps(manifest, ensure_ascii=False, indent=2), flush=True)


def verify_frozen(run):
    for name, expected in json.loads((run / 'dataset_hashes.json').read_text(encoding='utf-8')).items():
        if digest(run / name) != expected:
            raise ValueError(f'Frozen training data changed: {name}')
    manifest = json.loads((run / 'manifest.yaml').read_text(encoding='utf-8'))
    if digest(run / 'initial_best.pt') != manifest['initial_model_sha256']:
        raise ValueError('Initial checkpoint changed')
    return manifest


def train(run, epochs):
    manifest = verify_frozen(run)
    if (run / 'train').exists():
        raise FileExistsError('Existing training output is never overwritten')
    environment(run)
    import cv2
    import torch
    from ultralytics import YOLO
    cv2.setNumThreads(2)
    if not torch.cuda.is_available():
        raise RuntimeError('CUDA is unavailable; no CPU fallback training was started')
    model = YOLO(str(run / 'initial_best.pt'))
    if model.task != 'detect' or model.names != {0: 'fish'}:
        raise ValueError('Expected the existing single-class fish detector')
    manifest.update(status='training', training_started=True, epochs=epochs,
                    gpu=torch.cuda.get_device_name(0), method='Fine-tune existing PT, not random initialization')
    parameters = dict(patience=10, imgsz=960, batch=8, device=0, workers=0, amp=False, cache=False,
                      pretrained=True, resume=False, optimizer='AdamW', lr0=.0001, lrf=.1,
                      warmup_epochs=3., seed=42, deterministic=True, degrees=20., translate=.1,
                      scale=.2, perspective=0., mosaic=.1, close_mosaic=5, mixup=0.,
                      hsv_h=.01, hsv_s=.3, hsv_v=.2, flipud=.5, fliplr=.5, plots=True, verbose=False)
    parameters.update(manifest.get('training_overrides', {}))
    manifest['effective_training_parameters'] = parameters
    write_json(run / 'manifest.yaml', manifest)
    print(f'Training on {manifest["gpu"]}; epoch metrics: {run / "train/results.csv"}', flush=True)
    with (run / 'train.log').open('x', encoding='utf-8') as log, redirect_stdout(log), redirect_stderr(log):
        model.train(data=str(run / 'dataset/dataset.yaml'), epochs=epochs,
                    project=str(run), name='train', exist_ok=False, **parameters)
    for name in ('best.pt', 'last.pt'):
        model = YOLO(str(run / 'train/weights' / name))
        if model.task != 'detect' or model.names != {0: 'fish'}:
            raise ValueError('Trained checkpoint failed the class contract')
    verify_frozen(run)
    manifest.update(status='trained', best_pt=str(run / 'train/weights/best.pt'),
                    last_pt=str(run / 'train/weights/last.pt'), deployed=False,
                    runtime_model_unchanged=digest(INITIAL) == manifest.get('runtime_model_sha256', manifest['initial_model_sha256']))
    write_json(run / 'manifest.yaml', manifest)
    print('Training completed; best.pt and last.pt loaded successfully. Runtime model was not replaced.', flush=True)


def evaluate(run):
    manifest = verify_frozen(run)
    environment(run)
    import cv2
    import numpy as np
    import torch
    from ultralytics import YOLO
    cv2.setNumThreads(2)
    output = run / 'evaluation'
    output.mkdir(exist_ok=False)
    spec = importlib.util.spec_from_file_location('approved_detection_metrics', APPROVED / 'evaluate_video.py')
    metric = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(metric)
    metric.self_check()
    device = 0 if torch.cuda.is_available() else 'cpu'
    results = {}
    models = manifest.get('evaluation_models', {
        'baseline': str(run / 'initial_best.pt'), 'strengthened': str(run / 'train/weights/best.pt')})
    groups = manifest.get('evaluation_groups', {'new_test': 'dataset.yaml', 'old_test': 'old_eval.yaml'})
    for name, checkpoint in models.items():
        checkpoint = Path(checkpoint)
        model = YOLO(str(checkpoint))
        results[name] = dict(checkpoint_sha256=digest(checkpoint), native={}, fixed_confidence={})
        for group, yaml in groups.items():
            native = model.val(data=str(run / 'dataset' / yaml), split='test', imgsz=960,
                               batch=8, device=device, workers=0, amp=False, plots=False,
                               project=str(output), name=name+'_'+group, verbose=False)
            results[name]['native'][group] = native.results_dict
            images = split_images(run / 'dataset/splits' / (group+'.txt'))
            for profile in ['base'] + list(PROFILES):
                counts = dict(tp=0, fp=0, fn=0)
                for image in images:
                    raw = cv2.imdecode(np.frombuffer(image.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
                    rows = label_rows(label_path(image))
                    if profile != 'base':
                        raw, rows = transform(raw, rows, profile)
                    height, width = raw.shape[:2]
                    truth = [[(x-w/2)*width, (y-h/2)*height, (x+w/2)*width, (y+h/2)*height]
                             for _, x, y, w, h in rows]
                    prediction = model.predict(raw, imgsz=960, conf=.25, iou=.7, device=device, verbose=False)[0]
                    boxes = [box+[score] for box, score in zip(prediction.boxes.xyxy.cpu().tolist(),
                                                              prediction.boxes.conf.cpu().tolist())]
                    for key, value in zip(('tp', 'fp', 'fn'), metric.match(boxes, truth)):
                        counts[key] += value
                counts['precision'] = counts['tp']/max(1, counts['tp']+counts['fp'])
                counts['recall'] = counts['tp']/max(1, counts['tp']+counts['fn'])
                results[name]['fixed_confidence'][group+'_'+profile] = counts
        write_json(output / 'metrics.json', results)
    verify_frozen(run)
    manifest.update(status='evaluated', evaluation=str(output / 'metrics.json'), deployed=False)
    write_json(run / 'manifest.yaml', manifest)
    print(json.dumps(results, ensure_ascii=False, indent=2), flush=True)


def replay(run):
    """Compare raw detections on all latest-video frames, not model-generated truth."""
    manifest = verify_frozen(run)
    environment(run)
    import cv2
    import numpy as np
    import torch
    from ultralytics import YOLO
    cv2.setNumThreads(2)
    previous = ROOT / 'vision/experiments/fish_body_yolo/runs/exposure-20261209-092112/runtime-replay'
    baseline = json.loads((previous / 'summary.json').read_text(encoding='utf-8'))
    rows = json.loads((previous / 'predictions.json').read_text(encoding='utf-8'))
    source = Path(manifest['latest_video']['path'])
    if (digest(source) != manifest['latest_video']['sha256'] or
            baseline['source_sha256'] != manifest['latest_video']['sha256'] or
            baseline['model_sha256'] != manifest.get('replay_baseline_sha256', manifest['initial_model_sha256'])):
        raise ValueError('Cached baseline does not match this video/checkpoint')
    checkpoint = run / 'train/weights/best.pt'
    checkpoint_hash = digest(checkpoint)
    model = YOLO(str(checkpoint))
    device = 0 if torch.cuda.is_available() else 'cpu'
    output = run / 'latest-video'
    output.mkdir(exist_ok=False)
    capture = cv2.VideoCapture(str(source))
    if not capture.isOpened():
        raise RuntimeError(source)
    width, height = (int(capture.get(key)) for key in (cv2.CAP_PROP_FRAME_WIDTH, cv2.CAP_PROP_FRAME_HEIGHT))
    fps = capture.get(cv2.CAP_PROP_FPS)
    writer = cv2.VideoWriter(str(output / 'comparison.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), fps, (2*width, height))
    if not writer.isOpened():
        capture.release()
        raise RuntimeError('Comparison video encoder did not open')
    predictions, samples = [], []
    next_sample_time = 0.
    try:
        for row in rows:
            ok, frame = capture.read()
            if not ok:
                raise RuntimeError(f'Cannot decode frame {row["frame"]}')
            result = model.predict(frame, imgsz=960, conf=.25, iou=.7, device=device, verbose=False)[0]
            boxes = [box+[score] for box, score in zip(result.boxes.xyxy.cpu().tolist(),
                                                      result.boxes.conf.cpu().tolist())]
            predictions.append(dict(frame=row['frame'], receipt_s=row['receipt_s'], boxes=boxes))
            panels = []
            old_boxes = [box+[score] for box, score in zip(row['raw_boxes'], row['raw_scores'])]
            for name, detected, color in [('baseline', old_boxes, (0, 160, 255)),
                                          ('exposure-strengthened', boxes, (0, 255, 0))]:
                panel = frame.copy()
                for a, b, c, d, score in detected:
                    cv2.rectangle(panel, (round(a), round(b)), (round(c), round(d)), color, 2)
                    cv2.putText(panel, f'{score:.2f}', (round(a), max(40, round(b)-4)), 0, .45, color, 1)
                cv2.rectangle(panel, (0, 0), (width, 30), (0, 0, 0), -1)
                cv2.putText(panel, f'{name} | receipt {row["receipt_s"]:.2f}s | boxes {len(detected)}',
                            (6, 21), 0, .45, color, 1)
                panels.append(panel)
            combined = np.hstack(panels)
            writer.write(combined)
            if (len(samples) < 12 and not old_boxes and boxes and row['receipt_s'] >= next_sample_time):
                name = f'comparison_f{row["frame"]:06d}.jpg'
                cv2.imencode('.jpg', combined)[1].tofile(str(output / name))
                samples.append(name)
                next_sample_time = row['receipt_s'] + 8.
            if (row['frame']+1) % 500 == 0:
                print(f'Latest-video comparison {row["frame"]+1}/{len(rows)}', flush=True)
    finally:
        capture.release()
        writer.release()
    check = cv2.VideoCapture(str(output / 'comparison.mp4'))
    try:
        assert check.isOpened() and int(check.get(cv2.CAP_PROP_FRAME_COUNT)) == len(rows)
        check.set(cv2.CAP_PROP_POS_FRAMES, len(rows)-1)
        ok, last = check.read()
        assert ok and last.shape[:2] == (height, width*2)
    finally:
        check.release()
    no_box_spans, start = [], None
    for row in predictions:
        if not row['boxes'] and start is None:
            start = row['receipt_s']
        elif row['boxes'] and start is not None:
            no_box_spans.append(row['receipt_s'] - start)
            start = None
    if start is not None:
        no_box_spans.append(predictions[-1]['receipt_s'] - start)
    summary = dict(
        frames=len(rows), baseline_no_box_frames=sum(not row['raw_detected'] for row in rows),
        strengthened_no_box_frames=sum(not row['boxes'] for row in predictions),
        baseline_multiple_box_frames=sum(row['raw_count'] > 1 for row in rows),
        strengthened_multiple_box_frames=sum(len(row['boxes']) > 1 for row in predictions),
        recovered_empty_baseline_frames=sum(not old['raw_detected'] and bool(new['boxes'])
                                            for old, new in zip(rows, predictions)),
        newly_empty_frames=sum(old['raw_detected'] and not new['boxes']
                               for old, new in zip(rows, predictions)),
        strengthened_longest_no_box_s=max(no_box_spans, default=0.),
        baseline_longest_no_box_s=baseline['longest_raw_no_box_s'],
        model_sha256=checkpoint_hash, source_sha256=manifest['latest_video']['sha256'],
        video_verified=True, deployed=False, snapshots=samples,
        limitation=manifest.get('replay_note', 'Latest video has no human bounding-box labels. Coverage is NOT precision/recall/accuracy. Neither side uses tracking fill. Playback FPS differs from receipt time; overlays use CSV receipt timestamps.'))
    assert digest(source) == summary['source_sha256'] and digest(checkpoint) == checkpoint_hash
    write_json(output / 'predictions.json', predictions)
    write_json(output / 'summary.json', summary)
    body = '<!doctype html><meta charset="utf-8"><title>强化训练录像对比</title>'
    body += '<style>body{max-width:1300px;margin:24px auto;font:16px sans-serif}img,video{width:100%}</style>'
    body += '<h1>左：原模型；右：曝光／姿态强化模型</h1><p>新增框需要人工确认；无框统计不是准确率，运行模型尚未替换。</p>'
    body += '<video src="comparison.mp4" controls></video>'
    body += ''.join(f'<h2>{name}</h2><img src="{name}">' for name in samples)
    (output / 'index.html').write_text(body, encoding='utf-8')
    print(json.dumps(summary, ensure_ascii=False, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('prepare', 'train', 'evaluate', 'replay', 'self-check'))
    parser.add_argument('--run', type=Path, default=DEFAULT_RUN)
    parser.add_argument('--epochs', type=int, default=40)
    args = parser.parse_args()
    if args.epochs < 1:
        parser.error('epochs must be positive')
    if args.action == 'self-check':
        self_check()
        print('Exposure/rotation/label self-check passed')
    elif args.action == 'prepare':
        self_check()
        prepare(args.run.resolve())
    elif args.action == 'train':
        train(args.run.resolve(), args.epochs)
    elif args.action == 'replay':
        replay(args.run.resolve())
    else:
        evaluate(args.run.resolve())


if __name__ == '__main__':
    main()
