"""Select image/NMS settings on training+old validation, then evaluate one frozen choice on holdouts."""
import argparse
import csv
import importlib.util
import json
from pathlib import Path
import shutil
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'vision/src'), str(ROOT / 'tools')]
from prepare_incremental_yolo import DEFAULT_RUN, digest, environment, label_rows, require_review, split_images, write_json


def compare_video(run, output, selection, model, device, calibration, metrics_module):
    import cv2
    import numpy as np
    from detector_preprocess import ImagePreprocessor
    folder = output / 'video'
    folder.mkdir(exist_ok=False)
    records = json.loads((run / 'review/candidates.json').read_text(encoding='utf-8'))
    samples = {row['frame']: row for row in records if row['role'] == 'test_new'}
    source = ROOT / 'build/records/raw-camera' / next(iter(samples.values()))['video']
    source_hash = digest(source)
    capture = cv2.VideoCapture(str(source))
    if not capture.isOpened():
        raise RuntimeError(f'Cannot open video: {source}')
    fps = capture.get(cv2.CAP_PROP_FPS)
    total = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
    width, height = (int(capture.get(key)) for key in (cv2.CAP_PROP_FRAME_WIDTH, cv2.CAP_PROP_FRAME_HEIGHT))
    writer = cv2.VideoWriter(str(folder / 'comparison.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), fps, (2*width, height))
    if not writer.isOpened():
        capture.release()
        raise RuntimeError('Cannot create comparison video')
    processor = ImagePreprocessor(selection['mode'], calibration)
    counts = {name: dict(tp=0, fp=0, fn=0, no_box_frames=0, multiple_box_frames=0) for name in ('raw', 'processed')}
    timings = {name: [] for name in counts}
    preprocess_ms, predictions = [], []
    try:
        for number in range(total):
            ok, frame = capture.read()
            if not ok:
                raise RuntimeError(f'Video decode failed at {number}')
            truth = []
            if number in samples:
                label = run / 'dataset/labels/new_test' / (samples[number]['id']+'.txt')
                truth = [[(x-w/2)*width, (y-h/2)*height, (x+w/2)*width, (y+h/2)*height]
                         for _, x, y, w, h in label_rows(label)]
            started = time.perf_counter()
            processed = processor.apply(frame)
            preprocess_ms.append((time.perf_counter()-started)*1000)
            entry = dict(frame=number, time_s=number/fps, human_labeled=number in samples)
            panels = []
            for name, image, nms in (('raw', frame, .7), ('processed', processed, selection['nms_iou'])):
                started = time.perf_counter()
                result = model.predict(image, imgsz=960, conf=.25, iou=nms, device=device, verbose=False)[0]
                boxes = [box+[confidence] for box, confidence in zip(result.boxes.xyxy.cpu().tolist(),
                                                                    result.boxes.conf.cpu().tolist())]
                timings[name].append((time.perf_counter()-started)*1000)
                entry[name] = boxes
                counts[name]['no_box_frames'] += int(not boxes)
                counts[name]['multiple_box_frames'] += int(len(boxes) > 1)
                if number in samples:
                    for key, value in zip(('tp', 'fp', 'fn'), metrics_module.match(boxes, truth)):
                        counts[name][key] += value
                panel = image.copy()
                for a, b, c, d in truth:
                    cv2.rectangle(panel, (round(a), round(b)), (round(c), round(d)), (255, 255, 255), 1)
                color = (0, 255, 0) if name == 'processed' else (0, 150, 255)
                for a, b, c, d, confidence in boxes:
                    cv2.rectangle(panel, (round(a), round(b)), (round(c), round(d)), color, 2)
                    cv2.putText(panel, f'{confidence:.2f}', (round(a), max(40, round(b)-5)),
                                cv2.FONT_HERSHEY_SIMPLEX, .45, color, 1)
                cv2.rectangle(panel, (0, 0), (width, 30), (0, 0, 0), -1)
                title = name if name == 'raw' else selection['mode']
                cv2.putText(panel, f'{title} | {number/fps:.2f}s | boxes {len(boxes)}',
                            (8, 21), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1)
                panels.append(panel)
            combined = np.hstack(panels)
            writer.write(combined)
            if number in samples:
                cv2.imencode('.jpg', combined)[1].tofile(str(folder / f'frame_{number:06d}.jpg'))
            predictions.append(entry)
            if (number+1) % 250 == 0:
                print(f'Preprocessing video {number+1}/{total}', flush=True)
    finally:
        capture.release()
        writer.release()
    check = cv2.VideoCapture(str(folder / 'comparison.mp4'))
    assert check.isOpened() and int(check.get(cv2.CAP_PROP_FRAME_COUNT)) == total
    check.set(cv2.CAP_PROP_POS_FRAMES, total-1)
    ok, _ = check.read()
    check.release()
    assert ok and digest(source) == source_hash and digest(Path(selection['model'])) == selection['model_sha256']
    summary = dict(frames=total, labeled_frames=len(samples), source=str(source), source_sha256=source_hash,
                   selected=selection, metrics=counts, video_verified=True, enabled_in_production=False,
                   latency_ms={name: dict(median=float(np.median(values[5:])), p95=float(np.percentile(values[5:], 95)))
                               for name, values in dict(timings, preprocess=preprocess_ms).items()},
                   scope='TP/FP/FN only on 25 reviewed frames. Raw video decoding differs from JPEG holdout images; other-frame counts are NOT accuracy.')
    write_json(folder / 'summary.json', summary)
    write_json(folder / 'predictions.json', predictions)
    print(json.dumps(summary, ensure_ascii=False, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, default=DEFAULT_RUN)
    parser.add_argument('--output', type=Path, default=DEFAULT_RUN / 'preprocess-20261206')
    parser.add_argument('--video-only', action='store_true', help='Compare the video using an already frozen profile; do not re-select')
    args = parser.parse_args()
    run, output = args.run.resolve(), args.output.resolve()
    if not args.video_only:
        output.mkdir(parents=True, exist_ok=False)
    require_review(run)
    environment(run)
    import cv2
    import numpy as np
    import torch
    from ultralytics import YOLO
    from detector_preprocess import ImagePreprocessor, MODES
    cv2.setNumThreads(2)
    spec = importlib.util.spec_from_file_location('heldout_metrics', run / 'evaluate_video.py')
    metrics_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(metrics_module)
    metrics_module.self_check()
    calibration_path = ROOT / 'vision/configs/pool_calibration.local.json'
    calibration = json.loads(calibration_path.read_text(encoding='utf-8'))
    if args.video_only:
        calibration = json.loads((output / 'pool_calibration.json').read_text(encoding='utf-8'))
    else:
        shutil.copy2(calibration_path, output / 'pool_calibration.json')
    checkpoint = run / 'train/weights/best.pt'
    weight_hash = digest(checkpoint)
    model = YOLO(str(checkpoint))
    device = 0 if torch.cuda.is_available() else 'cpu'
    if args.video_only:
        selection = json.loads((output / 'selected_profile.json').read_text(encoding='utf-8'))
        if selection['model_sha256'] != weight_hash or Path(selection['model']).resolve() != checkpoint.resolve():
            raise ValueError('Frozen profile does not match the evaluated checkpoint')
        compare_video(run, output, selection, model, device, calibration, metrics_module)
        return
    records = json.loads((run / 'review/candidates.json').read_text(encoding='utf-8'))
    dataset = run / 'dataset'
    groups = dict(
        development=[dataset / 'images/new_train' / (row['id']+'.jpg')
                     for row in records if row['role'] != 'test_new'],
        old_val=split_images(dataset / 'splits/old_val.txt'),
        new_holdout=split_images(dataset / 'splits/new_test.txt'),
        old_holdout=split_images(dataset / 'splits/old_test.txt'))
    data = {}
    hashes = {}
    for name, paths in groups.items():
        data[name] = []
        for image in paths:
            raw = cv2.imdecode(np.frombuffer(image.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
            if raw is None:
                raise ValueError(image)
            h, w = raw.shape[:2]
            label = Path(str(image).replace('\\images\\', '\\labels\\').replace('/images/', '/labels/')).with_suffix('.txt')
            truth = [[(x-a/2)*w, (y-b/2)*h, (x+a/2)*w, (y+b/2)*h]
                     for _, x, y, a, b in label_rows(label)]
            data[name].append((image, raw, truth))
            hashes[str(image)] = digest(image)

    def evaluate(mode, nms_iou, group):
        # Pool geometry is camera-specific. Old-camera validation tests only the same color component.
        effective_mode = mode
        if group.startswith('old_') and mode.startswith('pool_'):
            effective_mode = mode[5:]
        processor = ImagePreprocessor(effective_mode, calibration)
        result = dict(tp=0, fp=0, fn=0, preprocess_ms=[], predictions=[])
        for path, image, truth in data[group]:
            start = time.perf_counter()
            processed = processor.apply(image)
            result['preprocess_ms'].append((time.perf_counter()-start)*1000)
            prediction = model.predict(processed, imgsz=960, conf=.25, iou=nms_iou,
                                       device=device, verbose=False)[0]
            boxes = [box+[confidence] for box, confidence in zip(prediction.boxes.xyxy.cpu().tolist(),
                                                                prediction.boxes.conf.cpu().tolist())]
            for key, value in zip(('tp', 'fp', 'fn'), metrics_module.match(boxes, truth)):
                result[key] += value
            result['predictions'].append(dict(image=path.name, boxes=boxes, truth=truth))
        result['precision'] = result['tp']/max(1, result['tp']+result['fp'])
        result['recall'] = result['tp']/max(1, result['tp']+result['fn'])
        result['f1'] = 2*result['precision']*result['recall']/max(1e-12, result['precision']+result['recall'])
        result['preprocess_ms_median'] = float(np.median(result.pop('preprocess_ms')))
        return result

    profiles = []
    for mode in MODES:
        row = dict(mode=mode, nms_iou=.7,
                   development=evaluate(mode, .7, 'development'),
                   old_val=evaluate(mode, .7, 'old_val'))
        profiles.append(row)
        print(f'{mode}: dev TP={row["development"]["tp"]} FP={row["development"]["fp"]} '
              f'FN={row["development"]["fn"]} F1={row["development"]["f1"]:.4f}', flush=True)
    baseline = profiles[0]

    def eligible(row):
        return all(row[group]['fn'] <= baseline[group]['fn'] and row[group]['fp'] <= baseline[group]['fp']
                   for group in ('development', 'old_val'))

    def rank(row):
        return (row['development']['f1'], row['old_val']['f1'],
                -row['development']['preprocess_ms_median'])

    best_color = max((row for row in profiles if eligible(row)), key=rank)
    for mode in dict.fromkeys(('none', best_color['mode'])):
        for nms_iou in (.5, .4):
            row = dict(mode=mode, nms_iou=nms_iou,
                       development=evaluate(mode, nms_iou, 'development'),
                       old_val=evaluate(mode, nms_iou, 'old_val'))
            profiles.append(row)
            print(f'{mode} NMS={nms_iou}: dev {row["development"]["tp"]}/{row["development"]["fp"]}/'
                  f'{row["development"]["fn"]}', flush=True)
    selected = max((row for row in profiles if eligible(row)), key=rank)
    selection = dict(mode=selected['mode'], nms_iou=selected['nms_iou'], confidence=.25, imgsz=960,
                     model=str(checkpoint), model_sha256=weight_hash,
                     calibration_sha256=digest(calibration_path),
                     selection_data='66 new training frames + 12 old validation frames ONLY',
                     rule='No increased FN or FP on either development group; maximize F1, then prefer lower preprocessing cost',
                     old_camera_policy='Pool geometry is not applied to the different-resolution old camera')
    write_json(output / 'selected_profile.json', selection)  # Freeze before reading holdout outcomes.
    holdouts = {}
    for name, group in (('new_holdout', 'new_holdout'), ('old_holdout', 'old_holdout')):
        holdouts[name] = dict(baseline=evaluate('none', .7, group),
                              selected=evaluate(selected['mode'], selected['nms_iou'], group))
    def safe_on_holdout(group):
        before, after = group['baseline'], group['selected']
        return after['fn'] <= before['fn'] and after['fp'] <= before['fp']
    confirmed = all(safe_on_holdout(group) for group in holdouts.values())
    improved = any(group['selected']['fp'] < group['baseline']['fp'] or group['selected']['fn'] < group['baseline']['fn']
                   for group in holdouts.values())
    report = dict(profiles=profiles, baseline=baseline, selected=selection, holdouts=holdouts,
                  holdout_confirmed_non_regression=confirmed, holdout_improved=improved,
                  weights_unchanged=digest(checkpoint) == weight_hash,
                  limitation='Same-scene small holdouts already used for prior model evaluation. This is not a new independent acceptance test.',
                  enabled_in_production=False)
    assert report['weights_unchanged'] and all(digest(path) == value for path, value in hashes.items())
    write_json(output / 'results.json', report)
    with (output / 'development.csv').open('w', encoding='utf-8', newline='') as handle:
        writer = csv.writer(handle)
        writer.writerow(('mode', 'nms_iou', 'dev_tp', 'dev_fp', 'dev_fn', 'dev_f1', 'old_val_fp', 'old_val_fn', 'preprocess_ms'))
        writer.writerows((row['mode'], row['nms_iou'], row['development']['tp'], row['development']['fp'],
                          row['development']['fn'], row['development']['f1'], row['old_val']['fp'],
                          row['old_val']['fn'], row['development']['preprocess_ms_median']) for row in profiles)
    print(json.dumps(dict(selected=selection, holdout_confirmed_non_regression=confirmed, holdout_improved=improved,
                          counts={name: {variant: {key: values[key] for key in ('tp', 'fp', 'fn', 'f1')}
                                         for variant, values in group.items()} for name, group in holdouts.items()}),
                     ensure_ascii=False, indent=2), flush=True)


if __name__ == '__main__':
    main()
