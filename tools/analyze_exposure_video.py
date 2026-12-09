"""Compare existing detector preprocessing on raw recordings; never invent accuracy."""
import argparse
from collections import Counter
import csv
from datetime import datetime, timezone
import html
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'vision/src'))
from prepare_incremental_yolo import digest, environment, write_json


def sample_indices(times, spacing):
    selected, next_time = [], 0.
    for index, stamp in enumerate(times):
        if stamp >= next_time:
            selected.append(index)
            next_time = stamp + spacing
    return selected


def self_check():
    assert sample_indices([0., .1, .5, 1., 2.2, 2.3], 1.) == [0, 3, 4]
    assert sample_indices([], 1.) == []


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--spacing', type=float, default=3.)
    parser.add_argument('--model', type=Path, default=ROOT / 'vision/models/fish_body_yolo/best.pt')
    parser.add_argument('--modes', nargs='+', default=['none', 'gamma085', 'gamma115', 'clahe15'])
    parser.add_argument('--self-check', action='store_true')
    args = parser.parse_args()
    self_check()
    if args.self_check:
        print('Exposure analysis self-check passed')
        return
    if not 0 < args.spacing < float('inf'):
        parser.error('spacing must be positive and finite')
    source = args.source or max((ROOT / 'build/records/raw-camera').glob('*.mp4'),
                               key=lambda path: path.stat().st_mtime_ns)
    source, checkpoint = source.resolve(), args.model.resolve()
    output = args.output or ROOT / 'vision/experiments/fish_body_yolo/runs' / (
        'exposure-' + datetime.now().strftime('%Y%m%d-%H%M%S'))
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    environment(output)
    import cv2
    import numpy as np
    import torch
    from ultralytics import YOLO
    from detector_preprocess import ImagePreprocessor
    cv2.setNumThreads(2)
    processors = {mode: ImagePreprocessor(mode) for mode in dict.fromkeys(['none'] + args.modes)}
    video_hash, model_hash = digest(source), digest(checkpoint)
    capture = cv2.VideoCapture(str(source))
    if not capture.isOpened():
        raise RuntimeError(f'Cannot open {source}')
    total = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
    fps = float(capture.get(cv2.CAP_PROP_FPS))
    metadata = json.loads(source.with_suffix('.json').read_text(encoding='utf-8'))
    with source.with_suffix('.csv').open(encoding='utf-8', newline='') as handle:
        times = [float(row['elapsed_s']) for row in csv.DictReader(handle)]
    if len(times) != total or any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError('Frame timestamps do not match the recording')
    selected = sample_indices(times, args.spacing)
    model = YOLO(str(checkpoint))
    if model.task != 'detect' or model.names != {0: 'fish'}:
        raise ValueError('Expected the existing single-class fish detector')
    device = 0 if torch.cuda.is_available() else 'cpu'
    images = output / 'review/pending/images/new_video'
    labels = output / 'review/pending/labels/new_video'
    images.mkdir(parents=True)
    labels.mkdir(parents=True)
    (output / 'review/previews').mkdir()
    records, candidates, cards, pages = [], [], [], []
    started = time.perf_counter()
    try:
        for index in selected:
            capture.set(cv2.CAP_PROP_POS_FRAMES, index)
            ok, frame = capture.read()
            if not ok:
                raise RuntimeError(f'Cannot decode frame {index}')
            height, width = frame.shape[:2]
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            row = dict(frame=index, receipt_s=times[index], playback_s=index/fps,
                       gray_median=float(np.median(gray)), gray_mean=float(gray.mean()),
                       shadow_fraction=float(np.mean(gray <= 15)),
                       highlight_fraction=float(np.mean(gray >= 245)),
                       channel_clip_fraction=float(np.mean(np.max(frame, axis=2) >= 250)),
                       predictions={})
            for mode, processor in processors.items():
                result = model.predict(processor.apply(frame), imgsz=960, conf=.25,
                                       iou=.7, device=device, verbose=False)[0]
                row['predictions'][mode] = [
                    box + [score] for box, score in
                    zip(result.boxes.xyxy.cpu().tolist(), result.boxes.conf.cpu().tolist())]
            name = f'exposure_f{index:06d}'
            image_path, label_path = images / (name+'.jpg'), labels / (name+'.txt')
            encoded_ok, encoded_image = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
            if not encoded_ok:
                raise RuntimeError('JPEG encoding failed')
            encoded_image.tofile(str(image_path))
            boxes = row['predictions']['none']
            suggestion = max(boxes, key=lambda box: box[4]) if boxes else None
            text = ''
            if suggestion is not None:
                a, b, c, d = suggestion[:4]
                text = f'0 {(a+c)/2/width:.8f} {(b+d)/2/height:.8f} {(c-a)/width:.8f} {(d-b)/height:.8f}\n'
            label_path.write_text(text, encoding='utf-8')
            candidates.append(dict(id=name, role='new_video', video=source.name,
                                   frame=index, time_s=times[index],
                                   image=image_path.relative_to(output).as_posix(),
                                   label=label_path.relative_to(output).as_posix(),
                                   image_sha256=digest(image_path), selected_box=suggestion,
                                   candidate_boxes_xyxy_conf=boxes,
                                   annotation_status='unreviewed_model_suggestion',
                                   split='unassigned_continuous_video'))
            card = frame.copy()
            for a, b, c, d, score in boxes:
                cv2.rectangle(card, (round(a), round(b)), (round(c), round(d)), (0, 220, 255), 2)
                cv2.putText(card, f'{score:.2f}', (round(a), max(40, round(b)-4)), 0, .5, (0, 220, 255), 1)
            cv2.rectangle(card, (0, 0), (width, 32), (0, 0, 0), -1)
            title = f'{times[index]:.1f}s | median {row["gray_median"]:.0f} | raw boxes {len(boxes)}'
            cv2.putText(card, title, (6, 22), 0, .5, (255, 255, 255), 1)
            cv2.imencode('.jpg', card)[1].tofile(str(output / 'review/previews' / (name+'.jpg')))
            cards.append(cv2.resize(card, (426, 320)))
            records.append(row)
            if len(cards) == 12 or index == selected[-1]:
                while len(cards) < 12:
                    cards.append(np.zeros_like(cards[0]))
                sheet = np.vstack([np.hstack(cards[start:start+3]) for start in (0, 3, 6, 9)])
                page = f'timeline-{len(pages):02d}.jpg'
                cv2.imencode('.jpg', sheet)[1].tofile(str(output / 'review' / page))
                pages.append(page)
                cards = []
            if len(records) % 12 == 0:
                print(f'Exposure samples {len(records)}/{len(selected)}', flush=True)
    finally:
        capture.release()
    lower, upper = np.quantile([row['gray_median'] for row in records], [1/3, 2/3])
    for row in records:
        row['brightness_group'] = ('lower' if row['gray_median'] < lower else
                                   'higher' if row['gray_median'] > upper else 'middle')
    groups = {}
    for group in ('all', 'lower', 'middle', 'higher'):
        subset = records if group == 'all' else [row for row in records if row['brightness_group'] == group]
        groups[group] = dict(samples=len(subset), profiles={})
        for mode in processors:
            counts = Counter(len(row['predictions'][mode]) for row in subset)
            groups[group]['profiles'][mode] = dict(
                no_box_samples=counts[0], single_box_samples=counts[1],
                multiple_box_samples=sum(number for count, number in counts.items() if count > 1))
    assert digest(source) == video_hash and digest(checkpoint) == model_hash
    summary = dict(source=str(source), source_sha256=video_hash, model=str(checkpoint),
                   model_sha256=model_hash, created_utc=datetime.now(timezone.utc).isoformat(),
                   frames=total, receipt_span_s=times[-1], playback_duration_s=total/fps,
                   sample_spacing_receipt_s=args.spacing, brightness_quantiles=[float(lower), float(upper)],
                   brightness_note='Relative image brightness, NOT measured hardware exposure',
                   groups=groups, device=str(device), elapsed_s=time.perf_counter()-started,
                   source_metadata=metadata, source_and_model_unchanged=True,
                   limitations=['No human labels: counts are NOT precision/recall/accuracy.',
                                'Model suggestions are pending review, never training truth.',
                                'Single continuous recording has no independent train/val/test split.'])
    write_json(output / 'summary.json', summary)
    write_json(output / 'predictions.json', records)
    write_json(output / 'review/candidates.json', candidates)
    body = '<!doctype html><meta charset="utf-8"><title>曝光分析与待复核样本</title>'
    body += '<style>body{font:16px sans-serif;max-width:1300px;margin:24px auto}img{max-width:100%}</style>'
    body += '<h1>不同画面亮度下的检测诊断</h1><p>黄框是模型建议，未经人工确认。时间来自采集CSV；不是MP4播放时间。</p>'
    body += '<p>无框不一定是漏检，多框也不等于误检；须人工核对鱼体是否可见。不会将这些预测自动投入训练。</p>'
    body += ''.join(f'<h2>{html.escape(page)}</h2><img src="{page}">' for page in pages)
    (output / 'review/index.html').write_text(body, encoding='utf-8')
    print(json.dumps(summary, ensure_ascii=False, indent=2), flush=True)


if __name__ == '__main__':
    main()
