"""Replay old approved data and prepare reviewed incremental fine-tuning, never random initialization."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[1]
OLD = ROOT / 'vision/experiments/fish_body_yolo/runs/yolov8n-960-robust-v3'
INITIAL = ROOT / 'vision/models/fish_body_yolo/best.pt'
DEFAULT_RUN = ROOT / 'vision/experiments/fish_body_yolo/runs/yolov8n-960-incremental-20261206'
VIDEOS = (
    ('train1', 'raw-camera1-20261206-091654-091012.mp4'),
    ('train2', 'raw-camera1-20261206-091904-333535.mp4'),
    ('test_new', 'raw-camera1-20261206-092011-728062.mp4'),
)


def digest(path):
    with Path(path).open('rb') as handle:
        return hashlib.file_digest(handle, 'sha256').hexdigest()


def write_json(path, data):
    Path(path).write_text(json.dumps(data, ensure_ascii=False, indent=2)+'\n', encoding='utf-8', newline='\n')


def label_rows(path):
    rows = []
    for line in Path(path).read_text(encoding='utf-8').splitlines():
        values = [float(value) for value in line.split()]
        if len(values) != 5 or values[0] != 0 or not all(math.isfinite(value) for value in values):
            raise ValueError(f'Invalid fish label: {path}')
        _, x, y, w, h = values
        if not (w > 0 and h > 0 and x-w/2 >= -1e-6 and y-h/2 >= -1e-6
                and x+w/2 <= 1+1e-6 and y+h/2 <= 1+1e-6):
            raise ValueError(f'Out-of-image fish label: {path}')
        rows.append(values)
    return rows


def split_images(path):
    path = Path(path)
    return [(path.parent / line).resolve() for line in path.read_text(encoding='utf-8').splitlines() if line.strip()]


def annotation_digest(run):
    value = hashlib.sha256()
    for path in sorted((run / 'review/pending/labels').rglob('*.txt')):
        value.update(path.relative_to(run).as_posix().encode('utf-8'))
        value.update(path.read_bytes())
    return value.hexdigest()


def require_review(run):
    approval = run / 'review/approval.json'
    if not approval.is_file():
        raise RuntimeError('尚未启动梯度训练：新标注待用户复核；请先检查 review/index.html，确认鱼体框并排除反光误框。')
    value = json.loads(approval.read_text(encoding='utf-8'))
    if value.get('confirmed_by_user') is not True or value.get('annotation_sha256') != annotation_digest(run):
        raise RuntimeError('新标注尚未确认，或确认后内容已变化；不会用未审核的旧模型预测框训练。')
    for path, expected in value.get('reviewed_source_hashes', {}).items():
        if not (run / path).is_file() or digest(run / path) != expected:
            raise RuntimeError('标注器内的内容已变化，请重新导入并确认后再训练。')
    return value


def environment(run):
    folder = run / 'config'
    folder.mkdir(exist_ok=True)
    fonts = folder / 'Ultralytics'
    fonts.mkdir(exist_ok=True)
    system_font = Path(os.environ.get('SystemRoot', 'C:/Windows')) / 'Fonts/arial.ttf'
    if system_font.is_file() and not (fonts / 'Arial.ttf').exists():
        shutil.copy2(system_font, fonts / 'Arial.ttf')
    matplotlib_config = folder / 'matplotlib'
    matplotlib_config.mkdir(exist_ok=True)
    torch_cache = run / 'cache/torch'
    torch_cache.mkdir(parents=True, exist_ok=True)
    os.environ.update(YOLO_CONFIG_DIR=str(folder), YOLO_AUTOINSTALL='false', YOLO_OFFLINE='true',
                      PYTHONIOENCODING='utf-8', MPLCONFIGDIR=str(matplotlib_config), TORCH_HOME=str(torch_cache))


def prepare(run, spacing):
    if run.exists():
        raise FileExistsError(f'不覆盖已有实验：{run}')
    approval = json.loads((OLD / 'label_approval.json').read_text(encoding='utf-8'))
    if approval.get('confirmed_by_user') is not True or approval['annotation_sha256'] != digest(OLD / 'annotations.json'):
        raise RuntimeError('旧数据的审核凭据与标注哈希不一致')
    old_data = OLD / 'augmentation_dataset'
    old_entries = {split: split_images(old_data / 'splits' / f'{split}.txt')
                   for split in ('train', 'val', 'test')}
    # Directory migration left the old holdout lists one level short.
    # Resolve only their known original source directory; never rewrite history.
    for split in ('val', 'test'):
        old_entries[split] = [
            image if image.is_file() else ROOT.parent / 'fish_body_yolo/dataset/images/screen_20261018' / image.name
            for image in old_entries[split]]
    for paths in old_entries.values():
        for image in paths:
            label = Path(str(image).replace(os.sep+'images'+os.sep, os.sep+'labels'+os.sep)).with_suffix('.txt')
            if not image.is_file():
                raise FileNotFoundError(image)
            label_rows(label)
    run.mkdir(parents=True)
    environment(run)
    import cv2
    import numpy as np
    from ultralytics import YOLO
    import torch

    dataset = run / 'dataset'
    for folder in ('images', 'labels', 'splits'):
        (dataset / folder).mkdir(parents=True)
    shutil.copy2(INITIAL, run / 'initial_best.pt')
    initial_hash = digest(INITIAL)
    assert digest(run / 'initial_best.pt') == initial_hash
    provenance, hashes, counts = [], {}, {}
    for split, images in old_entries.items():
        group = f'old_{split}'
        (dataset / 'images' / group).mkdir()
        (dataset / 'labels' / group).mkdir()
        entries = []
        for image in images:
            label = Path(str(image).replace(os.sep+'images'+os.sep, os.sep+'labels'+os.sep)).with_suffix('.txt')
            target = dataset / 'images' / group / image.name
            target_label = dataset / 'labels' / group / label.name
            shutil.copy2(image, target)
            shutil.copy2(label, target_label)
            image_hash = digest(image)
            assert digest(target) == image_hash and digest(target_label) == digest(label)
            if image_hash in hashes and hashes[image_hash] != split:
                raise RuntimeError('旧数据存在跨集合相同图片，停止准备')
            hashes[image_hash] = split
            provenance.append(dict(split=split, source=str(image), copied=str(target.relative_to(run)),
                                   image_sha256=image_hash, label_sha256=digest(label), user_approved=True))
            entries.append(f'./../images/{group}/{image.name}')
        (dataset / 'splits' / f'old_{split}.txt').write_text('\n'.join(entries)+'\n', encoding='utf-8')
        counts[split] = len(entries)
    write_json(run / 'old_data_provenance.json', provenance)
    manifest = dict(created_utc=datetime.now(timezone.utc).isoformat(),
                    purpose='Incremental fine-tune existing best.pt with all old training views and reviewed new camera frames',
                    initial_weights=str(INITIAL), initial_weights_sha256=initial_hash,
                    previous_dataset=str(old_data), previous_label_approval=approval,
                    old_counts=counts, class_names={0: 'fish'}, new_frame_spacing_s=spacing,
                    held_out_video=VIDEOS[-1][1], test_policy='Third video is final held-out evaluation, never training or early stopping',
                    random_initialization=False, resume_old_training_job=False,
                    status='preparing_pending_labels', training_started=False)
    write_json(run / 'manifest.yaml', manifest)  # JSON syntax is also valid YAML.
    model = YOLO(str(run / 'initial_best.pt'))
    if model.names != {0: 'fish'} or model.task != 'detect':
        raise RuntimeError('初始权重不是已交付的单类别 fish 检测模型')
    device = 0 if torch.cuda.is_available() else 'cpu'
    pending = run / 'review/pending'
    records, pages, sources = [], [], []
    for role, filename in VIDEOS:
        video = ROOT / 'build/records/raw-camera' / filename
        capture = cv2.VideoCapture(str(video))
        if not capture.isOpened():
            raise RuntimeError(f'Cannot decode source: {video}')
        fps = capture.get(cv2.CAP_PROP_FPS)
        total = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
        sources.append(dict(role=role, path=str(video), sha256=digest(video), fps=fps, frames=total))
        for kind in ('images', 'labels'):
            (pending / kind / role).mkdir(parents=True)
        cards = []
        try:
            indices = range(0, total, max(1, round(spacing*fps)))
            for number, index in enumerate(indices):
                capture.set(cv2.CAP_PROP_POS_FRAMES, index)
                ok, image = capture.read()
                if not ok:
                    raise RuntimeError(f'Failed source frame {video}:{index}')
                height, width = image.shape[:2]
                name = f'{role}_f{index:06d}'
                image_path = pending / 'images' / role / f'{name}.jpg'
                cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tofile(str(image_path))
                prediction = model.predict(image, imgsz=960, conf=.10, device=device, verbose=False, max_det=20)[0]
                boxes = [box+[confidence] for box, confidence in zip(prediction.boxes.xyxy.cpu().tolist(),
                                                                    prediction.boxes.conf.cpu().tolist())]
                selected = max(boxes, key=lambda box: box[4]) if boxes else None
                text = ''
                if selected is not None:
                    x1, y1, x2, y2 = selected[:4]
                    text = f'0 {(x1+x2)/2/width:.8f} {(y1+y2)/2/height:.8f} {(x2-x1)/width:.8f} {(y2-y1)/height:.8f}\n'
                label_path = pending / 'labels' / role / f'{name}.txt'
                label_path.write_text(text, encoding='utf-8')
                record = dict(id=name, role=role, video=filename, frame=index, time_s=index/fps,
                              image=str(image_path.relative_to(run)), label=str(label_path.relative_to(run)),
                              image_sha256=digest(image_path), candidate_boxes_xyxy_conf=boxes,
                              annotation_status='unreviewed_model_suggestion', selected_box=selected)
                records.append(record)
                card = image.copy()
                if selected is not None:
                    a, b, c, d = map(round, selected[:4])
                    cv2.rectangle(card, (a, b), (c, d), (0, 255, 255), 2)
                cv2.rectangle(card, (0, 0), (width, 35), (0, 0, 0), -1)
                cv2.putText(card, f'{name} {index/fps:.1f}s | UNREVIEWED', (8, 23),
                            cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 255, 255), 1)
                cards.append(card)
                if len(cards) == 4 or number == len(indices)-1:
                    while len(cards) < 4:
                        cards.append(np.zeros_like(card))
                    sheet = np.vstack((np.hstack(cards[:2]), np.hstack(cards[2:])))
                    page = f'{role}_page{len([p for p in pages if p.startswith(role)]):02d}.jpg'
                    cv2.imencode('.jpg', sheet)[1].tofile(str(run / 'review' / page))
                    pages.append(page)
                    cards = []
        finally:
            capture.release()
        print(f'{role}: {sum(row["role"] == role for row in records)} pending frames', flush=True)
    write_json(run / 'review/candidates.json', records)
    write_json(run / 'source_manifest.json', sources)
    index = '<!doctype html><meta charset="utf-8"><title>增量训练标注复核</title><style>body{font:16px sans-serif;max-width:1300px;margin:24px auto;background:#18202a;color:white}img{width:100%;margin-bottom:24px}</style><h1>待复核：黄框是旧模型建议，不是真值</h1><p>只保留真实鱼体全身（含尾和鱼鳍）；反光／池边框需纠正，漏框需补标。第三段只用于最终校验。</p>'
    index += ''.join(f'<h2>{page}</h2><img src="{page}">' for page in pages)
    (run / 'review/index.html').write_text(index, encoding='utf-8')
    write_json(run / 'review/approval.template.json',
               dict(confirmed_by_user=False, annotation_sha256=annotation_digest(run),
                    instructions='复核并修正 review/pending/labels 后，重新计算 annotation_sha256，再确认。禁止未经复核置为 true。'))
    manifest.update(status='awaiting_label_review', pending_frames=len(records),
                    pending_counts={role: sum(row['role'] == role for row in records) for role, _ in VIDEOS},
                    annotation_sha256=annotation_digest(run))
    assert digest(INITIAL) == initial_hash
    write_json(run / 'manifest.yaml', manifest)
    print(json.dumps(manifest, ensure_ascii=False, indent=2), flush=True)


def train(run, epochs):
    approval = require_review(run)  # Gate before importing the trainer or running any gradients.
    if (run / 'train').exists():
        raise FileExistsError(f'保留已有训练结果，请为后续实验选择新目录：{run / "train"}')
    manifest = json.loads((run / 'manifest.yaml').read_text(encoding='utf-8'))
    if digest(run / 'initial_best.pt') != manifest['initial_weights_sha256']:
        raise RuntimeError('冻结的增量初始权重发生变化')
    for row in json.loads((run / 'old_data_provenance.json').read_text(encoding='utf-8')):
        image = run / row['copied']
        label = Path(str(image).replace(os.sep+'images'+os.sep, os.sep+'labels'+os.sep)).with_suffix('.txt')
        if digest(image) != row['image_sha256'] or digest(label) != row['label_sha256']:
            raise RuntimeError('冻结的旧训练／验证／测试数据发生变化')
    records = json.loads((run / 'review/candidates.json').read_text(encoding='utf-8'))
    dataset = run / 'dataset'
    splits = {'train': (dataset / 'splits/old_train.txt').read_text(encoding='utf-8').splitlines(), 'new_test': []}
    for row in records:
        image, label = run / row['image'], run / row['label']
        if digest(image) != row['image_sha256']:
            raise RuntimeError('待复核图片与登记内容不一致')
        label_rows(label)
        group = 'new_test' if row['role'] == 'test_new' else 'new_train'
        for kind in ('images', 'labels'):
            (dataset / kind / group).mkdir(exist_ok=True)
        shutil.copy2(image, dataset / 'images' / group / image.name)
        shutil.copy2(label, dataset / 'labels' / group / label.name)
        splits['new_test' if group == 'new_test' else 'train'].append(f'./../images/{group}/{image.name}')
    for split, entries in splits.items():
        (dataset / 'splits' / f'{split}.txt').write_text('\n'.join(entries)+'\n', encoding='utf-8')
    config = 'train: splits/train.txt\nval: splits/old_val.txt\ntest: splits/new_test.txt\nnames:\n  0: fish\n'
    (dataset / 'dataset.yaml').write_text(config, encoding='utf-8')
    (dataset / 'old_eval.yaml').write_text(config.replace('splits/new_test.txt', 'splits/old_test.txt'), encoding='utf-8')
    environment(run)
    from ultralytics import YOLO
    import torch
    if not torch.cuda.is_available():
        raise RuntimeError('本轮计划使用已有GPU；CUDA不可用，未开始训练')
    manifest.update(status='training', training_started=True, epochs=epochs,
                    combined_training_images=len(splits['train']),
                    new_holdout_images=len(splits['new_test']),
                    human_reviewed_frames=len(records),
                    human_reviewed_counts={role: sum(row['role'] == role for row in records) for role, _ in VIDEOS},
                    remaining_unreviewed_frames=0, annotation_sha256=approval['annotation_sha256'],
                    training_method='YOLO(initial_best.pt).train; old approved data replay; resume=False')
    write_json(run / 'manifest.yaml', manifest)
    model = YOLO(str(run / 'initial_best.pt'))
    model.train(data=str(dataset / 'dataset.yaml'), epochs=epochs, patience=15, imgsz=960, batch=8,
                device=0, workers=0, amp=False, cache=False, pretrained=True, resume=False,
                optimizer='AdamW', lr0=.0002, lrf=.1, seed=42, deterministic=True,
                mosaic=.2, close_mosaic=8, hsv_h=.015, hsv_s=.4, hsv_v=.3, scale=.25,
                flipud=.5, fliplr=.5, project=str(run), name='train', exist_ok=False)
    candidate = run / 'train/weights/best.pt'
    if not candidate.is_file() or not (run / 'train/weights/last.pt').is_file():
        raise RuntimeError('训练未生成 best.pt / last.pt')
    metrics = {}
    for name, checkpoint in (('baseline', run / 'initial_best.pt'), ('incremental', candidate)):
        evaluator = YOLO(str(checkpoint))
        metrics[name] = {}
        for split, config_name in (('new_holdout', 'dataset.yaml'), ('old_holdout', 'old_eval.yaml')):
            result = evaluator.val(data=str(dataset / config_name), split='test', imgsz=960, batch=8,
                                   device=0, workers=0, project=str(run / 'eval'), name=f'{name}_{split}')
            metrics[name][split] = result.results_dict
    write_json(run / 'evaluation.json', metrics)
    manifest.update(status='trained_and_evaluated', best_pt=str(candidate),
                    last_pt=str(run / 'train/weights/last.pt'), production_weights_unchanged=digest(INITIAL) == manifest['initial_weights_sha256'])
    write_json(run / 'manifest.yaml', manifest)


def deploy(run):
    """Activate reviewed, audited checkpoints at the existing runtime paths; retain the previous delivery."""
    require_review(run)
    manifest = json.loads((run / 'manifest.yaml').read_text(encoding='utf-8'))
    audit = json.loads((run / 'audit.json').read_text(encoding='utf-8'))
    evaluation = json.loads((run / 'evaluation.json').read_text(encoding='utf-8'))
    sources = {name: run / 'train/weights' / name for name in ('best.pt', 'last.pt')}
    hashes = {name: digest(path) for name, path in sources.items()}
    if hashes['best.pt'] != audit['candidate_sha256']:
        raise RuntimeError('候选权重与已完成的审计不一致，未切换模型')
    environment(run)
    from ultralytics import YOLO
    for path in sources.values():
        model = YOLO(str(path))
        if model.task != 'detect' or model.names != {0: 'fish'}:
            raise ValueError('部署只接受已审核的单类别 fish 检测模型')
    previous_hash = digest(INITIAL)
    if previous_hash == hashes['best.pt']:
        raise RuntimeError('现用 best.pt 已是该增量模型，无需重复切换')
    folder = INITIAL.parent
    backup = folder / 'archive' / previous_hash[:16]
    backup.mkdir(parents=True, exist_ok=False)
    for name in ('best.pt', 'last.pt', 'metrics.json', 'selection.json', 'README.md'):
        path = folder / name
        if path.is_file():
            shutil.copy2(path, backup / name)
            assert digest(path) == digest(backup / name)
    for name, source in sources.items():
        staging = folder / (name+'.pending')
        shutil.copy2(source, staging)
        assert digest(staging) == hashes[name]
        staging.replace(folder / name)
    selection = dict(selected_experiment=run.name,
                     source_checkpoint=(sources['best.pt'].relative_to(ROOT)).as_posix(),
                     checkpoint_sha256=hashes['best.pt'], last_checkpoint_sha256=hashes['last.pt'],
                     previous_checkpoint_sha256=previous_hash, backup=backup.relative_to(ROOT).as_posix(),
                     deployed_utc=datetime.now(timezone.utc).isoformat(),
                     reason='User requested the latest reviewed incremental best.pt, not the final-epoch last.pt.',
                     preprocessing='none', restart_required=True)
    write_json(folder / 'selection.json', selection)
    write_json(folder / 'metrics.json', dict(checkpoint=INITIAL.relative_to(ROOT).as_posix(),
               checkpoint_sha256=hashes['best.pt'], evaluation=evaluation['incremental'],
               counts=dict(train=329, old_val=12, new_holdout=25, old_holdout=13),
               limitation='Small same-scene holdouts; old strict-localization metric regressed. No closed-loop acceptance.'))
    manifest.update(status='deployed_to_runtime_path', deployed=True, production_weights_unchanged=False,
                    deployment=selection, runtime_checkpoint=INITIAL.relative_to(ROOT).as_posix())
    write_json(run / 'manifest.yaml', manifest)
    print(json.dumps(selection, ensure_ascii=False, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('prepare', 'review-hash', 'train', 'deploy'))
    parser.add_argument('--run', type=Path, default=DEFAULT_RUN)
    parser.add_argument('--spacing', type=float, default=3.)
    parser.add_argument('--epochs', type=int, default=40)
    args = parser.parse_args()
    if not math.isfinite(args.spacing) or args.spacing <= 0 or args.epochs < 1:
        parser.error('spacing 和 epochs 必须为正')
    run = args.run.resolve()
    if args.action == 'prepare':
        prepare(run, args.spacing)
    elif args.action == 'review-hash':
        print(annotation_digest(run))
    elif args.action == 'deploy':
        deploy(run)
    else:
        train(run, args.epochs)


if __name__ == '__main__':
    main()
