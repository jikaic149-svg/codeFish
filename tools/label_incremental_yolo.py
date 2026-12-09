"""Bridge pending YOLO labels to the installed X-AnyLabeling; import only explicit human reviews."""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import shutil

from prepare_incremental_yolo import DEFAULT_RUN, annotation_digest, digest, write_json

REVIEW_FLAG = '已复核'


def workspace_image(run, record):
    group = 'check' if record['role'] == 'test_new' else 'train'
    return run / 'review/labeling' / group / (record['id']+'.jpg')


def native_label(image_name, width, height, rows, record):
    shapes = []
    for _, x, y, w, h in rows:
        a, b, c, d = (x-w/2)*width, (y-h/2)*height, (x+w/2)*width, (y+h/2)*height
        shapes.append(dict(label='fish', shape_type='rectangle',
                           points=[[a, b], [c, b], [c, d], [a, d]],
                           group_id=None, flags={}, description='', difficult=False))
    return dict(version='4.0.3', flags={REVIEW_FLAG: False}, checked=False,
                shapes=shapes, imagePath=image_name, imageData=None,
                imageHeight=height, imageWidth=width,
                source_record_id=record['id'], source_role=record['role'],
                description=f'{record["role"]} | {record["time_s"]:.2f}s | 框完整鱼身、鱼鳍和尾尖；勿框反光。')


def to_yolo(data):
    width, height = data['imageWidth'], data['imageHeight']
    if not all(type(value) is int and value > 0 for value in (width, height)):
        raise ValueError('图片宽高无效')
    rows = []
    if len(data['shapes']) > 1:
        raise ValueError('这批画面只有一条机器鱼，请删除多余误框，只保留一个完整鱼体框')
    for shape in data['shapes']:
        if shape['label'] != 'fish' or shape['shape_type'] != 'rectangle' or len(shape['points']) not in (2, 4):
            raise ValueError('仅接受 fish 类别的矩形框')
        points = shape['points']
        if not all(len(point) == 2 and all(type(v) in (int, float) and math.isfinite(v) for v in point)
                   for point in points):
            raise ValueError('矩形坐标无效')
        a, c = min(p[0] for p in points), max(p[0] for p in points)
        b, d = min(p[1] for p in points), max(p[1] for p in points)
        # Labels rounded to 8 decimals can put an edge millionths of a pixel outside.
        tolerance = 1e-6 * max(width, height)
        if min(a, b) < -tolerance or c > width+tolerance or d > height+tolerance:
            raise ValueError('矩形超出图片边界或宽高为零')
        a, b, c, d = max(0., a), max(0., b), min(float(width), c), min(float(height), d)
        if not (0 <= a < c <= width and 0 <= b < d <= height):
            raise ValueError('矩形超出图片边界或宽高为零')
        rows.append(f'0 {(a+c)/2/width:.8f} {(b+d)/2/height:.8f} {(c-a)/width:.8f} {(d-b)/height:.8f}')
    return '\n'.join(rows)+('\n' if rows else '')


def export(run):
    import cv2
    import numpy as np
    from prepare_incremental_yolo import label_rows
    records = json.loads((run / 'review/candidates.json').read_text(encoding='utf-8'))
    workspace = run / 'review/labeling'
    for record in records:
        source = run / record['image']
        if digest(source) != record['image_sha256']:
            raise ValueError(f'原始抽帧已变化：{source}')
        image = workspace_image(run, record)
        image.parent.mkdir(parents=True, exist_ok=True)
        if image.exists():
            if digest(image) != record['image_sha256']:
                raise ValueError(f'标注工作区图片已变化：{image}')
        else:
            shutil.copy2(source, image)
        target = image.with_suffix('.json')
        if target.exists():
            continue  # Never replace the user's in-progress annotation.
        frame = cv2.imdecode(np.frombuffer(source.read_bytes(), dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise ValueError(f'无法读取图片：{source}')
        height, width = frame.shape[:2]
        rows = label_rows(run / record['label'])
        write_json(target, native_label(image.name, width, height, rows, record))
    config = dict(language='zh_CN', auto_save=True, store_data=False, keep_prev=False,
                  auto_use_last_label=True, labels=['fish'], validate_label='exact',
                  flags=[REVIEW_FLAG], show_scores=False, exif_scan_enabled=False)
    if not (workspace / 'config.yaml').exists():
        write_json(workspace / 'config.yaml', config)
    (workspace / 'app-state').mkdir(exist_ok=True)
    check_count = sum(record['role'] == 'test_new' for record in records)
    print(f'标注工作区已就绪：待复核{len(records)}张，其中独立校验{check_count}张。\n{workspace}', flush=True)


def collect_reviewed(run, explicit_confirmed=None):
    records = json.loads((run / 'review/candidates.json').read_text(encoding='utf-8'))
    confirmation = run / 'review/batch_confirmation.json'
    confirmed = json.loads(confirmation.read_text(encoding='utf-8')).get('sources', {}) if confirmation.is_file() else {}
    confirmed.update(explicit_confirmed or {})
    reviewed, pending = [], []
    for record in records:
        image = workspace_image(run, record)
        path = image.with_suffix('.json')
        if not path.is_file():
            pending.append(record['id'])
            continue
        data = json.loads(path.read_text(encoding='utf-8'))
        if data.get('flags', {}).get(REVIEW_FLAG) is not True and confirmed.get(record['id']) != digest(path):
            pending.append(record['id'])
            continue
        if (data.get('source_record_id') != record['id'] or data.get('source_role') != record['role']
                or data.get('imagePath') != image.name or digest(image) != record['image_sha256']
                or digest(run / record['image']) != record['image_sha256']):
            raise ValueError(f'图片身份／划分校验失败：{record["id"]}')
        try:
            label = to_yolo(data)
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError(f'{record["id"]}：{error}') from error
        reviewed.append((record, label))
    return records, reviewed, pending


def confirm_batch(run, group, evidence):
    """Record an explicit user batch declaration without modifying their GUI files."""
    if group not in ('train', 'check') or not evidence.strip():
        raise ValueError('批次确认必须指定训练／校验组及用户的明确确认依据')
    records = json.loads((run / 'review/candidates.json').read_text(encoding='utf-8'))
    selected = [row for row in records if ('check' if row['role'] == 'test_new' else 'train') == group]
    sources = {row['id']: digest(workspace_image(run, row).with_suffix('.json')) for row in selected}
    collect_reviewed(run, explicit_confirmed=sources)  # Validate before recording confirmation.
    path = run / 'review/batch_confirmation.json'
    state = json.loads(path.read_text(encoding='utf-8')) if path.is_file() else dict(sources={}, declarations=[])
    state['sources'].update(sources)
    state['declarations'].append(dict(group=group, evidence=evidence, items=list(sources),
                                      confirmed_utc=datetime.now(timezone.utc).isoformat()))
    write_json(path, state)


def import_review(run, approve=False):
    records, reviewed, pending = collect_reviewed(run)
    if approve and pending:
        raise ValueError(f'尚有 {len(pending)} 张未勾选“{REVIEW_FLAG}”，不会生成整体审批')
    # Validate the entire batch before writing any of the reviewed labels.
    for record, text in reviewed:
        (run / record['label']).write_text(text, encoding='utf-8')
    report = dict(total=len(records), reviewed=len(reviewed), pending=pending,
                  counts={role: sum(row['role'] == role for row, _ in reviewed)
                          for role in sorted({'train1', 'train2', 'test_new'} | {row['role'] for row in records})},
                  updated_utc=datetime.now(timezone.utc).isoformat(), training_started=False)
    write_json(run / 'review/progress.json', report)
    if approve:
        write_json(run / 'review/approval.json',
                   dict(confirmed_by_user=True, annotation_sha256=annotation_digest(run),
                        confirmed_utc=report['updated_utc'], reviewed_items=[row['id'] for row, _ in reviewed],
                        reviewed_source_hashes={
                            str(workspace_image(run, row).with_suffix('.json').relative_to(run)):
                            digest(workspace_image(run, row).with_suffix('.json')) for row, _ in reviewed},
                        evidence='User explicitly confirmed current annotations through per-image review flags or hash-bound batch declarations; import --approve requested.'))
    print(f'已复核 {len(reviewed)}/{len(records)}；剩余 {len(pending)} 张。未启动训练。', flush=True)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('export', 'status', 'import'))
    parser.add_argument('--run', type=Path, default=DEFAULT_RUN)
    parser.add_argument('--approve', action='store_true', help='仅全部图片逐张复核后，明确确认当前标签版本；不启动训练')
    args = parser.parse_args()
    run = args.run.resolve()
    if args.approve and args.action != 'import':
        parser.error('--approve 仅能与 import 一起使用')
    if args.action == 'export':
        export(run)
    elif args.action == 'status':
        records, reviewed, pending = collect_reviewed(run)
        print(json.dumps(dict(total=len(records), reviewed=len(reviewed), remaining=len(pending)), ensure_ascii=False))
    else:
        import_review(run, args.approve)


if __name__ == '__main__':
    main()
