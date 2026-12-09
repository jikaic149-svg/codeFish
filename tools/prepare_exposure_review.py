"""Hand uncertain/latest-video frames to the existing human annotation workflow."""
import argparse
from collections import Counter
import json
from pathlib import Path
import shutil

from prepare_incremental_yolo import ROOT, digest, write_json
from label_incremental_yolo import export, workspace_image

SOURCE = ROOT / 'vision/experiments/fish_body_yolo/runs/exposure-20261209-092112'
TARGET = ROOT / 'vision/experiments/fish_body_yolo/runs/exposure-20261209-manual-review'


def iou(a, b):
    intersection = max(0., min(a[2], b[2])-max(a[0], b[0])) * max(0., min(a[3], b[3])-max(a[1], b[1]))
    union = (a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-intersection
    return intersection/union if union > 0 else 0.


def reasons(row, width, height, confidence):
    raw = row['predictions']['none']
    result = []
    if not raw:
        result.append('漏框：请补画完整鱼体框；确实不可辨认时不要猜框')
    elif len(raw) > 1:
        result.append('多框：请核对并只保留一条真实机器鱼')
    if raw:
        selected = max(raw, key=lambda box: box[4])
        if selected[4] < confidence:
            result.append('低置信度：请核对是否框全鱼鳍和尾部')
        if min(selected[0], selected[1], width-selected[2], height-selected[3]) < 10:
            result.append('贴边：只框画面内实际可见的鱼体')
        if any(not boxes or max(iou(selected, box) for box in boxes) < .5
               for mode, boxes in row['predictions'].items() if mode != 'none'):
            result.append('预处理结果不一致：请核对反光或定位误差')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--confidence', type=float, default=.55)
    parser.add_argument('--target', type=Path, default=TARGET)
    args = parser.parse_args()
    if not 0 < args.confidence < 1:
        parser.error('confidence must be between 0 and 1')
    assert iou([0, 0, 10, 10], [0, 0, 10, 10]) == 1.
    assert reasons(dict(predictions={'none': []}), 640, 480, .55)
    scan = json.loads((SOURCE / 'summary.json').read_text(encoding='utf-8'))
    records = {row['frame']: row for row in json.loads((SOURCE / 'review/candidates.json').read_text(encoding='utf-8'))}
    predictions = json.loads((SOURCE / 'predictions.json').read_text(encoding='utf-8'))
    target = args.target.resolve()
    target.mkdir(parents=True, exist_ok=False)
    selected = []
    for row in predictions:
        why = reasons(row, scan['source_metadata']['width'], scan['source_metadata']['height'], args.confidence)
        if not why:
            continue
        old = records[row['frame']]
        priority = 0 if not row['predictions']['none'] else 1 if len(row['predictions']['none']) > 1 else 2
        name = f'p{priority}_f{row["frame"]:06d}'
        image = target / 'review/pending/images/hard_cases' / (name+'.jpg')
        label = target / 'review/pending/labels/hard_cases' / (name+'.txt')
        image.parent.mkdir(parents=True, exist_ok=True)
        label.parent.mkdir(parents=True, exist_ok=True)
        if digest(SOURCE / old['image']) != old['image_sha256']:
            raise ValueError('Original sample changed')
        shutil.copy2(SOURCE / old['image'], image)
        shutil.copy2(SOURCE / old['label'], label)
        record = dict(old, id=name, role='hard_cases', original_record_id=old['id'],
                      image=image.relative_to(target).as_posix(),
                      label=label.relative_to(target).as_posix(),
                      review_reasons=why, split='unassigned_single_recording')
        selected.append(record)
    selected.sort(key=lambda record: record['id'])
    write_json(target / 'review/candidates.json', selected)
    export(target)
    for record in selected:
        label = workspace_image(target, record).with_suffix('.json')
        native = json.loads(label.read_text(encoding='utf-8'))
        native['description'] += '\n' + '；'.join(record['review_reasons'])
        write_json(label, native)
    counts = dict(Counter(record['id'].split('_')[0] for record in selected))
    summary = dict(total=len(selected), priorities=counts, source=str(SOURCE), confidence_cutoff=args.confidence,
                   confirmed_by_user=False, training_started=False,
                   instruction='Draw one complete fish including fins/tail, mark 已复核 and save. Do not label reflections. If unreadable, leave unchecked and tell the assistant to exclude it. No arbitrary negative labels or automatic approval.')
    write_json(target / 'review/selection.json', summary)
    note = '# 最新录像人工难例标注\n\n'
    note += f'共 {len(selected)} 张，先显示漏框，再显示多框，最后显示低置信度、贴边或预处理不一致的帧。\n\n'
    note += '双击工程 `tools/label_exposure.cmd`。每张只保留一条完整机器鱼，包含鱼鳍和尾部，不框反光；检查后勾选“已复核”并保存。看不清时不要猜框，保持未复核并告诉助手排除。\n\n'
    note += '完成后告诉助手“难例标好了”。不会自动生成用户审批或启动训练；同一条录像的样本不会随机混入不同数据集合。\n'
    (target / 'README.md').write_text(note, encoding='utf-8')
    print(json.dumps(summary, ensure_ascii=False, indent=2), flush=True)


if __name__ == '__main__':
    main()
