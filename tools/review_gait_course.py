"""Сравнить две записи T (course_*.json или evidence.zip) без запуска UE."""
import json
import math
from pathlib import Path
import sys
import zipfile


def read_course(path):
    path = Path(path)
    if path.suffix.lower() == '.zip':
        with zipfile.ZipFile(path) as z:
            name, = [s for s in z.namelist() if s.startswith('Rate101/course_') and s.endswith('.json')]
            return json.loads(z.read(name))
    return json.loads(path.read_bytes())


def starts(data, road=False):
    """Только первый прогон. Повторное развёртывание проверяет перезапуск стенда."""
    assert data['passed'] and data['finalPIE'] is False and 'error' not in data
    rows = [r for r in data['samples'] if r[0] == 1 and (not road or r[2] > 2660.)]
    beats = [r for i, r in enumerate(rows) if r[5] >= 0 and (not i or rows[i-1][5] != r[5])]
    if road:
        assert beats and all(r[5] in (0, 2, 4, 6) and r[6] == 9 for r in beats)
        assert all(a[5] != b[5] for a, b in zip(beats, beats[1:]))
    return beats


def stationary_spans(data):
    """Интервалы между одинаковыми замерами центра без переноса, не время расчёта плана."""
    spans = []
    first = None
    for row in data['samples']:
        if row[0] != 1:
            break
        if row[5] >= 0:
            first = None
        elif first is None or math.dist(first[2:5], row[2:5]) >= .0001:
            first = row
        elif row[1] > first[1]:
            if not spans or spans[-1]['at'] != first[1]:
                spans.append(dict(x=round(first[2], 2), at=first[1]))
            spans[-1]['seconds'] = round(row[1]-first[1], 3)
    return spans


def align_road(before, after, radius=math.inf):
    """Самая длинная общая подпоследовательность, затем минимум суммы расстояний."""
    # Ритм циклический: жадный выбор первого длинного совпадения может
    # сдвинуть сопоставление на целый цикл. Для каждого префикса храним
    # (число совпадений, минус суммарное расстояние) и направление возврата.
    scores = [(0, 0.)] * (1 + len(after))
    links = []
    for a in before:
        line = [(0, 0.)]
        path = bytearray(len(after))
        for j, b in enumerate(after):
            above, left = scores[j+1], line[-1]
            best = max(above, left)
            path[j] = int(left > above)
            if a[5] == b[5] and (distance := math.dist(a[2:5], b[2:5])) <= radius:
                same = (scores[j][0]+1, scores[j][1]-distance)
                if same > best:
                    best = same
                    path[j] = 2
            line.append(best)
        links.append(path)
        scores = line
    i, j = len(before)-1, len(after)-1
    pairs = []
    while i >= 0 and j >= 0:
        move = links[i][j]
        if move == 2:
            pairs.append((i, j, math.dist(before[i][2:5], after[j][2:5])))
        if move != 1:
            i -= 1
        if move != 0:
            j -= 1
    pairs.reverse()
    assert len(pairs) == scores[-1][0]
    return pairs


def compare_road(reference, current):
    assert reference['runs'][0]['events'] == current['runs'][0]['events']
    before, after = starts(reference, True), starts(current, True)
    pairs = align_road(before, after, 32.)
    changes = []

    def locations(rows):
        return [[round(r[2], 2), round(r[3], 2), r[5]] for r in rows]

    a = c = 0
    for b, d, _ in pairs + [(len(before), len(after), 0.)]:
        if b != a or d != c:
            changes.append(dict(reference=locations(before[a:b]), current=locations(after[c:d])))
        a, c = b+1, d+1
    return dict(roadSwings=len(after), oldRoadSwings=len(before), matched=len(pairs),
                orderOnly=len(align_road(before, after)), changes=changes,
                referenceHolds=stationary_spans(reference),
                meanCm=sum(p[2] for p in pairs)/len(pairs) if pairs else None,
                maxCm=max((p[2] for p in pairs), default=None))


def review_beats(data):
    run = data['runs'][0]
    beats = run['beats']
    sample = starts(data)
    assert run['swings'] == len(beats) == len(sample)
    assert all(r[5] in b['slots'] and len(b['slots']) in (1, 2) for r, b in zip(sample, beats))
    assert [b['slots'] for b in beats if len(b['slots']) == 2] == [p['slots'] for p in run['pairs']]
    assert run['limbs'] == sum(len(b['slots']) for b in beats)
    planned = [b for b in beats if not b['rescue']]
    rescue = [b for b in beats if b['rescue']]
    assert all(not set(a['slots']).intersection(b['slots']) for a, b in zip(planned, planned[1:]))
    assert len(rescue) <= 1 and all(b['slots'] == [0] and 'replant' in run['events'] for b in rescue)
    # При втягивании или первом выходе из гнезда нет двух отпечатков.
    # Не приписывать таким переносам нулевую длину.
    sections = []
    limits = [0, 2000, 2840, 3200, 4100, 4900, 5300, 6800, 9600, 21000]
    for lo, hi in zip(limits, limits[1:]):
        group = [b for b in beats if lo <= b['x'] < hi]
        moves = [v for b in group if not b['rescue'] for v in b['displacement'].values()]
        sections.append(dict(start=lo, end=hi, beats=len(group), limbs=sum(len(b['slots']) for b in group),
                             measured=len(moves), minMoveCm=min(moves, default=None), under1cm=sum(m < 1. for m in moves)))
    return dict(pairedBeats=len(run['pairs']), start=run['start'], rescue=rescue, sections=sections,
                centerHolds=stationary_spans(data))


if __name__ == '__main__':
    if len(sys.argv) != 3:
        sys.exit('python tools/review_gait_course.py <эталон> <новая запись>')
    old, new = map(read_course, sys.argv[1:])
    print(json.dumps({**review_beats(new), **compare_road(old, new)}, indent=2))
