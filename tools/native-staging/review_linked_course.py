"""Сравнение записей bare/course из check_linked_gait.py на первых 206 м T."""
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import re
import sys


# Индекс следующего желания на выходе с каждого из 13 участков.
EXITS = (1, 2, 5, 6, 8, 13, 16, 21, 22, 23, 24, 25, 26)


def compare_swings(reference, data):
    """Сопоставить отрывы внутри участков. Не путать отсутствие взмаха с неподвижной стойкой."""
    assert reference['case'] == data['case'] and data['case'] in ('bare', 'course')

    def collect(record):
        rows = record['rows']
        assert not rows[0][7] and not rows[-1][7]
        sections = {end: dict(lifts=[], freeWorld=0., freeIntegrated=0.) for end in EXITS}
        bounds = iter(EXITS)
        end = next(bounds)
        for a, b in zip(rows, rows[1:]):
            if a[10] == end:
                end = next(bounds)
            assert a[10] < end and 0. < b[0]-a[0] <= .25
            section = sections[end]
            if not a[7]:
                section['freeWorld'] += b[0]-a[0]
                section['freeIntegrated'] += b[1]-a[1]
            if b[7] and a[7] != b[7]:
                assert a[10] == b[10]
                section['lifts'].append(b)
        assert sum(len(v['lifts']) for v in sections.values()) == record['swings']
        return sections

    old, new = collect(reference), collect(data)
    result = []
    for end in EXITS:
        a, b = old[end], new[end]
        before, after = a.pop('lifts'), b.pop('lifts')
        # Порядок, номер желания, опоры и способ движения берём из
        # наблюдателя, без привязки к числу проб или длине расписания.
        distances = [math.dist(l[2], r[2]) for l, r in zip(before, after) if l[7:] == r[7:]]
        result.append(dict(through=end, priorSwings=len(before), swings=len(after),
                           matched=len(distances), maxMatchedCm=max(distances, default=None),
                           prior=a, current=b))
    return result


def frame_sections(stream, route):
    """Привязать интервалы TickGaits к 13 участкам, в том числе у ворот без Gait frame."""
    assert route['fps'] == 8 and tuple(p['through'] for p in route['costs']) == EXITS
    sections = iter(route['costs'])
    section = next(sections)
    keys = ('interval', 'worldTail', 'frameTail', 'boundary', 'preWorld', 'actors', 'drive',
            'surface', 'choice', 'forecast', 'handoff')
    parts = []
    count = 0
    start = section['begin']
    peak = route['lagWindow']['peak']['world']
    at_lag = None
    for sample in csv.DictReader(stream):
        t = float(sample['world'])
        if t < start:
            continue
        if t >= route['costs'][-1]['end']:
            break
        assert t == start+count/8.
        frame = int(sample['frame'])
        tick = int(sample.get('tick', frame))
        if count:
            assert tick == previous_tick+1 and frame > previous
        previous_tick, previous = tick, frame
        count += 1
        if t == section['end']:
            section = next(sections)
        if t == section['begin']:
            part = dict(through=section['through'], frames=0, over100=0, ms=dict.fromkeys(keys, 0.))
            parts.append(part)
        assert section['begin'] <= t < section['end']
        row = {k: float(sample[k]) for k in keys}
        part['frames'] += 1
        part['over100'] += row['interval'] > 100.
        for k, v in row.items():
            part['ms'][k] += v
        point = dict(frame=frame, world=t, **row)
        if part['frames'] == 1 or row['interval'] > part['longest']['interval']:
            part['longest'] = point
        if t == section['peakWorld']:
            assert abs(row['surface']-section['surfaceMs']['maximum']) < .00002
            part['peakSurface'] = point
        if t == peak:
            at_lag = dict(through=section['through'], **point)
    metrics = route['series']['metrics']
    assert count == metrics['interval']['count'] == 8*route['total']['seconds']
    assert sum(p['over100'] for p in parts) == metrics['interval']['over100']
    for p, s in zip(parts, route['costs'], strict=True):
        assert p['frames'] == 8*(s['end']-s['begin']) and 'peakSurface' in p
    for k in keys:
        assert math.isclose(math.fsum(p['ms'][k] for p in parts), count*metrics[k]['mean'], abs_tol=1.e-6)
    # Последняя команда уже за пределами полуоткрытого интервала.
    assert (at_lag is None) == (peak == section['end'])
    return dict(parts=parts, atSampledLag=at_lag)


def lag_window(rows, period):
    """Пик отставания и ближайшие выборки с отставанием не больше одного кадра."""
    world, physical = rows[0][:2]

    def lag(r):
        return (r[0]-world)-(r[1]-physical)

    def mark(r):
        return dict(world=r[0], integrated=r[1], lag=lag(r), center=r[2], moving=r[7],
                    grips=r[8], method=r[9], goal=r[10]+1)

    peak = max(range(len(rows)), key=lambda i: lag(rows[i]))
    result = dict(peak=mark(rows[peak]), period=period)
    if result['peak']['lag'] > period:
        before = next(i for i in range(peak-1, -1, -1) if lag(rows[i]) <= period)
        result['before'] = mark(rows[before])
        for i in range(peak+1, len(rows)):
            if lag(rows[i]) <= period:
                result['after'] = mark(rows[i])
                break
    return result


def held_intervals(rows, exits=EXITS, *, play=None):
    """Соседние выборки с тем же центром и опорами, без переноса и поступательной скорости."""
    parts = []
    start = None
    for left, right in zip(rows, rows[1:]):
        if not parts or left[10] == parts[-1]['through']:
            parts.append(dict(through=exits[len(parts)], world=0., integrated=0., longest=0.,
                              count=0, initial={}))
            start = None
        part = parts[-1]
        goal = str(left[10]+1)
        if goal not in part['initial']:
            entry = left
            part['initial'][goal] = dict(begin=left[0], world=0., integrated=0.)
        first = part['initial'][goal]
        if (left[7] or right[7] or not left[8] or left[8] != right[8] or
                math.dist(left[2], right[2]) >= 1.e-5 or
                any(math.hypot(*row[j]) >= .0001 for row in (left, right) for j in (3, 4))):
            start = None
            continue
        if start is None:
            start = left
            part['count'] += 1
        part['world'] += right[0]-left[0]
        part['integrated'] += right[1]-left[1]
        if start[0] <= first['begin']:
            first.update(world=right[0]-entry[0], integrated=right[1]-entry[1])
        duration = right[0]-start[0]
        if duration > part['longest']:
            part.update(longest=duration, begin=start[0], end=right[0], position=start[2], grips=start[8])
    assert tuple(p['through'] for p in parts) == exits
    if play is not None:
        # Синхронный поиск может занимать секунды именно в первом кадре
        # движения. Отдельно измерять до последней неподвижной строки
        # и до первой после неё. У ворот нет замеров Surface на каждом тике.
        following = {a[0]: b[0] for a, b in zip(rows, rows[1:])}
        windows = [w for p in parts for w in p['initial'].values()]
        needed = set()
        for w in windows:
            last = w['begin']+w['world']
            needed.update((w['begin'], last))
            if last in following:
                w['nextWorld'] = following[last]
                needed.add(w['nextWorld'])
        stamps = {}
        for ts, world in re.findall(r'^\[([^\]]+)\]\[ *\d+\]LogTemp: Verbose: Gait frame (\S+) surface ',
                                    play, re.MULTILINE):
            t = float(world)
            if t in needed:
                assert t not in stamps
                stamps[t] = datetime.strptime(ts, '%Y.%m.%d-%H.%M.%S:%f')
        for w in windows:
            first = w['begin']
            for key, t in (('wall', first+w['world']), ('nextWall', w.get('nextWorld'))):
                if first in stamps and t in stamps:
                    w[key] = (stamps[t]-stamps[first]).total_seconds()
                    assert w[key] >= 0.
    return parts


def review(data, reference=None, *, play=None):
    """Сверить границы по строкам смены цели, независимо от таблицы goals."""
    assert data['case'] in ('bare', 'course') and data['passed'] and not data['finalPIE']
    assert not data['repeats'] and not data['worstDelay'] and data['slip'] < .01
    assert data['rate'] <= 3500.01 and data['fieldPeak'] <= 6820.80001
    if data['case'] == 'bare':
        assert data['fieldPeak'] == 0.
    rows = data['rows']
    # Сохраняются не все кадры, но обязательно каждая смена цели и взмаха.
    assert rows[-1] == data['finish']
    assert data['coupled'] == data['frames'] == 1+8*(rows[-1][0]-rows[0][0])
    marks = []
    beats = transfers = 0
    error = lead = 0.
    previous = None
    for row in rows:
        world, elapsed, position, speed, system, coupled, field, flying, planted, _, index = row
        assert all(map(math.isfinite, (world, elapsed, *position, *speed, *system, field)))
        assert coupled and 0. <= field <= data['fieldPeak']
        slots = flying + planted
        assert len(set(slots)) == len(slots) and set(slots).issubset(range(8)), row
        offset = (world-rows[0][0])-(elapsed-rows[0][1])
        lead = max(lead, -offset)
        if previous is not None:
            assert world > previous[0] and elapsed >= previous[1]-1.e-8
            if flying and flying != previous[7]:
                beats += 1
                transfers += len(set(flying).difference(previous[7]))
        if previous is None or index != previous[10]:
            assert index == len(marks) and not flying and len(planted) >= 3, row
            assert data['goals'][str(index)] == [world, position]
            expected = 20. if index == 1 or index >= 22 else 0.
            assert math.dist(speed, (expected, 0., 0.)) < .001, row
            if reference is not None:
                error = max(error, math.dist(reference[str(index)][1], position))
                assert error <= .1, row
            marks.append((world, elapsed, beats, transfers))
        previous = row
    assert len(marks) == len(data['goals']) == 27 and beats == data['swings']
    assert lead < .0001, ('расход будущего времени, с', lead)
    assert math.dist(rows[0][2], (0., 0., 0.)) <= .1
    assert math.dist(rows[-1][2], (20600., 0., 0.)) <= .1

    def between(first, last):
        dt, physical, swings, limbs = (b-a for a, b in zip(marks[first], marks[last]))
        return dict(through=last, seconds=dt, integrated=physical, swings=swings, transfers=limbs)

    window = lag_window(rows, 1./8.)
    return dict(case=data['case'], fps=8, maxMarkerDeltaCm=error if reference is not None else None,
                maxSampledLag=window['peak']['lag'], lagGoalIndex=window['peak']['goal']-1,
                lagWindow=window, maxSampledLead=lead, finishLag=offset,
                held=held_intervals(rows, play=play),
                total=between(0, 26), parts=[between(a, b) for a, b in zip((0, *EXITS), EXITS)])


if __name__ == '__main__':
    if not sys.argv[1:]:
        raise SystemExit('Укажите отчёт-эталон и сравниваемые записи bare/course при 8 Гц.')
    reference = None
    baselines = {}
    for path in map(Path, sys.argv[1:]):
        data = json.loads(path.read_bytes())
        trace = path.parent.parent/(path.stem+'.verbose')
        play = None
        if trace.is_file():
            _, begin, play = trace.read_text(encoding='utf8', errors='replace').partition(
                'UWorldPartition::PostDuplicatePIE started')
            assert begin
        report = review(data, reference, play=play)
        previous = baselines.setdefault(data['case'], data)
        if previous is not data:
            report['swingComparison'] = compare_swings(previous, data)
        print(json.dumps(dict(report=path.name, **report), ensure_ascii=False))
        if reference is None:
            reference = data['goals']
