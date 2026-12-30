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


def quartet(data, *, mixed=False):
    """Сверить покадровые счётчики 4+4 с сохранёнными позами обычной ходьбы."""
    roles = data['quartet']
    observed = dict(stance=0, swing=0, transition=0)
    rows = data['rows']
    for i, row in enumerate(rows):
        if row[9] != 'Walk':
            continue
        free, held = row[7:9]
        if sorted(free+held) != [0, 2, 4, 6]:
            # После смены поверхности допустима неподвижная стойка другой
            # четвёрки. Её нельзя засчитывать в движение на нижних лапах.
            assert 0 < i < len(rows)-1 and not free, row
            assert rows[i-1][9] == rows[i+1][9] == 'Climb' and rows[i-1][8] == held, row
            assert len(set(held)) == len(held) == 4 and math.hypot(*row[3]) <= .001, row
            observed['transition'] += 1
        else:
            assert len(free) <= 1, row
            observed['swing' if free else 'stance'] += 1
    assert observed['swing'] and observed['stance']
    assert all(observed[key] <= roles[key] for key in observed)
    assert observed['transition'] == roles['transition']
    checked = sum(roles[key] for key in observed)
    assert checked <= data['coupled'] == data['frames']
    if data['case'] in ('bare', 'course') or mixed:
        # Полные записи и пробы стыков идут с шагом 1/8 с и содержат каждую смену метода.
        # Если пропущен кадр, метод и перенос в нём такие же, как в начале интервала.
        for a, b in zip(rows, rows[1:]):
            frames = 8*(b[0]-a[0])
            assert frames in (1, 2)
            if a[9] == 'Walk' and frames == 2:
                assert sorted(a[7]+a[8]) == [0, 2, 4, 6], a
                observed['swing' if a[7] else 'stance'] += 1
        assert all(observed[key] == roles[key] for key in observed)
    assert roles['swing'] <= roles['moving'] <= checked-roles['transition']
    assert roles['minHeld'] == 3 and roles['reserveReaction'] == 0.
    if not mixed and data['case'] not in ('bare', 'course', 'walklink'):
        assert checked == data['frames'] and not roles['transition']
    return dict(roles, checked=checked)


def replants(rows, play=None):
    """Не путать смену желания с разрешением повторно оторвать ту же кисть."""
    previous = set(rows[0][7])
    result = []
    for a, b in zip(rows, rows[1:]):
        lifted = set(b[7])-set(a[7])
        if not lifted:
            continue
        if b[9] == 'Walk':
            for slot in sorted(lifted & previous):
                result.append(dict(slot=slot, goal=b[10]+1, cm=b[2][0], world=b[0]))
        previous = lifted
    if play is not None:
        logged = re.findall(r'Beholder replanted slot (\d+) by ', play)
        assert [x['slot'] for x in result] == list(map(int, logged)), (result, logged)
    return result


def walking(rows, *, include_terrain=False):
    """Продвижение по X за всё время Walk. Отдельная сверка с подъёмами добавляет Terrain."""
    def section():
        return dict(world=0., integrated=0., metres=0., swingMetres=0., lateralMetres=0.,
                    transfers=0, stationary=0.,
                    swinging=0., stillSwing=0., movingOnSupports=0., peakForward=0., minPlanted=8)

    total = section()
    goals = {}
    for a, b in zip(rows, rows[1:]):
        if a[9] != 'Walk' and not (include_terrain and a[9] == 'Terrain'):
            continue
        world, elapsed = b[0]-a[0], b[1]-a[1]
        assert world > 0. and elapsed >= -1.e-8
        # Обходы и возвраты не добавляют фиктивных метров к пройденной трассе.
        progress = (b[2][0]-a[2][0])*.01
        lateral = abs(b[2][1]-a[2][1])*.01
        transfers = len(set(b[7])-set(a[7]))
        still = math.hypot(*a[3]) < .001
        key = str(a[10])
        if key not in goals:
            goals[key] = section()
        for part in (total, goals[key]):
            part['world'] += world
            part['integrated'] += elapsed
            part['metres'] += progress
            part['lateralMetres'] += lateral
            part['transfers'] += transfers
            part['minPlanted'] = min(part['minPlanted'], len(a[8]))
            part['peakForward'] = max(part['peakForward'], a[3][0]*.01)
            # Время с кистью в воздухе может включать неподвижный корпус.
            if a[7]:
                part['swinging'] += world
                part['swingMetres'] += progress
                if still:
                    part['stillSwing'] += world
            elif not still:
                part['movingOnSupports'] += world
            if still:
                part['stationary'] += world
    for part in (total, *goals.values()):
        assert math.isclose(part['world'], part['swinging'] + part['movingOnSupports']
                            + (part['stationary'] - part['stillSwing']), abs_tol=1.e-7)
        part['mps'] = part['metres']/part['world'] if part['world'] else None
    return dict(total=total, goals=goals)


def crossing(rows, goal, x):
    """Считать обе шкалы времени в одной точке между сохранёнными позами."""
    for a, b in zip(rows, rows[1:]):
        if a[10] == goal and a[2][0] <= x < b[2][0]:
            u = (x-a[2][0])/(b[2][0]-a[2][0])
            return tuple(a[k]+u*(b[k]-a[k]) for k in (0, 1))
    raise ValueError(f'Нет пересечения X={x} на пути к цели {goal+1}')


def straight(rows):
    """Середина первой прямой без поля: фиксированные границы и полные циклы отрыва."""
    end = next(i for i, r in enumerate(rows) if r[10] == 1)
    path = rows[:end+1]
    assert abs(path[0][2][0]) < .1 and abs(path[-1][2][0]-2000.) < .1
    assert all(r[9] == 'Walk' and not r[6] and len(r[7]) <= 1 and
               sorted(r[7]+r[8]) == [0, 2, 4, 6] for r in path)
    assert all(b[2][0] >= a[2][0]-.001 for a, b in zip(path, path[1:]))
    begin, finish = (crossing(path, 0, x) for x in (500., 1500.))
    world, integrated = (b-a for a, b in zip(begin, finish))
    entry = [begin[k]-path[0][k] for k in (0, 1)]
    exit_time = [path[-1][k]-finish[k] for k in (0, 1)]
    assert min(*entry, world, integrated, *exit_time) > 0.
    lifts = [i for i, b in enumerate(path) if i and begin[0] <= b[0] < finish[0]
             and b[7] and path[i-1][7] != b[7]]
    cycles = []
    for i in range(0, len(lifts)-4, 4):
        cycle = path[lifts[i]:lifts[i+4]+1]
        a, b = cycle[0], cycle[-1]
        order = [path[j][7][0] for j in lifts[i:i+4]]
        assert sorted(order) == [0, 2, 4, 6] and a[7] == b[7] == [order[0]]
        part = walking(cycle)['total']
        assert part['transfers'] == 4 and part['minPlanted'] == 3
        cycles.append(dict(order=order, startCm=a[2][0], endCm=b[2][0],
                           startWorld=a[0]-path[0][0], world=b[0]-a[0], integrated=b[1]-a[1],
                           swinging=part['swinging'], swingMetres=part['swingMetres'],
                           movingOnSupports=part['movingOnSupports'],
                           stationary=part['stationary'], stillSwing=part['stillSwing']))
    middle = [r[3][0]*.01 for r in path if begin[0] <= r[0] < finish[0]]
    assert cycles
    return dict(startCm=500., endCm=1500., world=world, integrated=integrated, mps=10./world,
                entry=entry[0], entryIntegrated=entry[1], exit=exit_time[0],
                exitIntegrated=exit_time[1], minForward=min(middle), peakForward=max(middle), cycles=cycles)


def low_steps(rows):
    """На T отделить сами ступени от разгона на входе и торможения в конце."""
    start, end = 2104., 2748.
    world, integrated = (b-a for a, b in zip(crossing(rows, 1, start), crossing(rows, 1, end)))
    assert world > 0. and integrated > 0.
    window = [r for r in rows if r[10] == 1 and start <= r[2][0] <= end]
    return dict(startCm=start, endCm=end, world=world, integrated=integrated,
                mps=(end-start)*.01/world, samples=len(window),
                stops=sum(math.hypot(*r[3]) < .001 for r in window),
                minForward=min(r[3][0] for r in window)*.01)


def ground_exits(rows):
    """Сопоставить выход с подвеса и весь первый подъём независимо от границы Walk/Terrain."""
    def section(first, last):
        path = rows[first:last+1]
        a, b = path[0], path[-1]
        assert not a[7] and not b[7] and a[8] == b[8] == [0, 2, 4, 6]
        order = []
        methods = []
        for left, right in zip(path, path[1:]):
            assert left[10] == a[10] and left[9] in ('Walk', 'Terrain'), left
            assert len(left[7]) <= 1 and sorted(left[7]+left[8]) == a[8], left
            if not methods or methods[-1]['method'] != left[9]:
                methods.append(dict(method=left[9], startCm=left[2][0], world=0.))
            methods[-1]['world'] += right[0]-left[0]
            order.extend(k for k in right[7] if k not in left[7])
        return dict(startCm=a[2][0], endCm=b[2][0], world=b[0]-a[0], integrated=b[1]-a[1],
                    transfers=len(order), order=order, methods=methods)

    # Первое Walk шестого желания ещё на ближнем берегу. Отсчёт
    # начинается только после последнего возврата с подвеса.
    end = next(i for i, r in enumerate(rows) if r[10] == 6)
    start = max(i for i, r in enumerate(rows[:end]) if r[10] == 5 and r[9] != 'Walk')+1
    assert rows[start][10] == 5 and math.hypot(*rows[start][3]) < .001
    shore = section(start, end)
    rise = section(*(next(i for i, r in enumerate(rows) if r[10] == k) for k in (22, 23)))
    return dict(shore=shore, rise=rise, walkAndTerrain=walking(rows, include_terrain=True)['total'])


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
    roles = {}
    if 'quartet' in data:
        roles.update(quartet=quartet(data), groundExits=ground_exits(rows), replants=replants(rows, play))
        assert [(v['goal'], v['slot']) for v in roles['replants']] == [(8, 0)]
        if data['case'] == 'bare':
            roles['straight'] = straight(rows)
    return dict(case=data['case'], fps=8, maxMarkerDeltaCm=error if reference is not None else None,
                maxSampledLag=window['peak']['lag'], lagGoalIndex=window['peak']['goal']-1,
                lagWindow=window, maxSampledLead=lead, finishLag=offset,
                held=held_intervals(rows, play=play), walking=walking(rows), lowSteps=low_steps(rows),
                total=between(0, 26), parts=[between(a, b) for a, b in zip((0, *EXITS), EXITS)], **roles)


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
