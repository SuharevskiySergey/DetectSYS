"""Времена прогноза и сравнение вариантов шага по отчёту и полному журналу PIE."""
from collections import Counter, deque
from bisect import bisect_left
from datetime import datetime
from itertools import groupby, islice
import csv
import json
import math
from pathlib import Path
import re
import sys


def distribution(samples):
    values = sorted(samples)
    assert values and all(math.isfinite(x) and x >= 0. for x in values)
    return dict(count=len(values), mean=math.fsum(values)/len(values),
                p95=values[math.ceil(.95*len(values))-1], maximum=values[-1],
                over100=sum(v > 100. for v in values), over500=sum(v > 500. for v in values))


def stage_report(play, begin, end):
    """Только зарегистрированные интервалы TickGaits. GC и профили вложены, суммировать их нельзя."""
    columns = 'worldTail frameTail boundary preWorld actors drive gc surface choice forecast'.split()
    pattern = r'Gait stages ([\d.]+) interval ([\d.]+)'+''.join(rf' {k} ([\d.]+)' for k in columns)
    samples = []
    for m in re.finditer(pattern, play):
        row = dict(zip(['world', 'interval']+columns, map(float, m.groups()), strict=True))
        assert abs(row['interval']-sum(row[k] for k in columns[:6])) <= .004
        if begin <= row['world'] <= end:
            row['longest'] = max(columns[:6], key=row.get)
            samples.append(row)
    events = [row for row in samples if row['interval'] > 100.]
    choices = [row['choice'] for row in samples if row['choice'] > .1]
    stats = dict(over100=len(events), over500=sum(row['interval'] > 500. for row in events),
                 longest=dict(Counter(row['longest'] for row in events)), slow=events)
    if choices:
        stats['choiceAbovePointOneMs'] = distribution(choices)
    return stats


def slate_parts(ms, same, following):
    """От одного post-tick Slate до следующего, без двойного учёта хвоста кадра."""
    # OnWorldTickEnd < Slate < OnEndFrame. В CSV строка n начинается
    # с хвоста мира n-1, поэтому хвост мира n берём из строки n+1.
    result = {key: same[key] for key in ('boundary', 'preWorld', 'actors', 'drive')}
    result['worldTail'] = following['worldTail']
    rest = ms-math.fsum(result.values())
    # Вложенный вызов Slate или пропуск не позволяет разложить интервал.
    # Оставить исходные замеры, не приписывать расхождение отрисовке.
    if not 0. <= rest <= same['frameTail']+following['frameTail']:
        return None
    result['outsideWorld'] = rest
    # Точного времени Slate внутри frameTail нет. Даже если весь следующий
    # хвост попал в интервал, остаток пришёлся на конец предыдущего кадра.
    return dict(result, longest=max(result, key=result.get),
                afterPreviousSlateMin=max(0., rest-following['frameTail']),
                beforeCurrentSlateMin=max(0., rest-same['frameTail']))


def choice_runs(data, values):
    """Серия соседних тиков T с выбором после PlanSurface, включая ожидание ответа."""
    # Для T проверена сплошная запись CSV при 8 Гц. Наблюдатель поз
    # пишет реже, поэтому границы измерения физики указываем отдельно.
    origin = data['goals']['0'][0]
    rows = iter(data['rows'])
    row = next(rows)
    result = []
    for active, group in groupby(range(len(values['choice'])), lambda i: values['choice'][i] > 0.):
        if not active:
            continue
        indices = list(group)
        if len(indices) == 1:
            continue
        first, stop = indices[0], indices[-1]+1
        start, end = origin+first/8., origin+(stop-1)/8.
        while row is not None and row[0] < start:
            row = next(rows, None)
        poses = []
        while row is not None and row[0] <= end:
            poses.append(row)
            row = next(rows, None)
        run = dict(start=start, end=end, frames=len(indices), samples=len(poses),
                   choiceMs=distribution(values['choice'][first:stop]),
                   intervalMs=distribution(values['interval'][first:stop]),
                   wallMs=math.fsum(values['interval'][first:stop]))
        if poses:
            a, b = poses[0], poses[-1]
            run.update(first=a[0], last=b[0], goal=a[10]+1, center=a[2], grips=a[8],
                       driftCm=max(math.dist(p[2], a[2]) for p in poses),
                       sameGrips=all(p[8] == a[8] and not p[7] for p in poses),
                       world=b[0]-a[0], integrated=b[1]-a[1])
        result.append(run)
    return result


def frame_series(path, data, play):
    """Целый интервал между тиками, даже когда подробный LogTemp выключен."""
    assert data['series'] == path.stem+'.csv'
    road = data['case'] in ('bare', 'course')
    begin, end = (data['goals'][str(i)][0] for i in (0, 26)) if road else (data['rows'][0][0], data['rows'][-1][0])
    parts = 'worldTail frameTail boundary preWorld actors drive'.split()
    metrics = ['interval', *parts, 'gc', 'surface', 'choice', 'forecast', 'handoff', 'idle', 'actorWait']
    values = {k: [] for k in metrics}
    events, selection = [], []
    # Slate измеряет кадр в другой точке, чем TickGaits. Часть работы
    # после TickGaits войдёт в СЛЕДУЮЩИЙ интервал счётчика движения.
    ticks = data.get('frameTimes', [])
    callbacks = [(b[1]-a[1])*1000. for a, b in zip(ticks, ticks[1:])]
    peak = max(callbacks, default=0.)
    delays = []
    frames = dict(surface_frames(play)[0])
    previous = last_row = None
    outside, unpaired, skips = [], [], []
    with path.with_suffix('.csv').open(encoding='utf8', newline='') as stream:
        for entry in csv.DictReader(stream):
            t = float(entry['world'])
            if t < begin-1.e-7 or (t >= end if road else t > end+1.e-7):
                continue
            n = int(entry['frame'])
            # У старых сборок отдельного счётчика TickGaits не было.
            tick = int(entry.get('tick', n))
            if road:
                assert t == begin+len(values['interval'])/8.
            if previous:
                prev_tick, prev_frame, prev_time = previous
                assert prev_tick+1 == tick and prev_frame < n and prev_time < t, (previous, tick, n, t)
                if prev_frame+1 != n:
                    marker = f'Gait series gap {prev_frame} -> {n} tick {tick} world {entry["world"]} '
                    assert marker in play, marker
                    skips.append(dict(tick=tick, previous=prev_frame, frame=n, world=t))
            previous = tick, n, t
            row = {key: float(entry[key]) for key in metrics}
            assert abs(row['interval']-sum(row[k] for k in parts)) < .00005
            for k, value in row.items():
                if k != 'actorWait' or value >= 0.:
                    values[k].append(value)
            logged = frames.get(round(t, 6))
            if logged is not None:
                assert abs(row['surface']-logged) < .00002
            if row['interval'] > 100.:
                events.append(dict(row, frame=n, world=t, longest=max(parts, key=row.get)))
            i = len(values['interval'])-2  # В первой стойке отсчёта Slate ещё нет.
            if ticks and i >= 0:
                assert abs(ticks[i][0]-t) < 1.e-7
                if i >= 2:
                    portions = slate_parts(callbacks[i-2], last_row, row)
                    if portions:
                        outside.append(portions['outsideWorld'])
                    else:
                        unpaired.append(ticks[i-1][0])
                    if delays and abs(delays[-1]['world']-ticks[i-1][0]) < 1.e-7:
                        delays[-1].update(next=dict(row, longest=max(parts, key=row.get)), parts=portions)
                if i and (callbacks[i-1] > 100. or callbacks[i-1] == peak):
                    event = dict(frame=n, world=t, callbackMs=callbacks[i-1], worldMs=1000.*ticks[i][2],
                                 same=dict(row, longest=max(parts, key=row.get)))
                    if len(ticks[i]) == 4:
                        event['physicalMs'] = 1000.*(ticks[i][3]-ticks[i-1][3])
                    delays.append(event)
            last_row = row
            if row['choice'] > .1:
                selection.append(dict(world=t, ms=row['choice'], surface=row['surface']))
    total = len(values['interval'])
    if road:
        assert total == 8*(end-begin)
    if 'frameTimes' in data:
        assert total == data['frames'], (path, total, data['frames'])
        assert len(callbacks) == len(ticks)-1
        assert len(delays) == sum(v > 100. or v == peak for v in callbacks)
        assert len(outside)+len(unpaired) == max(0, len(callbacks)-1)
    stats = {k: distribution(samples) for k, samples in values.items() if samples}
    if outside:
        stats['slateOutsideWorld'] = distribution(outside)
    for k in ('surface', 'choice', 'forecast', 'handoff'):
        positive = [v for v in values[k] if v > 0.]
        if positive:
            stats[k+'Active'] = distribution(positive)
    assert len(events) == stats['interval']['over100']
    result = dict(metrics=stats, slow=events, choices=selection, slate=delays, unmatchedSlate=unpaired,
                  longest=dict(Counter(e['longest'] for e in events)))
    if skips:
        result['engineFrameGaps'] = skips
    if road:
        result['choiceRuns'] = choice_runs(data, values)
    return result


REACH_MARK = re.compile(r'Reach (crossing|node) (\d+) -> (\d+) join (\d+) exit (\d+) ahead ([01])')


def forecast_report(play):
    """Проверка обеих меток длинного шага. Учитывать и перескок двух меток за кадр."""
    nodes = Counter()
    examples = {}
    crossings = []
    surveys = []
    surveyed = None
    wish = 0
    for m in re.finditer(r'Wish (\d+) to |'+REACH_MARK.pattern+r'|Survey across wish (\d+) depth (\d+)', play):
        if m[1]:
            wish = int(m[1])
            if surveyed:
                assert surveyed['goal'] == wish and 'forecast 1' in play[m.end():play.index('\n', m.end())]
                surveys.append(surveyed)
                surveyed = None
            continue
        if m[8]:
            assert not surveyed and int(m[8]) == wish+1 and int(m[9]) > 1
            surveyed = dict(goal=int(m[8]), depth=int(m[9]))
            continue
        start, current, join, stop, ahead = map(int, m.groups()[2:7])
        assert start <= join <= stop and start <= current
        if m[2] == 'crossing':
            assert not ahead and join < current
        else:
            assert join == current
        name = f'{m[2]}-{"exit" if join == stop else "join"}-{"ahead" if ahead else "alone"}'
        nodes[name] += 1
        sample = dict(goal=wish, start=start, cursor=current, join=join, exit=stop)
        examples.setdefault(name, sample)
        if m[2] == 'crossing':
            crossings.append(sample)
    assert sum(nodes.values()) == play.count('Reach crossing ')+play.count('Reach node ')
    assert not surveyed and len(surveys) == play.count('Survey across wish ')
    depth = Counter()
    estimates = {}
    for m in re.finditer(r'Forecast depth (\d+) speed (\S+) poses (\d+) work (\S+) brake (\S+) at X=(\S+)', play):
        level, poses = int(m[1]), int(m[3])
        speed, work, brake, x = map(float, (m[2], m[4], m[5], m[6]))
        assert 2 <= level <= 10 and poses > 0 and min(speed, work, brake) >= 0.
        assert all(math.isfinite(v) for v in (speed, work, brake, x))
        depth[level] += 1
        estimates.setdefault(str(level), dict(x=x, speed=speed, poses=poses, work=work, brake=brake))
    assert sum(depth.values()) == play.count('Forecast depth ')
    grids = [dict(checked=int(n), total=int(total), early=bool(int(early)))
             for n, total, early in re.findall(r'Terrain grid verified (\d+)/(\d+) early (\d)', play)]
    assert all(0 < g['checked'] <= g['total'] for g in grids)
    return dict(nodes=dict(nodes), examples=examples, crossings=crossings, estimates=estimates,
                depthChanges={str(k): v for k, v in depth.items()}, surveys=surveys, grids=grids)


def surface_frames(play):
    """К какому кадру относится выбор захватов, в том числе на будущем берегу."""
    frames, slow = [], []
    choices = []
    # Номер кадра в префиксе UE циклический. Брать только сообщения
    # после предыдущего замера, не объединять одинаковые номера по всему PIE.
    for m in re.finditer(r'\[\s*(\d+)\]LogTemp: (?:Verbose: Gait frame ([\d.]+) surface ([\d.]+)'
                         r'|Display: Grip choice at X=(\S+) Y=\S+ Z=\S+ candidates (\d+))', play):
        frame, t, dt, x, count = m.groups()
        if x is not None:
            choices.append((frame, float(x), int(count)))
            continue
        t, dt = float(t), float(dt)
        frames.append((t, dt))
        if dt > 100.:
            slow.append(dict(world=t, ms=dt, gripChoices=[[p, n] for k, p, n in choices if k == frame]))
        choices.clear()
    assert len(frames) == play.count('Gait frame ') and all(a[0] < b[0] for a, b in zip(frames, frames[1:]))
    return frames, slow


def grip_windows(play):
    """Сравнивать только варианты одного входа, а не все появления координаты."""
    options, ready, windows = {}, {}, []
    for match in re.finditer(r'^\[([^\]]+)\]\[ *\d+\]LogTemp: (?:Verbose|Display): Grip '
                             r'(option|forecast discarded|forecast|choice) at (X=\S+ Y=\S+ Z=\S+) ([^\r\n]+)',
                             play, re.MULTILINE):
        stamp, kind, site, detail = match.groups()
        if kind == 'option':
            branch, order, breaks, changes, seconds = re.fullmatch(
                r'branch (\d+) order (\d+) breaks (\d+) changes (\d+) time ([\d.]+)', detail).groups()
            assert int(order) > 0 and float(seconds) > 0.
            options.setdefault(site, []).append((int(branch), int(breaks), int(changes), float(seconds)))
            continue
        if kind == 'forecast':
            ready[site] = datetime.strptime(stamp, '%Y.%m.%d-%H.%M.%S:%f')
            continue
        start = ready.pop(site, None)
        trials = options.pop(site, [])
        if kind != 'choice':
            continue
        count, refused, changes, seconds, forecasted = re.fullmatch(
            r'candidates (\d+) rejected (\d+) changes (\d+) time ([\d.]+)( forecast)?', detail).groups()
        assert 1 <= int(count) <= 4 and 0 <= int(refused) <= 8
        window = dict(site=site, candidates=int(count), rejected=int(refused), forecast=bool(forecasted),
                      changes=int(changes), seconds=float(seconds), logged=len(trials))
        if forecasted and start is not None:
            end = datetime.strptime(stamp, '%Y.%m.%d-%H.%M.%S:%f')
            window['marginWall'] = (end-start).total_seconds()
            assert end >= start
        # До перехватов две диагонали могут проверять один берег из разных
        # стоек. В журнале нет номера диагонали у проб выхода. Не объединять
        # такие группы, как и неполные группы при отключённом Verbose.
        if len(trials) == int(count):
            assert all(a[0] < b[0] for a, b in zip(trials, trials[1:])), (site, trials)
            best = min(row[1:] for row in trials)
            assert best[1] == int(changes) and abs(best[2]-float(seconds)) <= .001001, (site, trials, detail)
            window.update(breaks=best[0], fastest=min(row[3] for row in trials))
        windows.append(window)
    return windows


def forecast(play, handoff, first, frames=None):
    """Сроки по сообщениям Display видны и при отключённом Verbose на стенде 4."""
    assert play.count('Vine forecast at ') == play.count('Vine ready world ') == play.count('Brachiation at ') == 1
    start, ready, use = [play.index(k) for k in ('Vine forecast at ', 'Vine ready world ', 'Brachiation at ')]
    assert start < ready < use and 'Vine late' not in play and 'Vine forecast discarded' not in play
    begin, approach, probe = map(float, re.search(
        r'world (\S+) approach (\S+) probe (\S+) ms', play[start:ready]).groups())
    now, elapsed, wall, selected = re.search(
        r'Vine ready world (\S+) elapsed (\S+) wall (\S+) selected (\d+)', play[ready:use]).groups()
    now, elapsed = float(now), float(elapsed)
    assert begin < now <= handoff[0]+1.e-5 and elapsed <= handoff[1]+.001
    assert int(selected) in (0, 1)

    def wall_time(offset):
        line = play[play.rfind('\n', 0, offset)+1:offset]
        return datetime.strptime(line[1:line.index(']')], '%Y.%m.%d-%H.%M.%S:%f')

    stats = dict(probeMs=probe, forecastWorld=begin, approach=approach, diagonal=int(selected),
                 readyWorld=now, readyElapsed=elapsed, readyWall=float(wall),
                 marginWall=(wall_time(use)-wall_time(ready)).total_seconds(),
                 marginWorld=handoff[0]-now, marginElapsed=handoff[1]-elapsed,
                 beforeAirWorld=first[0]-now)
    if frames is not None:
        workers = [[int(n), float(ms)] for n, ms in re.findall(
            r'Vine worker (\d+) poses (\S+) ms', play[start:ready])]
        assert workers
        stats.update(workers=workers, duringForecastMs=distribution(x for t, x in frames if begin <= t <= now))
    return stats


def frame_clock(data):
    """Все кадры после стойки. В старых записях есть только время мира и Slate."""
    ticks = data['frameTimes']
    start, end = data['rows'][0], data['rows'][-1]
    assert len(ticks) == data['frames']-1 and ticks[-1][0] == end[0]
    width, = {len(t) for t in ticks}
    assert width in (3, 4)
    assert all(a[0] < b[0] and a[1] < b[1] for a, b in zip(ticks, ticks[1:]))
    times = [start[0]] + [t[0] for t in ticks]
    assert all(t[2] > 0. and abs(t[0]-prev-t[2]) < 1.e-7 for prev, t in zip(times, ticks))
    # Первый отсчёт монотонных часов сделан после начальной стойки.
    # Соседние кадры связываются с Surface по метке конца интервала UE.
    intervals = {round(b[0], 6): 1000.*(b[1]-a[1]) for a, b in zip(ticks, ticks[1:])}
    assert len(intervals) == len(ticks)-1
    result = dict(callbackMs=distribution(intervals.values()), callbackPeakWorld=max(intervals, key=intervals.get),
                  wall=ticks[-1][1]-ticks[0][1], worldMs=distribution(t[2]*1000. for t in ticks))
    if width == 4:
        elapsed = [start[1]] + [t[3] for t in ticks]
        assert elapsed[-1] == end[1]
        assert all(a <= b+1.e-8 for a, b in zip(elapsed, elapsed[1:]))
        by_world = dict(zip(times, elapsed))
        assert all(by_world[r[0]] == r[1] for r in data['rows'])
        lag = [(t-times[0])-(e-elapsed[0]) for t, e in zip(times, elapsed)]
        result.update(physicalMs=distribution(1000.*max(b-a, 0.) for a, b in zip(elapsed, elapsed[1:])),
                      fullMaxLag=max(lag), fullMinLag=min(lag), peakLagWorld=times[lag.index(max(lag))],
                      fullUnchanged=sum(a == b for a, b in zip(elapsed, elapsed[1:])))
        if 'arcs' in data and 'arrival' in data and data['arcs'] and 'caught' in data['arcs'][-1]:
            approach = data['arcs'][0]['first'][0]
            shore = data['arcs'][-1]['caught'][0]
            assert times[0] < approach < shore <= data['arrival'][0] <= times[-1]
            result['lagByPhase'] = {}
            for name, a, b in (('approach', times[0], approach), ('ceiling', approach, shore),
                               ('shore', shore, times[-1])):
                lo, hi = times.index(a), times.index(b)
                peak = max(range(lo, hi+1), key=lag.__getitem__)
                result['lagByPhase'][name] = dict(start=lag[lo], end=lag[hi], peak=lag[peak],
                                                   peakWorld=times[peak], samples=hi-lo)
    return result, intervals


def editor_clock(data):
    """В основном Play сохраняются также вызовы Slate без изменения времени мира."""
    raw = data['engineFrames']
    last = data['rows'][0][0]
    active = []
    for i, (world, stamp, frame, real, paused) in enumerate(raw):
        if i:
            assert stamp >= raw[i-1][1] and frame >= raw[i-1][2]
        if world != last:
            active.append(i)
            last = world
    assert [raw[i][:2] for i in active] == [t[:2] for t in data['frameTimes']]
    work = {t: 1000.*(stop-start) for t, start, stop in data.get('watch', [])}
    if work:
        assert list(work) == [raw[i][0] for i in active]
    delays = []
    for i, j in zip(active, active[1:]):
        a, b = raw[i], raw[j]
        if b[1]-a[1] > .5 or j > i+1 or b[2] != a[2]+1:
            delays.append(dict(world=b[0], wall=b[1]-a[1], delta=b[0]-a[0], real=b[3]-a[3],
                               frame=b[2], frameDelta=b[2]-a[2], unchanged=j-i-1,
                               paused=sum(row[4] for row in raw[i+1:j+1])))
            if work:
                delays[-1]['previousWatchMs'] = work[a[0]]
    result = dict(callbacks=len(raw), unchanged=len(raw)-len(active), paused=sum(row[4] for row in raw),
                  intervals=distribution((b[1]-a[1])*1000. for a, b in zip(raw, raw[1:])), delays=delays)
    if work:
        result['watchMs'] = distribution(work.values())
    return result


def editor_gaps(data, play):
    """Косвенная проверка старого основного Play без записи GFrameCounter."""
    ticks = data['frameTimes']
    stamps = [t[1] for t in ticks]
    fmt = '%Y.%m.%d-%H.%M.%S:%f'
    finish, = re.findall(r'^\[([^\]]+)\]\[ *\d+\]LogTemp: Display: Stand 13 finished in ', play, re.M)
    end = datetime.strptime(finish, fmt)
    anchor, = [t[1] for t in ticks if t[0] == data['arrival'][0]]
    # Сопоставлять только однозначное соседство. Отсечь вызовы до стойки,
    # после возврата в арену и попавшие в середину длинного интервала.
    limit = min(b-a for a, b in zip(stamps, stamps[1:]))/2
    pairs = []
    for m in re.finditer(r'^\[([^\]]+)\]\[ *(\d+)\]LogModelContextProtocol: Running tool:', play, re.M):
        mark = anchor+(datetime.strptime(m[1], fmt)-end).total_seconds()
        j = bisect_left(stamps, mark)
        for i in (j-1, j):
            if 0 <= i < len(ticks) and abs(stamps[i]-mark) < limit:
                pairs.append((i, int(m[2]), 1000.*(mark-stamps[i])))
    assert pairs
    gaps = []
    for (i, first, _), (j, last, _) in zip(pairs, pairs[1:]):
        assert j >= i
        delta = (last-first) % 1000
        if j-i == delta:
            continue
        gaps.append(dict(first=i, last=j, startWorld=ticks[i][0], endWorld=ticks[j][0],
                         firstFrame=first, lastFrame=last, deltaMod1000=delta, samples=j-i,
                         wall=stamps[j]-stamps[i], longest=max(stamps[k]-stamps[k-1] for k in range(i+1, j+1))))
    return dict(matches=len(pairs), maxOffsetMs=max(abs(d) for i, n, d in pairs),
                offsets=dict(Counter(str((n-i) % 1000) for i, n, d in pairs)), gaps=gaps)


def callback_delays(data, play, intervals):
    """Сопоставление длинного интервала Slate с обоими отсчётами, без интерполяции пропусков."""
    if max(intervals.values(), default=0.) <= 500.:
        return []
    costs = {float(t): (int(frame), float(ms)) for frame, t, ms in re.findall(
        r'\[ *(\d+)\]LogTemp: Verbose: Gait frame ([\d.]+) surface ([\d.]+)', play)}
    result = []
    ticks = data['frameTimes']
    for a, b in zip(ticks, ticks[1:]):
        t = round(b[0], 6)
        if intervals[t] <= 500.:
            continue
        start, end = costs.get(round(a[0], 6)), costs.get(t)
        row = dict(world=t, callbackMs=intervals[t], worldMs=b[2]*1000.)
        if len(b) == 4:
            row['physicalMs'] = (b[3]-a[3])*1000.
        if end:
            row['surfaceMs'] = end[1]
            if start:
                row['frameDeltaMod1000'] = (end[0]-start[0]) % 1000
        result.append(row)
    return result


def crossing_costs(data, frames):
    """Где оплачена подготовка шага: подход, перехваты или выход на берег."""
    rows = data['rows']
    begin = next(i for i, r in enumerate(rows) if r[9] == 'Brachiation')
    end = next(i for i in range(begin+1, len(rows)) if rows[i][9] != 'Brachiation')
    assert rows[end][9] == 'Walk' and rows[end][0] >= data['arcs'][-1]['caught'][0]
    assert all(r[9] != 'Brachiation' for r in rows[end:])
    # Относить кадр передачи к новому способу, включая первый кадр
    # после последней дуги. Время мира в журнале записано до микросекунд.
    parts = {}
    last = data['arrival']
    ticks = data['frameTimes']
    # Как у Surface, граница определяется кадром завершения интервала.
    # В начальной стойке ещё нет монотонной метки, первый интервал пропущен.
    callbacks = [(b[0], (b[1]-a[1])*1000.) for a, b in zip(ticks, ticks[1:]) if b[0] <= last[0]]
    stamps = {t[0]: t[1] for t in ticks}
    for name, a, b in (('approach', rows[0], rows[begin]), ('overhead', rows[begin], rows[end]),
                       ('exit', rows[end], last)):
        start, stop = round(a[0], 6), round(b[0], 6)
        region = [(t, ms) for t, ms in frames if start <= t < stop or (name == 'exit' and t == stop)]
        periods = [ms for t, ms in callbacks if a[0] <= t < b[0] or (name == 'exit' and t == b[0])]
        parts[name] = dict(begin=a[0], end=b[0], world=b[0]-a[0], integrated=b[1]-a[1],
                            wall=math.fsum(periods)/1000., callbackMs=distribution(periods),
                            peakWorld=max(region, key=lambda item: item[1])[0],
                            surfaceMs=distribution(ms for _, ms in region))
        # Короткие кадры могут скрывать долгое ожидание первого шага.
        # Начало каждого взмаха сохраняется даже при прореживании rows.
        if name != 'overhead':
            swing = next(r for r in rows if a[0] <= r[0] < b[0] and r[7])
            origin = max(ticks[0][0], a[0])
            parts[name]['firstSwing'] = dict(slots=swing[7], at=swing[0], world=swing[0]-a[0],
                                             integrated=swing[1]-a[1], wallStartWorld=origin,
                                             wall=stamps[swing[0]]-stamps[origin])
    assert sum(p['callbackMs']['count'] for p in parts.values()) == len(callbacks)
    assert math.isclose(sum(p['wall'] for p in parts.values()),
                        next(t[1] for t in ticks if t[0] == last[0])-ticks[0][1], abs_tol=1.e-6)
    assert sum(p['surfaceMs']['count'] for p in parts.values()) == sum(
        round(rows[0][0], 6) <= t <= round(last[0], 6) for t, _ in frames)
    return parts


def final_rest(data):
    arrival = data['arrival']
    end = data.get('rest', data.get('finish'))
    assert data.get('quietSince', arrival) == arrival and end == data['rows'][-1]
    tail = [r for r in data['rows'] if r[0] >= arrival[0]]
    assert tail[0] == arrival and min(end[j]-arrival[j] for j in (0, 1)) >= .5
    assert all(a[1] < b[1] for a, b in zip(tail, tail[1:]))
    drift = max(math.dist(r[2], arrival[2]) for r in tail)
    assert drift < .001 and all(r[8] == [0, 2, 4, 6] and not r[7] and r[9] != 'Swing' and
                                math.hypot(*r[3]) < .001 for r in tail)
    return dict(world=end[0]-arrival[0], integrated=end[1]-arrival[1], driftCm=drift, samples=len(tail))


def plate_landmarks(data, timing, reference, reference_sheet, threshold=500., *, series=None):
    """Сравнить длинные кадры двух проходов одной плиты с разным шагом мира."""
    assert bool(data['fieldPeak']) == bool(reference['fieldPeak'])

    def samples(report, sheet):
        # При одинаковом X под плитой направления хода могут быть противоположны.
        top, far, _ = sheet['bottomWorld']
        ascent = sheet['up']['departure']['movedWorld']
        for i, (a, b) in enumerate(zip(report['frameTimes'], report['frameTimes'][1:]), 2):
            t, elapsed, x, z, angle, spin, held, moving, *_ = report['plate'][i]
            assert b[0] == t
            phase = 'down' if t < top else 'out' if t < far else 'return' if t < ascent else 'up'
            yield (phase, tuple(held), tuple(moving)), dict(
                world=t, elapsed=elapsed, x=x, z=z, angle=math.degrees(angle), spin=spin,
                callbackMs=(b[1]-a[1])*1000.)

    groups = {}
    for key, row in samples(data, timing['sheet']):
        groups.setdefault(key, []).append(row)
    matches = []
    for key, src in samples(reference, reference_sheet):
        if src['callbackMs'] <= threshold:
            continue
        phase, held, moving = key
        match = dict(source=src, phase=phase, held=list(held), moving=list(moving))
        matches.append(match)
        candidates = groups.get(key)
        if not candidates:
            continue

        def errors(row):
            cm = math.hypot(row['x']-src['x'], row['z']-src['z'])
            degrees = abs(math.remainder(row['angle']-src['angle'], 360.))
            return cm, degrees

        # Сравниваем положение центра и поворот на радиусе шара. При нескольких
        # одинаковых позах проверяем все, не выбираем наиболее быстрый кадр.
        def distance(row):
            cm, degrees = errors(row)
            return math.hypot(cm, 50.*math.radians(degrees))

        limit = min(map(distance, candidates))+1.e-6
        coincident = [r for r in candidates if distance(r) <= limit]
        nearest = max(coincident, key=lambda r: r['callbackMs'])
        cm, degrees = errors(nearest)
        match.update(nearest=nearest, centerErrorCm=cm, angleErrorDeg=degrees,
                     callbacks=distribution(r['callbackMs'] for r in coincident))
        if series is not None:
            # В стойке одной и той же позе иногда соответствуют сотни кадров.
            # Показывать стоимость именно самого длинного из равных интервалов.
            row = series[nearest['world']]
            match['atPeak'] = {k: float(row[k]) for k in ('interval', 'surface', 'choice', 'forecast', 'handoff')}
    return matches


def vine_landmarks(data, reference, threshold=500.):
    """Сопоставить задержки на L по номеру переноса и захватам, не по времени старта."""
    def poses(report):
        assert report['case'] == 'vinerealview' and not report['fieldPeak']
        frames = report['frameTimes']
        intervals = {b[0]: (b[1]-a[1])*1000. for a, b in zip(frames, frames[1:])}
        order, samples = [], {}
        previous = []
        for r in report['rows']:
            moving, held, method = r[7:10]
            if moving and moving != previous:
                order.append(moving)
            previous = moving
            if r[0] in intervals:
                key = len(order), method, tuple(held), tuple(moving)
                samples[r[0]] = key, dict(world=r[0], center=r[2], callbackMs=intervals[r[0]])
        assert len(order) == report['swings']
        return order, intervals, samples

    order, _, target = poses(data)
    before, intervals, source = poses(reference)
    assert order == before
    groups = {}
    for key, row in target.values():
        groups.setdefault(key, []).append(row)
    result = []
    for t, ms in intervals.items():
        if ms <= threshold:
            continue
        # Не приписывать интервал соседней позе: на L центр записывается
        # при смене лап и не реже раза за 0,25 с мира, а не в каждом кадре.
        if t not in source:
            result.append(dict(source=dict(world=t, callbackMs=ms)))
            continue
        key, row = source[t]
        beat, method, held, moving = key
        match = dict(source=row, beat=beat, method=method, held=list(held), moving=list(moving))
        result.append(match)
        candidates = groups.get(key)
        if candidates:
            distances = [(math.dist(c['center'], row['center']), c) for c in candidates]
            limit = min(d for d, _ in distances)+1.e-6
            near = [c for d, c in distances if d <= limit]
            peak = max(near, key=lambda c: c['callbackMs'])
            match.update(nearest=peak, centerErrorCm=math.dist(peak['center'], row['center']),
                         callbacks=distribution(c['callbackMs'] for c in near))
    return result


def engine_intervals(path, data, series, capture, shift, max_error):
    """Полный L: расходы на входе в перехваты и отдельно интервалы Slate дольше 500 мс."""
    ticks = data['frameTimes']
    watch = {t: 1000.*(stop-start) for t, start, stop in data['watch']}
    pose = next(p for p in data['rows'] if not p[7] and p[8] == [1, 3, 5, 7]
                and math.dist(p[2], (240., 0., 0.)) < .001)
    index = next(i for i, t in enumerate(ticks) if t[0] == pose[0])
    assert 0 < index < len(ticks)-1 and ticks[index][3] == pose[1]
    with path.with_suffix('.csv').open(encoding='utf8', newline='') as stream:
        row, = [v for v in csv.DictReader(stream) if abs(float(v['world'])-pose[0]) < 1.e-7]
    # Номер отсчёта от начала захвата не равен GFrameCounter. На входе
    # замер Surface заканчивается ДО вызова Slate. На выходе из Slate
    # начинается ожидание, попадающее в следующий измеренный интервал.
    delays = {e['frame']: e for e in series['slate'] if e['callbackMs'] > 500.}
    indices = {round(t[0], 9): i for i, t in enumerate(ticks)}
    assert len(indices) == len(ticks)
    needed = {index, index+1}
    for event in delays.values():
        i = indices[event['world']]
        needed.update((i-1, i))
    assert min(needed) >= 0 and max(needed) < len(ticks)
    stored, headers = {}, []
    with capture.open(encoding='utf-8-sig', newline='') as stream:
        for k, line in enumerate(csv.reader(stream)):
            if 'FrameTime' in line:
                headers.append(line)
            elif k-1-shift in needed:
                stored[k-1-shift] = line
    initial, names = headers
    assert names[:len(initial)] == initial and stored.keys() == needed

    def metric(i, key):
        assert names.count(key) == 1
        j = names.index(key)
        values = stored[i]
        return float(values[j]) if j < len(values) and values[j] else None

    for i in needed:
        assert abs(min(400., metric(i, 'FrameTime'))-1000.*ticks[i][2]) <= max_error+1.e-7

    def sample(i):
        return dict(engineRow=shift+i, gameThreadMs=metric(i, 'GameThreadTime'),
                    gpuMs=metric(i, 'GPUTime'), renderWaitMs=metric(i, 'Exclusive/RenderThread/EventWait'),
                    gameWaitMs=metric(i, 'Exclusive/GameThread/EventWait'), nextFrameMs=metric(i+1, 'FrameTime'),
                    localUsedMB=metric(i, 'GPUMem/LocalUsedMB'), localBudgetMB=metric(i, 'GPUMem/LocalBudgetMB'),
                    watchMs=watch[ticks[i][0]])

    entry = dict(world=pose[0], method=pose[9], entryStepMs=1000.*(pose[1]-ticks[index-1][3]),
                 frame=int(row['frame']), surfaceMs=float(row['surface']), handoffMs=float(row['handoff']),
                 slateMs=1000.*(ticks[index][1]-ticks[index-1][1]), **sample(index))
    long = []
    for frame, event in delays.items():
        i = indices[event['world']]
        assert abs(ticks[i][0]-event['world']) < 1.e-7
        assert abs(1000.*(ticks[i][1]-ticks[i-1][1])-event['callbackMs']) < 1.e-6
        long.append(dict(world=event['world'], frame=frame, slateMs=event['callbackMs'],
                         surfaceMs=event['same']['surface'], parts=event.get('parts'),
                         preceding=sample(i-1)))
    return dict(entry=entry, longSlate=long)


def ceiling_replay(path, data, play):
    """Повтор входа на L. Последний тик читает handoff вместо обычной строки позы."""
    marks = data['timingReplay']
    ticks = data['frameTimes']
    assert data['case'] == 'vinerealview' and len(marks) == 712
    assert data['coupled'] == data['frames'] == len(ticks)
    assert not data['slip'] and not data['fieldPeak'] and data['rate'] <= 3500.01
    assert data['series'] == path.stem+'.csv'
    assert len(ticks[-1]) == 3 and all(len(t) == 4 for t in ticks[:-1])
    end, physical, method, center = data['handoff']
    assert end == ticks[-1][0] and center[0] > 240.
    elapsed = [data['rows'][0][1], *(t[3] for t in ticks[:-1]), physical]
    assert all(b > a for a, b in zip(elapsed, elapsed[1:]))
    start = next(i for i, t in enumerate(ticks) if t[0] == marks[0])
    assert [t[0] for t in ticks[start:start+len(marks)]] == marks
    assert all(a < b for a, b in zip(marks, marks[1:]))
    by_time = {p[0]: p for p in data['rows']}
    first, last = by_time[marks[1]], by_time[marks[-1]]
    assert math.dist(first[2], (180., 0., 0.)) < .001 and first[7:9] == [[1, 3], [0, 2, 5, 7]]
    assert math.dist(last[2], (240., 0., 0.)) < .001 and last[7:9] == [[], [1, 3, 5, 7]]
    entry = start+len(marks)-1
    assert last[1] == ticks[entry][3]
    # Не сравнивать максимум за 4 с нового прохода с коротким старым повтором.
    with path.with_suffix('.csv').open(encoding='utf8', newline='') as stream:
        window = [row for row in csv.DictReader(stream)
                  if marks[-1]-1.e-7 <= float(row['world']) <= marks[-1]+.75+1.e-7]
    assert len(window) == 25
    for i, row in enumerate(window):
        assert int(row.get('tick', row['frame'])) == int(window[0].get('tick', window[0]['frame']))+i
        if i:
            assert int(row['frame']) > int(window[i-1]['frame'])
        assert abs(float(row['world'])-marks[-1]-i/32.) < 1.e-7
        assert ticks[entry+i][0] == marks[-1]+i/32.
    assert 'Vine ready world' in play
    delta = re.search(r'Vine entry delta slot (\d+) .*?drive ([\deE.+-]+) reaction ([\deE.+-]+)', play)
    if method == 'Brachiation':
        assert 'Brachiation at ' in play and 'Grip choice at ' not in play[play.index('Vine ready world'):]
        assert 'Vine entry delta' not in play and 'Vine forecast discarded' not in play
        outcome = 'exact'
    else:
        assert method == 'Walk' and 'Brachiation at ' not in play
        assert delta and int(delta[1]) == 1 and min(float(delta[2]), float(delta[3])) > 1.e-5
        failed = play.index('Vine forecast discarded', delta.end())
        choice = play.index('Grip choice at ', failed)
        settled = 'Surface settling at ' in play[delta.end():failed]
        if settled:
            options = re.findall(r'\[\s*(\d+)\]LogTemp: Verbose: Grip option at ', play[failed:choice])
            assert len(set(options)) == len(options) == 4
        outcome = 'reintegrate' if settled else 'prior'
    if outcome != 'prior':
        assert end-marks[-1] == 4.+1./32.
    return dict(outcome=outcome, entryWorld=marks[-1], entryPhysical=last[1],
                entryStepMs=1000.*(last[1]-ticks[entry-1][3]),
                surfaceMs=[float(row['surface']) for row in window],
                window={k: distribution(float(row[k]) for row in window)
                        for k in ('interval', 'surface', 'choice', 'handoff')})


def stop_windows(data, reference):
    """Время около прежних остановок при одинаковых углах, независимо от момента захвата."""
    path, ticks = data['plate'], data['frameTimes']
    assert data['case'] == 'bareedge' and len(ticks) == len(path)-1
    turn = [0.]
    for a, b in zip(path, path[1:]):
        turn.append(turn[-1]+math.degrees(math.remainder(b[4]-a[4], math.tau)))
    bottom = next(i for i, row in enumerate(path) if row[2] < -119.9 and abs(row[3]+234.) < .1)
    result = []
    for name, lo, hi, sign in (('down', 0, bottom, 1), ('up', bottom, len(path)-1, -1)):
        # Угол в stops развёрнут от самого начала стенда и убывает на подъёме.
        # Интервал между первыми пересечениями, без интерполяции внутри кадра.
        for stop in reference[name]['stops']:
            center = stop['degrees']
            start, end = [next(i for i in range(lo+1, hi+1) if sign*(turn[i]-center) >= bound)
                          for bound in (-1., 1.)]
            assert 0 < start < end and sign*(turn[start]-center) < 0.
            result.append(dict(side=name, degrees=center if sign > 0 else 360.-center,
                               first=start, last=end, advance=sign*(turn[end]-turn[start]),
                               world=path[end][0]-path[start][0], integrated=path[end][1]-path[start][1],
                               wall=ticks[end-1][1]-ticks[start-1][1]))
    return result


def sheet_forecasts(play):
    """Начало расчёта может оказаться до первой стойки или до возврата к кромке."""
    pattern = re.compile(r'^\[([^\]]+)\]\[ *\d+\]LogTemp: Verbose: (?:'
                         r'Edge forecast (at|matched at) (X=\S+ Y=\S+ Z=\S+) intervals (\d+) '
                         r'(before|ready) (\d+)|Support clock (\d+) compare 0 worker (\S+) ms)', re.M)
    starts, matches, clocks = {}, {}, []
    plans = []
    for m in pattern.finditer(play):
        stamp = datetime.strptime(m[1], '%Y.%m.%d-%H.%M.%S:%f')
        if m[7]:
            clocks.append((stamp, int(m[7]), float(m[8])))
            continue
        site, count, value = m[3], int(m[4]), int(m[6])
        if m[2] == 'at':
            assert m[5] == 'before' and value > 0
            starts[len(plans)] = stamp
            plans.append(dict(site=site, intervals=count, ahead=value))
        else:
            assert m[5] == 'ready' and value in (0, 1)
            i = next(i for i in reversed(range(len(plans))) if i not in matches
                     and (plans[i]['site'], plans[i]['intervals']) == (site, count))
            matches[i] = stamp
            plans[i].update(ready=bool(value), leadWall=(stamp-starts[i]).total_seconds())
    assert len(starts) == play.count('Edge forecast at ')
    assert len(matches) == play.count('Edge forecast matched at ')
    for i, stamp in matches.items():
        # В журнале у рабочих задач нет уникального ключа. Не приписывать
        # одному прогнозу ни чужой размер сетки, ни все повторные попытки.
        plans[i]['clocks'] = [dict(ms=ms, beforeMatchWall=(stamp-finished).total_seconds())
                              for finished, count, ms in clocks if count == plans[i]['intervals']
                              and starts[i] <= finished < starts.get(i+1, datetime.max)]
    return plans


def sheet(data, play, *, continuous=True, frames=None):
    """Угол разворачивается по соседним кадрам: один кватернион в начале и конце не доказывает оборот."""
    path = data['plate']
    assert len(path) == data['frames'] and 'Stand 13 finished' in play
    assert all(r[0] == t[0] and (len(t) == 3 or r[1] == t[3]) for r, t in zip(path[1:], data['frameTimes']))
    assert all(len(r[6]) == len(set(r[6])) >= 2 and not set(r[6]).intersection(r[7]) for r in path)
    assert bool(data['fieldPeak']) == (not data['case'].startswith('bare'))
    if data['case'].endswith('vary'):
        dt = [t[2] for t in data['frameTimes']]
        assert min(dt) == data['minDt'] and max(dt) == data['maxDt'] and max(dt) > 3.*min(dt)
    roll = [0.]
    for a, b in zip(path, path[1:]):
        roll.append(roll[-1]+math.degrees(math.remainder(b[4]-a[4], math.tau)))
    bottom = [i for i, r in enumerate(path) if abs(r[3]+234.) < .1 and r[6] == [1, 3, 5, 7] and not r[7]]
    rim = [i for i in bottom if abs(path[i][2]) < .1]
    far = next(i for i in bottom if abs(path[i][2]+120.) < .1)
    assert rim[0] < far < rim[-1] and all(abs(roll[i]-360.) < .1 for i in (rim[0], far, rim[-1]))
    assert abs(roll[-1]) < .01 and math.hypot(path[-1][2], path[-1][3]) < .1
    # Подготовка у кромки и остановка уже вращающегося шара — разные
    # задержки. Для верхней стойки монотонные часы есть со второго кадра.
    lower = next(i for i in rim if i > far and math.hypot(path[i][2], path[i][3]+234.) < .001)
    # В основном Play подробный журнал может быть выключен. Не подменять
    # отсутствующие замеры нулями или затратами соседних кадров.
    costs = dict(surface_frames(play)[0] if frames is None else frames)
    stamps = {float(m[2]): m for m in re.finditer(
        r'^\[([^\]]+)\]\[ *\d+\]LogTemp: Verbose: Gait frame ([\d.]+) surface [\d.]+', play, re.MULTILINE)}
    ticks = data['frameTimes']

    def departure(start, end):
        origin = path[start][2:4]
        moved = next(i for i in range(start+1, end+1) if math.dist(origin, path[i][2:4]) > .001)
        first = max(1, start)
        result = dict(frames=moved-start, world=path[moved][0]-path[start][0],
                      integrated=path[moved][1]-path[start][1],
                      wall=ticks[moved-1][1]-ticks[first-1][1], wallStartWorld=path[first][0],
                      movedWorld=path[moved][0])
        times = [round(r[0], 6) for r in path[start+1:moved+1]]
        samples = [costs[t] for t in times if t in costs]
        if samples:
            result['surfaceMs'] = distribution(samples)
        # В журнале нет идентификатора задачи. Брать все завершения
        # после начала построения дуги, не приписывая их принятому плану.
        begin = stamps.get(round(path[start][0], 6))
        finish = stamps.get(times[-1])
        if finish and (not start or begin):
            lines = play[begin.end() if begin else 0:finish.start()]
            _, found, lines = lines.partition('Edge plan angle ')
            if found:
                result['fits'] = [dict(poses=int(n), ms=float(ms), fit=bool(int(ok))) for n, ms, ok in
                                  re.findall(r'Edge worker (\d+) poses (\S+) ms fit (\d)', lines)]
                fmt = '%Y.%m.%d-%H.%M.%S:%f'
                stop = datetime.strptime(finish[1], fmt)
                result['clocks'] = [
                    dict(intervals=int(n), ms=float(ms), beforeMoveWall=(stop-datetime.strptime(ts, fmt)).total_seconds())
                    for ts, n, ms in re.findall(r'^\[([^\]]+)\]\[ *\d+\]LogTemp: Verbose: '
                                                r'Support clock (\d+) compare 0 worker (\S+) ms', lines, re.MULTILINE)]
        return result

    def period(i):
        return (ticks[i-1][1]-ticks[i-2][1])*1000.

    spans = []
    for lo, hi, sign in ((0, rim[0], 1), (rim[-1], len(path)-1, -1)):
        # Паузы угловой скорости и задержки вычислений — разные величины.
        # На подходе и торможении часть перемещения поступательная.
        turning = [i for i in range(lo+1, hi+1) if 10. < roll[i] < 350.]
        assert turning and turning[0] >= 2
        # При положительной скорости во всех позах всё ещё возможна
        # задержка публикации. Сверять интервалы Slate на тех же кадрах.
        periods = [period(i) for i in turning]
        peak = turning[periods.index(max(periods))]
        measured = [costs[t] for i in turning if (t := round(path[i][0], 6)) in costs]
        # Используем фактические соседние кадры. При торможении и
        # обратном ходе одна и та же отметка может пересекаться повторно.
        quarters = []
        for mark in (90, 180, 270):
            target = mark if sign > 0 else 360-mark
            for i in turning:
                if sign*(roll[i-1]-target) < 0. <= sign*(roll[i]-target):
                    quarters.append(dict(degrees=mark, world=path[i][0], integrated=path[i][1],
                                         spin=sign*path[i][5], grips=path[i][6],
                                         step=sign*(roll[i]-roll[i-1])))
        assert {r['degrees'] for r in quarters} == {90, 180, 270}
        still = [i for i in turning if abs(path[i][5]) < 1.e-5]
        intervals = []
        for _, group in groupby(enumerate(still), key=lambda item: item[1]-item[0]):
            indices = [i for _, i in group]
            a, b = indices[0], indices[-1]
            intervals.append(dict(world=[path[a-1][0], path[b][0]], integrated=path[b][1]-path[a-1][1],
                                  degrees=roll[a], grips=path[a][6], method=path[a][8]))
        # Две раздельные передачи одной паре — два события. На варианте
        # без поля проверяем и состав шести захватов, и порядок их смены.
        pairs, relays, windows = [], [], []
        for feet, group in groupby(range(lo, hi+1), key=lambda i: path[i][6]):
            if len(feet) == 2:
                pairs.append(feet)
            if len(feet) != 6:
                continue
            relays.append(feet)
            ids = list(group)
            a, b = ids[0], ids[-1]
            # Сравниваем положения внутри передачи. Движение к посадке
            # шестой кисти ещё относится к предыдущему набору захватов.
            assert lo < a <= b < hi and a >= 2
            windows.append(dict(first=a, last=b, frames=len(ids), grips=feet,
                                 degrees=roll[a] if sign > 0 else 360.-roll[a],
                                 advance=sign*(roll[b]-roll[a]), world=path[b][0]-path[a][0],
                                 centerXZCm=math.dist(path[b][2:4], path[a][2:4]),
                                 integrated=path[b][1]-path[a][1],
                                  callbackMs=distribution(period(i) for i in ids),
                                  minSpin=min(sign*path[i][5] for i in ids),
                                  stillSeconds=sum(path[i][0]-path[i-1][0] for i in ids if abs(path[i][5]) < 1.e-5)))
        spans.append(dict(degrees=roll[hi]-roll[lo], pairs=pairs, relays=relays, relayWindows=windows,
                          stillFrames=len(still),
                          departure=departure(0 if sign > 0 else lower, hi),
                          turnCallbackMs=distribution(periods), turnWall=math.fsum(periods)/1000.,
                          turnSurfaceMs=distribution(measured) if measured else None,
                          peakCallbackWorld=path[peak][0], peakCallbackStep=sign*(roll[peak]-roll[peak-1]),
                          surfaceAtPeakMs=costs.get(round(path[peak][0], 6)),
                          stops=intervals, quarters=quarters, minSpin=min(sign*path[i][5] for i in turning),
                          minStep=min(sign*(roll[i]-roll[i-1]) for i in turning),
                          clockRepeats=sum(path[i][1] == path[i-1][1] for i in turning),
                          stillSeconds=sum(path[i][0]-path[i-1][0] for i in still),
                          minGrips=min(len(r[6]) for r in path[lo:hi+1]),
                          maxGrips=max(len(r[6]) for r in path[lo:hi+1])))
    if data['case'] in ('edge', 'edgevary', 'edgerealview', 'edgequietrealview'):
        assert [s['pairs'] for s in spans] == [[[4, 6], [5, 7]], [[5, 7], [4, 6]]]
        assert all(s['maxGrips'] == 4 for s in spans)
    resumed = [float(s) for s in re.findall(r'Edge resumed at .*? roll (\S+)', play)]
    workers = [[int(n), float(ms), int(ok)] for n, ms, ok in
               re.findall(r'Edge worker (\d+) poses (\S+) ms fit (\d)', play)]
    # В одном кадре допустимы несколько проб разреза. Успешный запасной
    # разрез не означает, что исходная форма подходила при любой частоте.
    refused = Counter(re.findall(r'Span geometry (\d+) ([^\r\n]+)', play))
    assert sum(refused.values()) == play.count('Span geometry ')
    regular = spans
    if data['case'] in ('bareedgestop', 'edgecut', 'edgeback'):
        event = data['disturbed']
        assert set(event[8]) == {4, 5, 6, 7} and (event[3][2] > 0.) == (data['case'] == 'edgeback')
        assert all(not r[9] for r in path if r[0] > event[0])
        assert len(resumed) == play.count('Recovery: replanning') == 1
        # Перестроение должно начаться у фактической точки остановки,
        # а не от начальной стойки или ближайшего узла старого плана.
        interrupted, = re.finditer(r'Edge interrupted [^\n]*', play)
        regrouped, = re.finditer(r'Recovery: regrouped 4 grips at ([^,\n]+),', play)
        replanned, = re.finditer(r'Recovery: replanning [^\n]+ from (.+?) on 4 grips', play)
        restart, = re.finditer(r'Edge resumed at (.+?) roll ', play)
        assert interrupted.start() < regrouped.start() < replanned.start() < restart.start()
        assert regrouped[1] == replanned[1] == restart[1]
        # При вмешательстве гашение угловой скорости ожидаемо. Второй,
        # не затронутый вмешательством оборот остаётся штатным.
        up = data['case'] == 'edgeback'
        assert (event[0] > path[rim[-1]][0] if up else event[0] < path[rim[0]][0])
        phase = spans[int(up)]
        stop, = phase['stops']
        assert stop['world'][0] >= event[0] and set(stop['grips']) == set(event[8])
        def progress(i):
            return 360.-roll[i] if up else roll[i]

        # При отключении поля гнёзда могут пройти положение, из которого
        # возможен перехват без поля. Отдельно измерить ход к нему обратно.
        start = next(i for i, row in enumerate(path) if row[0] == stop['world'][1])
        assert abs(progress(start)-resumed[0]) < .01
        end = len(path)-1 if up else rim[0]
        relay = next(i for i in range(start, end) if len(path[i][6]) == 6)
        assert all(path[i][6] == stop['grips'] for i in range(start, relay))
        assert path[relay][6] == ([0, 2, 4, 6, 5, 7] if up else [4, 6, 1, 3, 5, 7])
        low = min(range(start, relay+1), key=progress)
        phase['recovery'] = dict(start=progress(start), low=progress(low), relay=progress(relay),
                                 reverse=progress(start)-progress(low), seconds=path[low][0]-path[start][0])
        assert all(progress(i) <= progress(i-1) for i in range(start+1, low+1))
        assert all(progress(i) > progress(i-1) for i in range(low+1, end+1) if progress(i) < 350.)
        regular = [spans[0 if up else 1]]
    else:
        assert not resumed and 'Recovery: replanning' not in play and 'Edge interrupted ' not in play
    if continuous:
        for phase in regular:
            assert not phase['stillFrames'] and not phase['clockRepeats'], phase
            assert phase['minSpin'] > 0. and phase['minStep'] > 0., phase
            assert [r['degrees'] for r in phase['quarters']] == [90, 180, 270]
        if data['case'] in ('bareedge', 'bareedgevary', 'bareedgerealview', 'bareedgequietrealview'):
            relays = [[0, 2, 4, 6, 5, 7], [4, 6, 1, 3, 5, 7]]
            assert [s['relays'] for s in spans] == [relays, relays[::-1]]
            assert all(s['minGrips'] >= 3 and s['maxGrips'] == 6 for s in spans)
    return dict(down=spans[0], up=spans[1], bottomWorld=[path[i][0] for i in (rim[0], far, rim[-1])],
                resumedDegrees=resumed, workers=workers,
                rejectedCuts=[dict(slot=int(slot), reason=reason, count=n)
                              for (slot, reason), n in refused.items()])


def timing(data, play):
    rows = data['rows']
    world, physical = rows[0][:2]
    lags = [(r[0]-world)-(r[1]-physical) for r in rows]
    repeats = []
    for a, b in zip(rows, rows[1:]):
        if a[1] == b[1]:
            assert a[2] == b[2] and a[7:9] == b[7:9] and not b[7], (a, b)
            assert max(math.hypot(*row[k]) for row in (a, b) for k in (3, 4)) < .001, (a, b)
            repeats.append(b[0])
    stats = dict(world=rows[-1][0]-world, integrated=rows[-1][1]-physical,
                  maxLag=max(lags), endLag=lags[-1],
                  unchangedElapsed=len(repeats), repeatedAtWorld=repeats)
    if 'Gait stages ' in play:
        stats['stages'] = stage_report(play, world, rows[-1][0])
    if 'frameTimes' in data:
        clock, intervals = frame_clock(data)
        stats.update(clock)
        stats['callbackDelays'] = callback_delays(data, play, intervals)
    if 'arrival' in data and ('rest' in data or 'quietSince' in data):
        stats['rest'] = final_rest(data)
    stats['grips'] = dict(used=len(re.findall(r'Grip choice at [^\r\n]+ forecast', play)),
                          discarded=play.count('Grip forecast discarded at '),
                          ready=play.count('Grip forecast at '))
    if 'Grip option at ' in play:
        windows = grip_windows(play)
        assert len(windows) == play.count('Grip choice at ')
        assert sum(w['forecast'] for w in windows) == stats['grips']['used']
        stats['grips']['windows'] = windows
    costs = [float(ms) for ms in re.findall(r'Support clock \d+ compare \d worker (\S+) ms', play)]
    if costs:
        stats['workerMs'] = distribution(costs)
    # На обычном коротком стенде подробный журнал выключается у первой
    # кромки. Часы физики и отметки готовности доступны на всём стенде.
    if data['case'].startswith('gap') and 'quiet' in data:
        handoff = next(r for r in rows if r[9] == 'Brachiation')
        first = data['arcs'][0]['first']
        assert data['quiet'] < handoff[0] and handoff[1] < first[1]
        return dict(stats, handoff=handoff[:2], firstAir=first[:2], **forecast(play, handoff, first))
    # В лог попадают только кадры с ненулевыми затратами Surface. Период
    # между двумя отсчётами Slate включает также рендер, Python и ожидание.
    frames, slow = surface_frames(play)
    if 'plate' in data:
        stats['sheet'] = sheet(data, play, frames=frames)
        if 'Edge forecast at ' in play:
            stats['forecasts'] = sheet_forecasts(play)
        if 'quietrealview' in data['case']:
            assert not frames and 'LogTemp: Verbose:' not in play
            return stats
    stats.update(surfaceMs=distribution(x for t, x in frames), slowFrames=slow,
                 peakWorld=max(frames, key=lambda p: p[1])[0],
                 surfaceWorld=[frames[0][0], frames[-1][0]])
    if 'frameTimes' in data:
        stats['callbackAtSurfacePeakMs'] = intervals.get(stats['peakWorld'])
        stats['surfaceAtCallbackPeakMs'] = dict(frames).get(stats['callbackPeakWorld'])
        for row in slow:
            row['callbackMs'] = intervals.get(row['world'])
    if not data.get('arcs'):
        return stats
    if 'arrival' in data and 'frameTimes' in data:
        stats['crossing'] = crossing_costs(data, frames)
    off, first = (data['arcs'][0][k] for k in ('released', 'first'))
    handoff = next(r for r in rows if r[9] == 'Brachiation')
    assert handoff[1] <= off[1] < first[1]
    stats.update(handoff=handoff[:2], unloaded=off[:2], firstAir=first[:2])
    # Время мира в журнале округлено до 6 знаков. Не приписывать
    # предыдущий длинный кадр передаче, даже при малом шаге рендера.
    assert play.count('Brachiation at ') == 1
    use = play.index('Brachiation at ')
    stamp, cost = re.search(r'Gait frame ([\d.]+) surface ([\d.]+)', play[use:]).groups()
    assert abs(float(stamp)-handoff[0]) < 1.e-6
    stats.update(useWorld=float(stamp), useMs=float(cost),
                 approachMs=distribution(x for t, x in frames if t < float(stamp)))
    if 'frameTimes' in data:
        stats['callbackAtUseMs'] = intervals[float(stamp)]
    if 'Vine plan ms:' in play:
        # Контрольная последовательная реализация с теми же счётчиками.
        stats['synchronousMs'] = list(map(float, re.search(
            r'Vine plan ms: candidate (\S+) walk (\S+) compare (\S+)', play).groups()))
        build = re.findall(r'Vine build \d+ ms: geometry (\S+) sweep (\S+) dynamics (\S+) valid 1', play)
        shore = re.findall(r'Vine exit ms: score (\S+) landing (\S+)', play)
        assert len(build) == len(shore) > 0
        stats['branchesMs'] = [dict(zip(('geometry', 'sweep', 'dynamics', 'score', 'landing'),
                                        map(float, a+b))) for a, b in zip(build, shore)]
        return stats
    stats.update(forecast(play, handoff, first, frames))
    return stats


def level_cycles(rows, starts, offset):
    """Путь до приседания: от первого отрыва до следующего такого же отрыва."""
    lifts = [i for i in range(1, len(rows))
             if rows[i][10] == 23 and rows[i][7] and rows[i][7] != rows[i-1][7]]
    # Без однозначного соответствия между циклами и четырьмя переносами
    # нельзя относить время местного шага к отвергнутой волне.
    if len(lifts) != 4*len(starts):
        return None
    result = []
    for j, (x, end) in enumerate(zip(starts, starts[1:])):
        indices = lifts[4*j:4*j+5]
        first, last = indices[0], indices[-1]
        a, b = rows[first], rows[last]
        # В середине взмаха даже на плоскости есть вертикальная волна.
        if any(abs(rows[i-1][2][2]) > .01 for i in (first, last)):
            break
        order = [rows[i][7][0] for i in indices[:-1]]
        if (sorted(order) != [0, 2, 4, 6] or b[7] != a[7] or
                abs(rows[first-1][2][0]-offset-x) > .002 or abs(rows[last-1][2][0]-offset-end) > .002):
            continue
        # В rows обязательно есть касание, но следующий отрыв может
        # произойти раньше очередной выборки. Считать только наблюдаемую
        # часть передачи веса, исключая смену циклов.
        holds = []
        for left, right in zip(indices[:3], indices[1:4]):
            touch = next((i for i in range(left+1, right) if not rows[i][7]), right)
            rest = rows[touch:right]
            if not rest or any(r[7] or r[8] != [0, 2, 4, 6] or
                               math.dist(rest[0][2], r[2]) >= 1.e-5 for r in rest):
                break
            holds.append([rest[-1][n]-rest[0][n] for n in (0, 1)])
        if len(holds) == 3:
            result.append(dict(startX=x, lengthCm=end-x, order=order, firstLiftWorld=a[0],
                               world=b[0]-a[0], integrated=b[1]-a[1],
                               holdsWorld=sum(h[0] for h in holds), holdsIntegrated=sum(h[1] for h in holds)))
    return result


NARROW_CLOCK = re.compile(r'Narrow clock at X=(\S+) Y=(\S+) Z=(\S+) intervals (\d+) accepted ([01]) balanced ([01])')


def road_clock(line):
    """Начало рассчитанного цикла. Объявление прогноза и отказ Take не являются началом."""
    if 'Gait timing at ' in line:
        m = re.search(r'Gait timing at X=(\S+) Y=(\S+) Z=(\S+): (\d+) intervals', line)
    elif 'Narrow clock at ' in line:
        m = NARROW_CLOCK.search(line)
        assert m, line
        if m[5] == '0':
            return None
    else:
        return None
    assert m, line
    return tuple(map(float, m.group(1, 2, 3))), int(m[4])


def road_steps(data, play):
    """Исполненные переносы и начала циклов, независимо от проб Cycle option."""
    rows = data['rows']
    result = {}
    goals = (22, 23) if data['case'] == 'courseshift' else (8, 14, 22, 23, 24, 25, 26)
    for goal in goals:
        _, begin, part = play.partition(f'Wish {goal} to ')
        part, end, _ = part.partition(f'Wish {goal}/27 reached')
        assert begin and end
        positions = [clock[0] for line in part.splitlines() if (clock := road_clock(line))]
        starts = [p[0] for p in positions]
        feet = [b[7] for a, b in zip(rows, rows[1:]) if b[-1] == goal-1 and b[7] and a[7] != b[7]]
        assert starts and feet and all(len(f) == 1 for f in feet)
        # На подъёме между двумя такими отметками могут быть другие
        # манёвры. Считать именно интервалы по X, не «длины всех шагов».
        spans = Counter(f'{b-a:.3f}' for a, b in zip(starts, starts[1:]))
        chords = Counter(f'{math.dist(a,b):.2f}' for a, b in zip(positions, positions[1:]))
        result[str(goal)] = dict(transfers=len(feet), firstEight=[f[0] for f in feet[:8]],
                                  firstStarts=starts[:3], intervalsCm=dict(spans), chordsCm=dict(chords),
                                  seconds=data['goals'][str(goal)][0]-data['goals'][str(goal-1)][0],
                                  recoveredTrials=part.count('Cycle recovered '))
        if goal == 24 and data['case'] == 'course':
            offset = data['goals']['24'][1][0]-float(re.match(r'X=(\S+) ', part)[1])
            result['24']['levelCycles'] = level_cycles(rows, starts, offset)
            # Ветка подбора может оборваться, не дойдя до первого отрыва.
            # Не приписывать пределы первого варианта исполненному циклу.
            result['24']['trialLimits'] = [
                dict(x=float(x), brakeCm=float(brake), rangeCm=float(distance),
                     open=bool(int(open_run)), carry=bool(int(carry)), swap=bool(int(swap)))
                for x, brake, distance, open_run, carry, swap in re.findall(
                    r'Cycle limits at (\S+) brake (\S+) range (\S+) open ([01]) carry ([01]) swap ([01])', part)]
            assert len(result['24']['trialLimits']) == part.count('Cycle limits at ')
    return result


def approach_cycles(data, play):
    """Связать обычные циклы, местные замены и сквозные серии на прямой T без поля."""
    assert data['case'] == 'bare'
    _, begin, part = play.partition('Wish 22 to ')
    part, end, _ = part.partition('Wish 22/27 reached')
    assert begin and end
    # Drive mode может опережать исполнение на несколько циклов.
    # Местная замена отменяет всю ветвь от отклонённого шага, включая
    # геометрически удачные продолжения. У LocalStep нет признака wave.
    rows = data['rows']
    offset = data['goals']['22'][1][0]-float(re.match(r'X=(\S+) ', part)[1])
    near = {r[0]: r for r in rows if r[-1] == 21}
    shapes, starts, pending = deque(), [], []
    reach = None
    timed = False
    for line in part.splitlines():
        if 'Drive mode ' in line:
            length, wave = re.search(r'Drive mode \d+ stride (\S+) .* wave (\d+)', line).groups()
            shapes.append(dict(lengthCm=float(length), wave=int(wave)))
            pending.append((shapes[-1], 'shapeWorld'))
        elif 'Cycle recovered ' in line:
            length, x = re.search(r'Cycle recovered (\S+) at X=(\S+) Y=', line).groups()
            if not shapes or 'shapeWorld' in shapes[-1] or 'recoveredX' in shapes[-1]:
                return None
            if abs(float(length)-shapes[-1]['lengthCm']) > .055:
                return None
            shapes[-1]['recoveredX'] = float(x)
        elif 'Reach timing ' in line:
            timed = True
        elif 'Reach relief ' in line and reach is None:
            # Начало сквозной серии подтверждают входная стойка и узлы.
            # Длина пробного окна включает его запасной выход, не весь путь.
            if not timed or not starts or shapes:
                return None
            x = float(re.search(r'Reach relief \S+ at X=(\S+) Y=', line)[1])
            reach = dict(startX=x, wave=None, intervals=None, reachNodes=[])
            pending.extend(((reach, 'shapeWorld'), (reach, 'timingWorld')))
        elif m := REACH_MARK.search(line):
            if not reach or m[1] != 'node':
                return None
            current, join, stop, ahead = map(int, m.groups()[2:])
            if current != join or join > stop:
                return None
            node = dict(join=join, exit=stop, ahead=bool(ahead))
            reach['reachNodes'].append(node)
            pending.append((node, 'world'))
            if not ahead:
                # Короткая волна, рассчитанная в начале длинного шага,
                # могла так и остаться запасной. Выход выбирается заново.
                reach['discardedShapes'] = len(shapes)
                shapes.clear()
            elif join == stop:
                if len(shapes) != 1 or 'discardedShapes' not in reach:
                    return None
                starts.append(reach)
                # Время выходного цикла уже проверено как часть прогноза.
                # В этом случае второй строки Gait timing у него нет.
                tail = shapes.popleft()
                tail.update(intervals=None, fromReach=True)
                starts.append(tail)
                pending.append((tail, 'timingWorld'))
                reach = None
        elif clock := road_clock(line):
            if not shapes:
                return None
            item = shapes.popleft()
            item.update(startX=clock[0][0], intervals=clock[1])
            starts.append(item)
            pending.append((item, 'timingWorld'))
        elif 'Beholder local step ' in line:
            number, x, dx, dy = re.search(
                r'Beholder local step (\d+) from X=(\S+) Y=\S+ Z=\S+ by X=(\S+) Y=(\S+) Z=', line).groups()
            if float(dy) or float(dx) <= 0.:
                return None  # Эта привязка предназначена для прямой.
            local = dict(startX=float(x), lengthCm=float(dx), localStep=int(number),
                         wave=None, intervals=None, timingWorld=None, discardedShapes=len(shapes))
            shapes.clear()
            if starts and starts[-1]['startX'] == local['startX'] and 'localStep' in starts[-1]:
                starts.pop()  # Предыдущая местная проба не прошла проверку.
            starts.append(local)
            pending.append((local, 'shapeWorld'))
        elif 'Gait frame ' in line:
            timed = False
            if not pending:
                continue
            world = float(re.search(r'Gait frame (\S+) surface ', line)[1])
            for item, key in pending:
                item[key] = world
            pending.clear()
    if pending or shapes or not starts or reach:
        return None
    for left, right in zip(starts, starts[1:]):
        if 'reachNodes' not in left:
            continue
        start, stop = left['timingWorld'], right['timingWorld']
        entry = next((r for t, r in reversed(near.items()) if t < start), None)
        exit_row = near.get(stop)
        if (not entry or not exit_row or any(r[7] or r[8] != [0, 2, 4, 6] for r in (entry, exit_row))
                or abs(entry[2][0]-offset-left['startX']) > .006):
            return None
        right['startX'] = exit_row[2][0]-offset
        left['lengthCm'] = right['startX']-left['startX']
        if left['lengthCm'] <= 0.:
            return None
    lifts = [b for a, b in zip(rows, rows[1:]) if b[-1] == 21 and b[7] and a[7] != b[7]]
    distance = data['goals']['22'][1][0]-data['goals']['21'][1][0]
    ends = [t['startX'] for t in starts[1:]] + [starts[0]['startX']+distance]
    cycles = []
    cursor = 0
    for i, (item, stop) in enumerate(zip(starts, ends)):
        if 'reachNodes' in item:
            until = item['reachNodes'][-1]['world']
            feet = [r for r in lifts[cursor:] if r[0] < until]
            if not feet or any(not item['startX'] <= r[2][0]-offset <= stop for r in feet):
                return None
        else:
            feet = lifts[cursor:cursor+4]
        order = [r[7][0] for r in feet if len(r[7]) == 1]
        if len(order) != len(feet) or set(order) != {0, 2, 4, 6}:
            return None
        at = item['shapeWorld'] if 'localStep' in item else item['timingWorld']
        # Не приписывать исполнителю отложенную или отброшенную пробу.
        if (abs(stop-item['startX']-item['lengthCm']) > .006 or
                item.get('recoveredX', item['startX']) != item['startX'] or
                not item['shapeWorld'] <= at <= feet[0][0] or (i and lifts[cursor-1][0] >= at)):
            return None
        cycles.append(dict(**item, order=order, firstLiftWorld=feet[0][0]))
        cursor += len(feet)
    return cycles if cursor == len(lifts) else None


def paired_launches(data):
    """Выдвижение пар на выходе с потолка и на обоих оборотах плиты T."""
    assert data['case'] in ('bare', 'course')
    result = []
    for goal, pairs in ((3, ((4, 6), (0, 2))), (14, ((3, 7), (1, 5))), (15, ((2, 6), (0, 4)))):
        rows = [r for r in data['rows'] if r[-1] == goal]
        groups = [list(part) for _, part in groupby(rows, key=lambda r: r[7])]
        launches = []
        for left, flight, right in zip(groups, groups[1:], groups[2:]):
            before, first, touch = left[-1], flight[0], right[0]
            moving = tuple(sorted(first[7]))
            if len(moving) != 2 or set(moving).intersection(before[8]):
                continue
            assert not before[7] and not touch[7]
            assert all(r[8] == before[8] and r[9] == 'Climb' for r in flight)
            assert set(touch[8]) == set(before[8]).union(moving)
            assert all(a[1] < b[1] for a, b in zip([before, *flight], [*flight, touch]))
            launches.append(moving)
            result.append(dict(goal=goal, moving=list(moving), grips=before[8], landed=touch[8],
                               firstCm=first[2], firstWorld=first[0], touchWorld=touch[0],
                               integrated=touch[1]-before[1], samples=len(flight)))
        assert tuple(launches) == pairs, (goal, launches)
    return result


def local_replacement(play, rows, ticks, offset, decision, start):
    """Подтвердить перестановку после отказа четырьмя отрывами и фактическим выходом."""
    # Строка Beholder local step отмечает построение пробы, не её исполнение.
    # Новая проба до первого отрыва заменяет предыдущую.
    t = decision['world']
    lifts = list(islice((i for i in range(1, len(rows)) if rows[i][0] >= t and
                         not rows[i-1][7] and rows[i][7]), 5))
    if len(lifts) < 4 or rows[lifts[0]][0] not in ticks:
        return None
    first = rows[lifts[0]]
    choices = list(re.finditer(r'Beholder local step (\d+) from X=(\S+) Y=(\S+) Z=(\S+) '
                               r'by X=(\S+) Y=(\S+) Z=(\S+)',
                               play[start:ticks[first[0]].start()]))
    if not choices:
        return None
    number, x, y, z, dx, dy, _ = choices[-1].groups()
    site = list(map(float, (x, y, z)))
    order = [rows[i][7][0] for i in lifts[:4] if len(rows[i][7]) == 1]
    if site != decision['center'] or sorted(order) != [0, 2, 4, 6]:
        return None
    # LocalStep подбирает высоту по рельефу, в журнале указано смещение в плане.
    delta = [float(dx), float(dy)]
    target = [site[k]+offset[k]+delta[k] for k in (0, 1)]
    stop = lifts[4] if len(lifts) == 5 else len(rows)
    exit_row = next((r for r in rows[lifts[3]+1:stop] if not r[7] and r[8] == [0, 2, 4, 6] and
                     math.dist(r[2][:2], target) < .006 and math.hypot(*r[3]) < .0001), None)
    if not exit_row:
        return None
    return dict(trial=int(number), candidates=len(choices), deltaXY=delta, order=order,
                firstLift=first[0], finish=exit_row[0], errorCm=math.dist(exit_row[2][:2], target))


def terrain_clocks(play, data=None):
    """Различать готовый прогноз, принятый расчёт и работу в самом кадре."""
    workers = []
    ready = {}
    frames = re.compile(r'Gait frame (\S+) surface ([\d.]+)')

    def stamp(match):
        offset = play.rfind('\n', 0, match.start())+1
        return datetime.strptime(play[offset+1:play.index(']', offset)], '%Y.%m.%d-%H.%M.%S:%f')

    def next_frame(match):
        frame = frames.search(play, match.end())
        assert frame
        return dict(world=float(frame[1]), surfaceMs=float(frame[2]))

    # Различать рассчитанный заранее стык и результат, которого дождались
    # уже стоя. Время принятия таблицы само по себе их не различает.
    if data:
        goal = re.search(r'Wish 1 to X=(\S+) Y=(\S+) Z=(\S+) ', play)
        offset = [p-float(v) for p, v in zip(data['goals']['1'][1], goal.groups())]
        rows = data['rows']
        ticks = {float(f[1]): f for f in frames.finditer(play)}

    def before_clock(item, site):
        target = [p+float(v) for p, v in zip(offset, site)]
        # Берём только завершённые выборки до кадра применения. Если
        # последняя строка ещё в движении, длительность стойки неизвестна.
        last = next(i for i in reversed(range(len(rows))) if rows[i][0] < item['world'])

        def fixed(row):
            return (not row[7] and row[8] and row[8] == rows[last][8] and
                    math.dist(row[2], target) < .01 and math.dist(row[2], rows[last][2]) < 1.e-5 and
                    all(math.hypot(*row[k]) < .0001 for k in (3, 4)))

        if not fixed(rows[last]):
            return None
        first = last
        while first and fixed(rows[first-1]):
            first -= 1
        a, b = rows[first], rows[last]
        held = dict(begin=a[0], end=b[0], world=b[0]-a[0], integrated=b[1]-a[1], samples=last-first+1)
        if a[0] in ticks and b[0] in ticks:
            begin = stamp(ticks[a[0]])
            held['wall'] = (stamp(ticks[b[0]])-begin).total_seconds()
            if 'workerIndex' in item:
                held['readyBeforeFirst'] = (begin-completed[item['workerIndex']]).total_seconds()
        return held

    completed = []
    for m in re.finditer(r'Terrain worker (\d+) intervals (\S+) ms at X=(\S+) Y=', play):
        n, ms, x = m.groups()
        key = (float(x), int(n))
        ready.setdefault(key, []).append((m.start(), len(workers)))
        completed.append(stamp(m))
        workers.append(dict(intervals=int(n), ms=float(ms), x=float(x)))
    forecasts = []
    for m in re.finditer(r'Terrain forecast at X=(\S+) Y=\S+ Z=\S+ intervals (\d+) before (\d+)', play):
        x, n, left = m.groups()
        forecasts.append(dict(x=float(x), intervals=int(n), ahead=int(left), **next_frame(m)))
    stale = [float(x) for x in re.findall(r'Terrain clock stale at X=(\S+) Y=', play)]
    mismatches = re.findall(r'Terrain (?:mismatch|deltas) [^\r\n]+', play)
    clocks = []
    for m in re.finditer(r'Terrain clock at X=(\S+) Y=(\S+) Z=(\S+) intervals (\d+) '
                         r'accepted ([01]) still ([01]) balanced ([01])', play):
        x, y, z, count, accepted, still, balanced = m.groups()
        item = dict(x=float(x), intervals=int(count), accepted=bool(int(accepted)),
                    still=bool(int(still)), balanced=bool(int(balanced)), **next_frame(m))
        if item['accepted']:
            # Не приписывать стыку расчёт, который закончился позднее,
            # или повторно использовать одну и ту же отметку готовности.
            sources = ready.get((item['x'], item['intervals']), [])
            prior = [worker for worker in sources if worker[0] < m.start()]
            assert prior, item
            sources.remove(prior[-1])
            item['workerIndex'] = prior[-1][1]
            # Это запас до применения, а не до остановки корпуса.
            item['marginWall'] = (stamp(m)-completed[item['workerIndex']]).total_seconds()
            if data and item['still']:
                item['priorStance'] = before_clock(item, (x, y, z))
        clocks.append(item)
    assert len(clocks) == play.count('Terrain clock at ')
    assert len(workers) == play.count('Terrain worker ')
    assert all(w['ms'] >= 0. and math.isfinite(w['ms']) for w in workers)
    unchanged = [[int(j), int(end)] for j, end in re.findall(r'Terrain load unchanged at (\d+)/(\d+)', play)]
    splits = [[int(j), int(end)] for j, end in re.findall(r'Forecast split recomputed (\d+)/(\d+)', play)]
    approaches = [dict(startX=float(m[1]), steps=int(m[2]), endX=float(m[3]), **next_frame(m))
                  for m in re.finditer(r'Approach forecast at X=(\S+) Y=\S+ Z=\S+ through (\d+) steps to X=(\S+) Y=', play)]
    assert len(approaches) == play.count('Approach forecast at ')
    # Не путать время фонового расчёта с максимумом игрового потока
    # от начала торможения до решения об исходной пробе.
    brakes, local = [], []
    matched = set()
    for m in re.finditer(r'Local (braking|clock) at X=(\S+) Y=(\S+) Z=(\S+) '
                         r'(?:for (\S+) s(?: retain ([01]))?|intervals (\d+) accepted ([01]) balanced ([01]))', play):
        site = tuple(map(float, m.groups()[1:4]))
        item = dict(center=list(site), **next_frame(m))
        if m[1] == 'braking':
            brakes.append(dict(item, seconds=float(m[5]), retained=m[6] == '1'))
            continue
        item.update(intervals=int(m[7]), accepted=m[8] == '1', balanced=m[9] == '1')
        if data:
            item['priorStance'] = before_clock(item, site)
            if (brakes and brakes[-1]['retained'] and brakes[-1]['center'] == list(site)
                    and len(brakes)-1 not in matched):
                begin = brakes[-1]['world']
                item['brakeIndex'] = len(brakes)-1
                matched.add(item['brakeIndex'])
                item['windowMs'] = distribution(float(f[2]) for t, f in ticks.items() if begin <= t <= item['world'])
                if not item['accepted']:
                    item['replacement'] = local_replacement(play, rows, ticks, offset, item, m.end())
        local.append(item)
    assert len(brakes) == play.count('Local braking at ') and len(local) == play.count('Local clock at ')
    narrow = []
    for m in NARROW_CLOCK.finditer(play):
        site = list(map(float, m.group(1, 2, 3)))
        item = dict(center=site, intervals=int(m[4]), accepted=m[5] == '1', balanced=m[6] == '1', **next_frame(m))
        if data and not item['accepted']:
            item['replacement'] = local_replacement(play, rows, ticks, offset, item, m.end())
        narrow.append(item)
    assert len(narrow) == play.count('Narrow clock at ')
    return dict(workers=workers, forecasts=forecasts, stale=stale, mismatches=mismatches, clocks=clocks,
                braking=brakes, local=local, narrow=narrow,
                unchangedLoads=unchanged, recomputedSplits=splits, approaches=approaches,
                recovered=[dict(lengthCm=float(length), x=float(x)) for length, x in
                           re.findall(r'Cycle recovered (\S+) at X=(\S+) Y=', play)])


def edge_forecasts(data, play):
    """Подготовка за точкой покоя, выдача следующей команды и совпадение входа."""
    events = re.compile(r'Wish (\d+) to |Wish (\d+)/27 reached at |'
                        r'Edge forecast (at|matched at) (X=\S+ Y=\S+ Z=\S+) intervals (\d+) '
                        r'(before|ready) (\d+)')
    frame = re.compile(r'Gait frame (\S+) surface ([\d.]+)')
    worker = re.compile(r'Support clock (\d+) compare 0 worker (\S+) ms')
    plans = []
    starts, orders, arrivals = {}, {}, {}
    wish = reached = 0
    for m in events.finditer(play):
        if m[1]:
            wish = int(m[1])
            orders[wish] = m.start()
            continue
        if m[2]:
            reached = int(m[2])
            arrivals[reached] = m.start()
            continue
        f = frame.search(play, m.end())
        assert f and wish > 0
        mark = dict(world=float(f[1]), surfaceMs=float(f[2]))
        site, n, value = m[4], int(m[5]), int(m[7])
        if m[3] == 'at':
            assert m[6] == 'before' and value > 0 and wish > reached
            starts[len(plans)] = m.start()
            plans.append(dict(goal=wish+1, site=site, intervals=n, ahead=value, start=mark))
        else:
            assert m[6] == 'ready' and value in (0, 1) and reached == wish-1
            source = next(p for p in reversed(plans) if p['goal'] == wish and p['site'] == site and
                          p['intervals'] == n and 'matched' not in p)
            assert mark['world'] >= source['start']['world']
            source.update(matched=mark, ready=bool(value))
    assert len(plans) == play.count('Edge forecast at ')
    assert sum('matched' in p for p in plans) == play.count('Edge forecast matched at ')
    # Номер кадра UE повторяется. Учитывать все расчёты той же длины
    # от запуска прогноза до достижения цели, включая возможную замену.
    def timestamp(offset):
        line = play.rfind('\n', 0, offset)+1
        return datetime.strptime(play[line+1:play.index(']', line)], '%Y.%m.%d-%H.%M.%S:%f')

    for index, plan in enumerate(plans):
        goal = plan['goal']
        start, order, end = starts[index], orders[goal], arrivals[goal]
        assert start < arrivals[goal-1] < order < end
        issued = timestamp(order)
        plan['leadWall'] = (issued-timestamp(start)).total_seconds()
        # Время ведётся по полному журналу. Порядок важен: расчёт можно
        # начать уже после последней метки, если раньше ещё был шанс идти прямо.
        plan['approachNodes'] = [
            dict(kind=m[1], start=int(m[2]), cursor=int(m[3]), join=int(m[4]), exit=int(m[5]),
                 ahead=bool(int(m[6])), afterForecast=m.start() > start)
            for m in REACH_MARK.finditer(play, orders[goal-1], order)]
        plan['mismatches'] = re.findall(r'Edge mismatch at [^\r\n]+', play[order:end])
        plan['deltas'] = [dict(zip(('center', 'rotationChanged', 'speed', 'spin', 'net', 'torque'),
                                  map(float, m.groups()), strict=True))
                          for m in re.finditer(r'Edge deltas center (\S+) rotation ([01]) speed (\S+) '
                                               r'spin (\S+) net (\S+) torque (\S+)', play[order:end])]
        plan['workers'] = [dict(ms=float(w[2]), beforeOrderWall=(issued-timestamp(w.start())).total_seconds())
                           for w in worker.finditer(play, start, end) if int(w[1]) == plan['intervals']]
        # ready 1 означает, что задача закончилась, в том числе отказом.
        # У Lift refused нет идентификатора задачи. Не считать отказом всей
        # команды или всей сетки отказ отдельной пробы длительности.
        plan['beforeOrder'] = dict(
            timings=[w['ms'] for w in plan['workers'] if w['beforeOrderWall'] > 0.],
            liftRefusals=[dict(index=int(m[1]), slot=int(m[2]), load=float(m[3]))
                          for m in re.finditer(r'Lift refused (\d+) slot (\d+) load (\S+)', play[start:order])])
        # У команды, дошедшей до конца, могла быть отвергнута именно
        # предсказанная траектория. Переносы и повторный поиск учитывать
        # отдельно от сопоставления входа и сообщения рабочего потока.
        rows = [r for r in data['rows'] if r[10] == goal-1]
        assert rows[0][0] == data['goals'][str(goal-1)][0]
        moving = [r for r in rows if r[7] and r[9] == 'Climb']
        if moving:
            assert rows[0][0] < moving[0][0] <= moving[-1][0] < data['goals'][str(goal)][0]
            plan.update(firstTransfer=moving[0][:2], lastTransfer=moving[-1][:2],
                        firstSlots=moving[0][7], reachWorld=data['goals'][str(goal)][0])
            # К середине перехода может начаться подбор следующей грани.
            # Отдельно оставить диагностику до первого наблюдаемого отрыва.
            lift = next(f for f in frame.finditer(play, order, end) if float(f[1]) >= moving[0][0])
            assert float(lift[1]) == moving[0][0]
            preparation = play[order:lift.start()]
            plan['beforeLift'] = dict(
                retries=preparation.count('Edge retry '),
                paths=preparation.count('Edge plan angle '),
                clocks=[int(w[1]) for w in worker.finditer(preparation)],
                conflicts=re.findall(r'(?:Shaft overlap |Surface self slot )[^\r\n]+', preparation))
        plan['newPaths'] = play.count('Edge plan angle ', order, end)
        plan['retries'] = play.count('Edge retry ', order, end)
    return plans


def course_intervals(play, begin, end, samples):
    """Интервалы журнала T при 8 Гц. Учитывать только соседние кадры по обоим признакам."""
    entries = re.finditer(r'^\[([^\]]+)\]\[ *(\d+)\]LogTemp: Verbose: Gait frame ([\d.]+) surface ([\d.]+)',
                          play, re.MULTILINE)
    previous = None
    intervals, omitted, slow = [], [], []
    for m in entries:
        world = float(m[3])
        if not begin <= world < end:
            continue
        stamp = datetime.strptime(m[1], '%Y.%m.%d-%H.%M.%S:%f')
        frame = int(m[2])
        if previous:
            time, instant, index = previous
            ms = round((stamp-instant).total_seconds()*1000.)
            step = (frame-index) % 1000
            if world-time != .125 or step != 1:
                omitted.append(dict(world=world, worldStep=world-time, frameDeltaMod1000=step, ms=ms))
            else:
                intervals.append(ms)
                if ms > 100:
                    slow.append(dict(world=world, ms=ms, surfaceMs=float(m[4])))
        previous = world, stamp, frame
    assert len(intervals)+len(omitted) == samples-1
    stats = distribution(intervals)
    assert stats['over100'] == len(slow)
    return dict(intervalMs=stats, omitted=omitted, slow=slow)


def course_profile(goals, play, exits):
    """Замеры Surface в одних границах для 13 участков и всего прохода T."""
    frames, _ = surface_frames(play)
    # На старте и у ворот замеры Surface имеются не в каждом кадре.
    # Полное время измерять между командами, а не по сумме затрат Surface.
    issued = [(int(index)-1, datetime.strptime(ts, '%Y.%m.%d-%H.%M.%S:%f'))
              for ts, index in re.findall(r'^\[([^\]]+)\]\[ *\d+\]LogTemp: Display: Wish (\d+) to ',
                                          play, re.MULTILINE)]
    assert [i for i, _ in issued] == list(range(len(goals)))
    assert all(a < b for (_, a), (_, b) in zip(issued, issued[1:]))
    result = []
    previous = 0
    for end in exits:
        begin, stop = (goals[str(i)][0] for i in (previous, end))
        section = [(t, ms) for t, ms in frames if begin <= t < stop]
        peak, _ = max(section, key=lambda item: item[1])
        result.append(dict(through=end, begin=begin, end=stop, peakWorld=peak,
                           wall=(issued[end][1]-issued[previous][1]).total_seconds(),
                           surfaceMs=distribution(ms for _, ms in section)))
        previous = end
    # Перцентиль всей трассы нельзя получить усреднением перцентилей
    # участков. Исключить также развёртывание и кадры после отметки 206 м.
    total = distribution(ms for t, ms in frames if result[0]['begin'] <= t < result[-1]['end'])
    for key in ('count', 'over100', 'over500'):
        assert sum(r['surfaceMs'][key] for r in result) == total[key]
    assert max(r['surfaceMs']['maximum'] for r in result) == total['maximum']
    wall = (issued[-1][1]-issued[0][1]).total_seconds()
    assert math.isclose(math.fsum(p['wall'] for p in result), wall)
    # Связать пик с диагностикой, напечатанной между соседними замерами.
    # Это не измерение длительности отдельных решателей: рядом могут быть
    # строки рабочих потоков. Номера кадров UE повторяются через 1000.
    peaks = {part['peakWorld']: part for part in result}
    reach = {'timed': [], 'noTiming': []}
    previous = 0
    for match in re.finditer(r'Gait frame ([\d.]+) surface ([\d.]+)', play):
        t = float(match[1])
        part = peaks.get(t)
        window = play[previous:match.start()]
        previous = match.end()
        if result[0]['begin'] <= t < result[-1]['end'] and 'Reach ' in window:
            timed = window.count('Reach timing ')
            failed = window.count('Reach geometry ')
            if timed or failed:
                # Одна запись на кадр, даже если в нём перебирали несколько
                # масштабов и скоростей. Успех относится к пробе, не к отрыву.
                reach['timed' if timed else 'noTiming'].append(dict(
                    world=t, surfaceMs=float(match[2]), timings=timed, failedScales=failed,
                    rejectedSpeeds=window.count('Reach rejected '), blocked=window.count('Reach sweep ')))
        if part is not None:
            part['peakWindow'] = dict(
                inertiaSolve=window.count('Inertia solve '), inertiaRate=window.count('Inertia rate '),
                clocks=[int(n) for n in re.findall(r'Clock \S+ -> \S+ \((\d+) trials\)', window)],
                timings=[dict(x=float(x), intervals=int(n), corrections=int(p)) for x, n, p in re.findall(
                    r'Gait timing at X=(\S+) Y=\S+ Z=\S+: (\d+) intervals, (\d+) corrections', window)])
    assert all('peakWindow' in part for part in result)
    intervals = course_intervals(play, result[0]['begin'], result[-1]['end'], total['count'])
    groups = {name: dict(frames=rows, surfaceMs=distribution(x['surfaceMs'] for x in rows),
                         sumMs=math.fsum(x['surfaceMs'] for x in rows)) for name, rows in reach.items() if rows}
    return dict(parts=result, surfaceMs=total, wall=wall, frameLog=intervals, reach=groups)


def course_costs(goals, play, exits):
    """Затраты Surface от начала желания до следующей отметки."""
    return course_profile(goals, play, exits)['parts']


def cycles(data, play):
    assert data['case'] in ('course', 'courseshift')
    marks = data['goals']
    assert math.dist(marks['23'][1], [11000., 0., 0.]) < .1
    if data['case'] == 'courseshift':
        assert data['shiftExit'] == data['rows'][-1] and len(marks) == 24
        assert math.dist(data['shifted'], [7733., 0., -65.]) < .01
    # Сравнение на одном входе независимо от порядка перебора. Проверять
    # не только координату центра, но и все точки, нагрузки и скорости.
    lines = re.findall(r'(?:Cycle |Drive mode )[^\r\n]+', play)
    tries = [i for i, s in enumerate(lines) if s.startswith('Cycle try at X=1132.000 ')]
    probes = {}
    state = None
    for i in tries:
        length, order, entry = re.search(r'length (\S+) order (\d+) (.+)', lines[i]).groups()
        pose = [entry, *lines[i+1:i+10]]
        assert pose[1].startswith('Cycle body ')
        assert {int(s.split()[2]) for s in pose[2:]} == set(range(8))
        assert all(s.startswith('Cycle foot ') and len(s.split(' points ')[1].split()) == 41 for s in pose[2:])
        assert state is None or pose == state
        state = pose
        next_line = lines[i+10]
        key = f'{float(length):g}/{order}'
        assert key not in probes
        if next_line.startswith('Cycle reason '):
            assert next_line.endswith(' length '+length) and ' at X=1132.000 ' in next_line
            probes[key] = next_line.split(' at ')[0].removeprefix('Cycle reason ')
        else:
            # Отсутствие сообщения об отказе само по себе не означает успех.
            stride = re.fullmatch(r'Drive mode \d+ stride (\S+) duration \S+ target \S+ wave 1', next_line)
            assert stride and float(stride[1]) == float(length), (key, next_line)
            probes[key] = 'geometry'
    assert probes['52/0642'] == probes['62/0624'] == 'wave-length interval 38 foot 2 link 15'
    assert probes['72/0624'] == 'wave-compression interval 22 foot 0 link 8'
    assert probes['52/0624'] == probes['38/0624'] == 'geometry'
    # Сверять каждое окно отдельно, в том числе при повторном проходе
    # через ту же точку. Последнее число (длина окна) не входит в цену.
    choices = []
    options = {}
    shorter = []
    for line in lines:
        if line.startswith('Cycle option at '):
            site, length, span, stops, changes, seconds = re.fullmatch(
                r'Cycle option at (.*) length (\S+) through (\S+) breaks (\S+) changes (\S+) time (\S+)', line).groups()
            assert length not in options and (not options or site == origin)
            origin = site
            price = list(map(float, (stops, changes, seconds, span)))
            assert all(math.isfinite(x) and x >= 0. for x in price) and price[-1] > float(length) > 0.
            options[length] = price
        if not line.startswith('Cycle selected at '):
            continue
        site, length = re.fullmatch(r'Cycle selected at (.*) length (\S+)', line).groups()
        assert length in options and site == origin
        assert options[length][:3] == min(p[:3] for p in options.values()), (site, length, options)
        choices.append(length)
        if float(length) < 52.:
            shorter.append(dict(site=site, length=length, options=options))
        options = {}
    assert choices and not options
    road = road_steps(data, play)
    assert road['22']['firstEight'] == [0, 6, 2, 4]*2
    assert road['22']['firstStarts'] == [1100., 1132., 1184.]
    # Сопоставить две геометрии уступа с точностью журнала. Знак
    # округлённого нуля у поперечной силы не означает разную нагрузку.
    entry = [re.sub(r'(?<==)-0\.000(?=\s|$)', '0.000', s) for s in state]
    return dict(probes=probes, entry=entry, selected=dict(Counter(choices)), shorter=shorter, road=road,
                seconds=[marks[str(i+1)][0]-marks[str(i)][0] for i in (21, 22)])


def low_passage(data, play):
    """Отметка 24: проследить фактический проход под перекрытием после местной перестановки."""
    _, start, section = play.partition('Wish 24 to ')
    section, end, _ = section.partition('Wish 24/27 reached at ')
    assert start and end
    # Координаты в журнале мировые, в rows — от начала стенда T.
    exit_x = float(re.match(r'X=(\S+)', section)[1])
    origin = exit_x-data['goals']['24'][1][0]
    rows = [r for r in data['rows'] if r[10] == 23]
    nominal = rows[0][2][2]
    lowered = [r for r in rows if r[2][2] <= nominal-43.99]
    assert lowered and abs(rows[-1][2][2]-nominal) < .1
    assert all(b[1] > a[1] for a, b in zip(rows, rows[1:]))
    first, last = lowered[0], lowered[-1]
    assert first[2][0]+200. < last[2][0] < rows[-1][2][0]
    assert all(len(r[8]) >= 3 for r in lowered)
    return dict(reserveX=[float(x) for x in re.findall(r'Reach reserve before low passage at X=(\S+)', section)],
                recovery=section.count('Recovery: replanning'), dropCm=nominal-min(r[2][2] for r in rows),
                loweredX=[origin+r[2][0] for r in (first, last)], samples=len(lowered),
                world=last[0]-first[0], integrated=last[1]-first[1], exitX=exit_x)


def shore_clocks(data, play):
    """На берегу отделить работу текущего тика от расчёта таблицы в другом потоке."""
    if not data.get('arcs') or 'arrival' not in data or 'frameTimes' not in data:
        return []
    start = data['arcs'][-1]['caught'][0]
    ticks = data['frameTimes']
    index = {round(r[0], 6): i for i, r in enumerate(ticks) if r[0] >= start}
    events = []
    pending = []
    for m in re.finditer(r'Narrow (forecast|clock) at X=(\S+) Y=\S+ Z=\S+ intervals (\d+) '
                         r'(?:before (\d+)|accepted ([01]) balanced ([01]))|'
                         r'Gait timing at X=(\S+) Y=\S+ Z=\S+: (\d+) intervals,|'
                         r'Gait frame ([\d.]+) surface ([\d.]+)', play):
        if not m[9]:
            if m[1]:
                item = dict(kind=m[1], x=float(m[2]), intervals=int(m[3]))
                if m[4]:
                    item.update(before=int(m[4]))
                else:
                    item.update(accepted=bool(int(m[5])), balanced=bool(int(m[6])))
            else:
                item = dict(kind='synchronous', x=float(m[7]), intervals=int(m[8]))
            pending.append(item)
            continue
        i = index.get(float(m[9]))
        if i is not None and i > 0:
            t, stamp, dt, physical = ticks[i]
            for item in pending:
                item.update(world=t, surfaceMs=float(m[10]), callbackMs=1000.*(stamp-ticks[i-1][1]),
                            worldMs=dt*1000., physicalMs=(physical-ticks[i-1][3])*1000.)
                events.append(item)
        pending.clear()
    return events


def ground_survey(data, play):
    """Доказательства прохода и перестройки по физической позе, независимо от результата поиска."""
    case, rows = data['case'], data['rows']
    surveys = []
    for m in re.finditer(r'Ground survey (ready|exhausted) to [^\n]*?: (\d+) cells, (\d+) expanded, '
                         r'(\d+) slices, peak ([\d.]+) ms, retries (\d+), waypoints (\d+) cut ([\d.]+)', play):
        cells, nodes, slices, peak, tries, points, cut = map(float, m.groups()[1:])
        assert slices > 1 and 0 < nodes <= 32*slices and 0. < peak and 0 <= tries <= 3
        surveys.append(dict(found=m[1] == 'ready', cells=int(cells), nodes=int(nodes), slices=int(slices),
                            peakMs=peak, retries=int(tries), points=int(points), cutCm=cut))
    assert not data['fieldPeak'] and not data['repeats'] and data['slip'] < .01
    assert len(surveys) == play.count('Ground survey ready')+play.count('Ground survey exhausted')
    clocks = re.findall(r'Detour clock at [^\n]+ accepted ([01]) balanced [01]', play)
    result = dict(search=surveys, forecasts=play.count('Detour forecast at '),
                  clocks=len(clocks), accepted=clocks.count('1'))
    if case == 'barrier':
        assert surveys and not any(s['found'] for s in surveys) and 'Stand 5 stopped' in play
        assert 'нет безопасного обхода' in play and data['blocked'][2][0] < 94.
        return dict(result, blocked=data['blocked'])
    assert len(rows) == data['frames'] == data['coupled']
    assert all(a[0] < b[0] and a[1] < b[1] for a, b in zip(rows, rows[1:]))
    assert all(r[5] and not r[6] and len(r[8]) >= 3 for r in rows)
    # Перестройка и расширение стойки не должны сбрасывать порядок шага.
    moving = []
    steps = []
    for a, b in zip(rows, rows[1:]):
        if not b[7]:
            continue
        assert len(b[7]) == 1 and sorted(b[7]+b[8]) == [0, 2, 4, 6]
        moving.append(math.dist(a[2], b[2]))
        if a[7] != b[7]:
            steps.append(b[7][0])
    assert len(steps) == data['swings'] and all(a != b for a, b in zip(steps, steps[1:]))
    result.update(order=steps, movingFrames=len(moving), minAdvanceCm=min(moving))
    assert all(s['found'] and s['points'] and s['cells'] for s in surveys)
    assert data['wall'] == [594., 0., 0.] and math.dist(data['arrival'][2], (2000., 0., 0.)) < .11
    assert 'Stand 5 stopped' not in play and 'Stand 5 finished' in play
    assert len(surveys) == 1+int(case == 'farswap') == 1+play.count('Ground survey replanning at ')
    # Исполнитель может вызвать поиск несколько раз за кадр. Время
    # ожидания до готовности измеряем по часам, а не по числу порций.
    marks = []
    for match in re.finditer(r'Ground survey (ready|replanning) ', play):
        frame = re.search(r'Gait frame ([\d.]+) surface ', play[match.end():])
        assert frame
        marks.append((match[1], float(frame[1])))
    assert [k for k, _ in marks] == ['ready']+(['replanning', 'ready'] if case == 'farswap' else [])
    begin = rows[0][0]
    waits = []
    for kind, world in marks:
        if kind == 'replanning':
            begin = world
            continue
        held = [r for r in rows if begin <= r[0] <= world]
        assert held[0][0] == begin < world == held[-1][0]
        assert all(r[8] == [0, 2, 4, 6] and not r[7] and math.dist(r[2], held[0][2]) < .001
                   and max(math.hypot(*r[3]), math.hypot(*r[4])) < .001 for r in held)
        integrated = held[-1][1]-held[0][1]
        assert abs(integrated-(world-begin)) < 1.e-6
        waits.append(dict(begin=begin, ready=world, center=held[0][2], samples=len(held),
                          world=world-begin, integrated=integrated))
    result['waits'] = waits
    passage = [r for r in rows if 144. <= r[2][0] <= 1044.]
    assert passage[0] == data['around'] and passage[-1][2][0] > 1010.
    side = 1 if passage[0][2][1] > 0. else -1
    assert all(side*r[2][1] > 330. for r in passage)
    if case == 'farmirror':
        assert side == -1
    if case == 'farswap':
        lost = data['lost']
        assert lost[0] < waits[1]['begin'] < waits[1]['ready'] < passage[0][0] and side*lost[2][1] < -45.
        result.update(lost=lost[2], formerSideCm=max(-side*r[2][1] for r in rows))
    if 'squares' in data:
        stance = []
        times = {r[0]: r for r in rows}
        for square in data['squares']:
            r = times[square['time']]
            assert r[2] == square['center'] and not r[7] and r[8] == [0, 2, 4, 6]
            assert len(square['tips']) == 4 and all(len(t) == 3 for t in square['tips'])
            centers = [[math.fsum(c)/3. for c in zip(*tips)] for tips in square['tips']]
            # Номер гнезда не задаёт обход по периметру. Не включать
            # диагонали квадрата в полуширину даже при повороте корпуса.
            cx, cy = (math.fsum(c)/4. for c in list(zip(*centers))[:2])
            centers.sort(key=lambda p: math.atan2(p[1]-cy, p[0]-cx))
            spans = [math.dist(p[:2], q[:2])/2. for p, q in zip(centers, centers[1:]+centers[:1])]
            stance.append(dict(beat=square['beat'], x=r[2][0], halfCm=spans))
        assert stance and all(a['beat'] < b['beat'] for a, b in zip(stance, stance[1:]))
        assert stance[-1]['beat'] == data['swings']
        assert all(abs(span-105.) < .01 for span in stance[-1]['halfCm'])
        compact = [s for s in stance if all(abs(span-80.) < .01 for span in s['halfCm'])]
        assert compact and compact[-1]['beat'] < stance[-1]['beat']
        result.update(lastCompact=compact[-1], exitStances=stance[-16:])
    result.update(side=side, minSideCm=min(side*r[2][1] for r in passage),
                  distanceCm=math.fsum(math.dist(a[2], b[2]) for a, b in zip(rows, rows[1:])),
                  rest=final_rest(data))
    return result


def review(path):
    data = json.loads(path.read_bytes())
    assert data['passed'] and not data['finalPIE'] and not data['repeats']
    trace = path.parent.parent/(path.stem+'.verbose')
    before, begin, play = trace.read_text(encoding='utf8', errors='replace').partition(
        'UWorldPartition::PostDuplicatePIE started')
    assert begin and play.count('BeginTearingDown for ') == 1
    for error in ('Error:', 'Fatal error', 'Ensure condition failed', 'Traceback (most recent call last)',
                  'Frame split refused', 'Drive commit refused', 'Surface commit refused', 'Live physics constraint at'):
        assert error not in play, (path, error)
    if 'plate' in data:
        assert 'Stand 13 stopped' not in play and 'Surface preflight refused' not in play
        assert 'Surface readback slot' not in play and 'Surface pose refused' not in play
    if data['case'] in ('bare', 'course', 'courseshift'):
        result = dict(road=road_steps(data, play)) if data['case'] == 'bare' else cycles(data, play)
        if data['case'] == 'bare':
            result['road']['22']['cycles'] = approach_cycles(data, play)
        if data['case'] != 'courseshift':
            result['launches'] = paired_launches(data)
            result['terrain'] = terrain_clocks(play, data)
            result['edges'] = edge_forecasts(data, play)
            result['forecast'] = forecast_report(play)
            result['passage'] = low_passage(data, play)
            result['stages'] = stage_report(play, data['goals']['0'][0], data['goals']['26'][0])
            if 'series' in data:
                result['series'] = frame_series(path, data, play)
        return result
    if 'timingReplay' in data:
        assert '-UseFixedTimeStep' in before and '-FPS=32 ' in before and '-nullrhi' in before
        return ceiling_replay(path, data, play)
    if data['case'].endswith('realview'):
        assert '-UseFixedTimeStep' not in before and '-FPS=' not in before and '-RenderOffscreen' in before
    result = timing(data, play)
    if data['case'].startswith(('vine', 'gap')):
        clocks = shore_clocks(data, play)
        if clocks:
            result['shoreClocks'] = clocks
    if data['case'] in ('farwall', 'farmirror', 'farswap', 'barrier'):
        result['detour'] = ground_survey(data, play)
    if 'series' in data:
        result['series'] = frame_series(path, data, play)
    return result


if __name__ == '__main__':
    if not sys.argv[1:]:
        raise SystemExit('Укажите Parity/<сценарий>.json. Рядом с Parity нужен <сценарий>.verbose.')
    for path in map(Path, sys.argv[1:]):
        print(json.dumps(dict(report=path.name, **review(path))))
