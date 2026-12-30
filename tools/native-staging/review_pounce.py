"""Независимая проверка прыжка по журналу UE и записи check_linked_gait.

Вызов: python review_pounce.py <отчёт.json> <журнал.verbose>. Нужен NumPy.
"""
import json
import math
import re
import sys
from itertools import groupby
from pathlib import Path

import numpy as np


def integrate(play, flights, rows):
    # Восстанавливаем скорость центра масс только из реакций опор.
    # Не берём скорости или границы торможения из решения оптимизатора.
    text = re.findall(r'Bound span ([^\r\n]+)', play)
    spans = np.array([line.split() for line in text], dtype=float)
    n = len(spans)
    assert n and spans.shape == (n, 27) and np.isfinite(spans).all()
    assert np.array_equal(spans[:, 0], np.arange(n))
    mask = spans[:, 1].astype(int)
    assert np.array_equal(mask, spans[:, 1]) and ((mask >= 0) & (mask <= 15)).all()
    dt = spans[:, 2]
    loads = spans[:, 3:].reshape(n, 4, 2, 3)
    assert (dt > 0).all() and (loads[:, :, :, 2] >= -.0001).all()
    for k in range(4):
        assert not loads[(mask & (1 << k)) == 0, k].any()
    peak = np.linalg.norm(loads, axis=-1).max(axis=(0, 2))
    assert peak.max() <= 15000.01
    ends = loads.sum(axis=1)/580.
    ends[:, :, 2] -= 9.8
    a = dt[:, None]*ends[:, 0]
    b = dt[:, None]*(ends[:, 1]-ends[:, 0])/2
    v = np.vstack([np.zeros(3), np.cumsum(a+b, axis=0)])
    t = np.r_[0., np.cumsum(dt)]
    assert np.linalg.norm(v[-1]) < .00001
    # Взять минимум и между узлами: ноль продольного ускорения
    # может попасть внутрь интервала перед самой остановкой.
    root = np.divide(-a[:, 0], 2*b[:, 0], out=np.zeros(n), where=b[:, 0] != 0.).clip(0., 1.)
    minimum = min(v[:, 0].min(), (v[:-1, 0]+root*(a[:, 0]+root*b[:, 0])).min())
    assert minimum >= -.00001, minimum
    takeoffs = np.flatnonzero((mask[1:] == 0) & (mask[:-1] != 0))+1
    touches = np.flatnonzero((mask[1:] != 0) & (mask[:-1] == 0))+1
    assert len(takeoffs) == len(touches) == len(flights)
    # При передаче готового прогноза первый кадр может уже включать
    # часть приседа. Синхронизируем часы по первой границе отрыва.
    zero = rows[flights[0]['lift']]['row'][1]-t[takeoffs[0]]
    # Сверить также разрезанные кадры со всеми тремя компонентами скорости.
    times = np.array([q['row'][1]-zero for q in rows])
    assert -.00001 <= times[0] < .35
    # На стыке опубликован конец предыдущего интервала. Время в журнале
    # округлено при печати длительностей, учитываем ошибку суммирования.
    index = np.clip(np.searchsorted(t, times-1.e-8)-1, 0, n-1)
    u = np.clip((times-t[index])/dt[index], 0, 1)[:, None]
    predicted = v[index]+u*(a[index]+u*b[index])
    actual = np.array([q['row'][4] for q in rows])*.01
    error = np.linalg.norm(actual-predicted, axis=1).max()
    assert error < .00001, error
    # Интеграл скорости квадратичного профиля. Начало отсчёта привязываем
    # к измеренному центру масс, а не к центру шара и не к финишу.
    steps = dt[:, None]*(v[:-1]+a/2+b/3)
    positions = np.vstack([np.zeros(3), np.cumsum(steps, axis=0)])
    predicted_pos = positions[index]+dt[index, None]*u*(v[index]+u*(a[index]/2+u*b[index]/3))
    actual_pos = np.array([q['center'] for q in rows])
    displacement = actual_pos-actual_pos[0]-(predicted_pos-predicted_pos[0])*100.
    position_error = np.linalg.norm(displacement, axis=1).max()
    assert position_error < .001, position_error
    # Сравниваем только внутри манёвра: в начальной и конечной стойках
    # исполнитель может уже публиковать статическое распределение веса.
    moving = (times > 1.e-8) & (times < t[-1]-1.e-8)
    actual_loads = np.array([q['reactions'][::2] for q in rows])
    expected = loads[index, :, 0]+u[:, :, None]*(loads[index, :, 1]-loads[index, :, 0])
    force_error = np.linalg.norm((expected-actual_loads)[moving], axis=2).max()
    assert force_error < .001, force_error
    for f, start, end in zip(flights, takeoffs, touches):
        assert abs(times[f['lift']]-t[start]) < .00001 and abs(times[f['touch']]-t[end]) < .00001
        assert abs(np.linalg.norm(v[start, :2])-f['speed']) < .00001
    low = [0.]
    minima = []
    for j, (end, start) in enumerate(zip(touches[:-1], takeoffs[1:])):
        points = []
        for i in range(end, start):
            x, y, z = (arr[i, :2] for arr in (v, a, b))
            roots = np.roots([2*z@z, 3*y@z, y@y+2*x@z, x@y])
            for s in (0., 1., *(r.real for r in roots if abs(r.imag) < 1.e-8 and 0. < r.real < 1.)):
                points.append((np.linalg.norm(x+s*(y+s*z)), i+s, t[i]+s*dt[i]))
        speed, position, when = min(points)
        low.append(position)
        entry, leave = (np.linalg.norm(v[i, :2]) for i in (end, start))
        assert speed >= entry*.85 and leave > entry+.1
        history = [s for s, _, _ in sorted(points, key=lambda p: p[1])]
        braking = np.maximum(0., -np.diff(history)).sum()
        assert abs(braking-(entry-speed)) < .00001, (braking, entry-speed)
        impulse = (loads[end:start, :, :, :2].mean(axis=2)*dt[end:start, None, None]).sum(axis=(0, 1))
        change = np.subtract(rows[flights[j+1]['lift']]['row'][4][:2],
                             rows[flights[j]['touch']]['row'][4][:2])
        assert np.linalg.norm(change*(580./100.)-impulse) < .001
        minima.append(dict(entry=entry, speed=speed, exit=leave, retained=speed/entry,
                           totalBrakingMps=braking, impulseXYNs=impulse.tolist(),
                           afterTouch=when-t[end], untilLift=t[start]-when))
    low.append(float(n))
    shares = []
    for j, (start, end) in enumerate(zip(takeoffs, touches)):
        axis = v[start, :2]/np.linalg.norm(v[start, :2])
        for kind, left, right, sign in [('launch', low[j], start, 1.), ('brake', end, low[j+1], -1.)]:
            lo = np.clip(left-np.arange(n), 0., 1.)
            hi = np.clip(right-np.arange(n), 0., 1.)
            # У линейной реакции среднее за интервал равно значению в середине.
            mid = (lo+hi)[:, None, None]*.5
            force = loads[:, :, 0]+mid*(loads[:, :, 1]-loads[:, :, 0])
            impulses = (force[:, :, :2] @ (sign*axis))*((hi-lo)*dt)[:, None]
            slots = impulses.sum(axis=0)
            four, total = impulses[mask == 15].sum(), slots.sum()
            assert .5*total < four < total
            middle = (times >= np.interp(left, np.arange(n+1), t)) & (times <= np.interp(right, np.arange(n+1), t))
            joint = ((actual_loads[middle, :, :2] @ (sign*axis)) > 1.).all(axis=1)
            shares.append(dict(jump=j+1, kind=kind, slots=slots.tolist(), four=four, total=total,
                               ratio=four/total, jointFrames=int(joint.sum())))
    landings = [np.linalg.norm(loads[i:k], axis=-1).max() for i, k in zip(touches, [*takeoffs[1:], n])]
    return dict(intervals=n, seconds=t[-1], firstAt=times[0], maxErrorMps=error, maxErrorN=force_error,
                maxErrorCm=position_error, minSystemMps=minimum,
                peakN=peak.tolist(), landingPeaksN=landings,
                systemRiseMps2=ends[:, :, 2].max(), fourRiseMps2=ends[mask == 15, :, 2].max()*580./540.,
                between=minima, shares=shares)


def review(data, play):
    assert data['passed'] and not data['finalPIE'] and not data['fieldPeak']
    assert not data['slip'] and not data['repeats'] and data['rate'] <= 3500.01
    assert 'Bound preview matched' in play and not any(s in play for s in (
        'Bound preview expired', 'Bound refused before takeoff', 'Bound rejected', 'Live physics at '))
    rows, flights = data['bounds'], data['flights']
    case = data['case']
    assert min(data['rest'][i]-data['arrival'][i] for i in (0, 1)) >= .6
    assert len(data['basins']) == len(flights)+1
    states = [k for k, _ in groupby(sorted(q['row'][8]) for q in rows)]
    assert states[0] == states[-1] == [0, 2, 4, 6] and states.count([]) == len(flights)
    if case == 'bounddiagonal':
        assert [len(s) for s in states] == [4, 3, 2, 0, 2, 3, 4]
        assert 2 in states[2] and 4 in states[4]
    assert all(not q['row'][6] and not any(q['forces'][1::2]) for q in rows)
    assert rows[-1]['stored'] < .001 and min(rows[-1]['lost'], rows[-1]['returned']) > 0.
    result = integrate(play, flights, rows)
    if case.startswith(('boundstance', 'boundraised', 'boundrun')):
        near, far = data['edges']
        assert far > near and len(flights) == (3 if case.startswith('boundrun') else 1)
        assert abs(data['startHeightCm']-(105. if case.startswith('boundstance') else 267.)) < .001
        assert flights[-1]['travel']+.001 >= far-near
        # Измерять вылет шара отдельно от переноса всех четырёх кистей.
        left, right = (rows[flights[-1][k]] for k in ('front_off', 'rear_on'))
        assert all(sorted(q['row'][8]) == [0, 2, 4, 6] for q in (left, right))
        margins = [min(near-h[0] for h in left['feet'][::2]), min(h[0]-far for h in right['feet'][::2])]
        assert min(margins) > 0.
        # Границы полёта и горизонтальную дальность берём из поз UE.
        # Центр шара может пройти кромку ещё до освобождения последних опор.
        lift, touch = (rows[flights[-1][k]]['row'] for k in ('lift', 'touch'))
        assert math.dist(lift[2][:2], touch[2][:2]) >= far-near
        assert abs(math.dist(lift[2][:2], touch[2][:2])-flights[-1]['travel']) < .001
        assert sorted(lift[8]) == [0, 2] and sorted(touch[8]) == [4, 6]
        assert max(left['hand_dx']) < 0. < min(right['hand_dx'])
        for q in rows:
            on_far_side = q['row'][1] >= touch[1]
            for slot in q['row'][8]:
                x = q['feet'][slot][0]
                assert x >= far if on_far_side else x <= near
        assert min(q['row'][3][0] for q in rows) >= -.001
        # У опоры меняется и пассивная нагрузка. Предел изменения вектора
        # относится только к приводу в мировых осях, даже при снижении тяги.
        drive = np.array([q['drive'] for q in rows])
        dt = np.diff([q['row'][1] for q in rows])
        assert (dt >= -1.e-8).all()
        moving = dt > .00001
        change = np.linalg.norm(np.diff(drive, axis=0), axis=2)[moving]/dt[moving, None]
        active = np.linalg.norm(drive, axis=2)
        falling = np.diff(active, axis=0)[moving] < 0.
        assert change.max() <= 3500.01 and abs(change.max()-data['rate']) < .001
        height = data['startHeightCm']
        last_air = rows[flights[-1]['lift']:flights[-1]['touch']+1]
        result.update(edgesCm=data['edges'], startHeightCm=data['startHeightCm'], wristMarginsCm=margins,
                      lastFlightXCm=[lift[2][0], touch[2][0]],
                      lastFlightHeightsCm=[height+lift[2][2], height+max(q['row'][2][2] for q in last_air),
                                           height+touch[2][2]],
                      lastReleaseDxCm=left['hand_dx'], lastReplantDxCm=right['hand_dx'],
                      firstLowSampleJ=rows[data['basins'][0][1]]['stored'],
                      activePeakSampleN=active.max(axis=0).tolist(),
                      fallingRateSampleNps=change[falling].max(initial=0.),
                      lowSampleCm=[b[4]+height for b in data['basins']],
                      peakSpinSampleRadS=max(math.hypot(*q['rotation_rate']) for q in rows),
                      minBallSampleMps=min(q['row'][3][0] for q in rows)*.01)
    # Углы UE в градусах, порядок Rotator.to_tuple(): крен, тангаж, курс.
    angles = np.radians([q['orientation'] for q in rows])
    upright = np.cos(angles[:, 0])*np.cos(angles[:, 1])
    assert upright.min() > 0. and np.linalg.norm(angles[-1, :2]) < .00001
    result['tiltDeg'] = math.degrees(math.acos(min(1., upright.min())))
    result['takeoffAnglesDeg'] = [rows[f['lift']]['orientation'] for f in flights]
    result.update(states=states, frames=data['frames'], flights=flights, finishCm=data['arrival'][2],
                  waitSeconds=data.get('waitSeconds', 0.), yaw=rows[-1]['orientation'][2],
                  rate=data['rate'], returnedJ=rows[-1]['returned'], lostJ=rows[-1]['lost'],
                  peakCm=max(p['row'][2][2]+data['startHeightCm'] for p in rows if not p['row'][8]),
                  scales=sorted({r['playback'] for r in rows}))
    # Первый кадр «цель достигнута» может уже включать удержание стойки.
    elapsed = data['arrival'][1]-rows[0]['row'][1]+result['firstAt']
    assert -.00001 <= elapsed-result['seconds'] <= .7
    if case.endswith('normal'):
        assert len(result['scales']) == 2 and result['scales'][0] < 1.
    else:
        assert result['scales'] == [1.]
    patterns = re.findall(r'Bound selected (\d+) of (\d+) apex ([\d.]+) retained ([\d.]+) rise ([\d.]+)', play)
    (pattern, count, apex, retained, rise), = patterns
    result.update(pattern=int(pattern), solutions=int(count), apexM=float(apex), riseMps2=float(rise))
    # При четырёх опорах нижние кисти неподвижны. На меньшем числе опор
    # реакций недостаточно для выделения ускорения группы массой 540 кг.
    assert result['fourRiseMps2'] <= float(rise)+.00001
    if len(flights) > 1:
        assert abs(float(rise)-result['fourRiseMps2']) < .00001
    assert abs(float(retained)-min((m['retained'] for m in result['between']), default=1.)) < .000001
    impulses = re.findall(r'Bound impulse (\d+) (\w+) four ([\d.-]+) total ([\d.-]+) slots ([\d .-]+)', play)
    frame_dt = np.median(np.diff([q['row'][0] for q in rows]))
    straight = case in ('bound', 'boundseries', 'boundseriesview') or case.startswith(
        ('boundstance', 'boundraised', 'boundrun'))
    check_joint = straight and frame_dt < 1./89.
    for (idx, name, four, total, slots), part in zip(impulses, result['shares'], strict=True):
        assert int(idx)+1 == part['jump'] and name == part['kind']
        assert math.dist([float(x) for x in (four, total, *slots.split())],
                         [part['four'], part['total'], *part['slots']]) < .0001
        a, b, c, d = part['slots']
        if case.startswith('bounddiagonal'):
            assert max(a, b, c, d) == (b if name == 'launch' else c)
        elif case.startswith(('boundseries', 'boundcurve', 'boundstance', 'boundraised', 'boundrun')) or case in ('bound', 'boundview', 'boundnormal'):
            back, front = (a+b, c+d) if name == 'launch' else (c+d, a+b)
            assert back > front > 0.
            if check_joint:
                assert part['jointFrames'] > 0
    carries = re.findall(r'Bound carry \d+ entry ([\d.]+) minimum ([\d.]+) exit ([\d.]+)', play)
    for parts, m in zip(carries, result['between'], strict=True):
        assert math.dist(list(map(float, parts)), [m['entry'], m['speed'], m['exit']]) < .000001
    landings = re.findall(r'Bound landing (\d+) compression ([\d.]+) flight ([\d.]+)', play)
    result['compressionSeconds'] = []
    result['approach'] = []
    for j, ((idx, comp, travel), flight) in enumerate(zip(landings, flights, strict=True)):
        assert j == int(idx) and abs(float(travel)*100.-flight['travel']) < .001
        assert float(comp) > .18
        result['compressionSeconds'].append(float(comp))
        air = rows[flight['lift']:flight['touch']+1]
        assert len(air) > 2 and all(not any(q['forces']) for q in air[1:-1])
        assert max(math.dist(q['moment'], air[0]['moment']) for q in air) < .005
        # Положение будущего захвата берём из фактической постановки.
        # Даже кисти, которые касаются последними, должны готовиться в полёте.
        planted = rows[flight['rear_on']]
        def distance_to_grips(sample):
            return [math.dist(sample['feet'][k], planted['feet'][k]) for k in (0, 2, 4, 6)]
        before, remaining = map(distance_to_grips, (air[0], air[-1]))
        assert all(b < a for a, b in zip(before, remaining))
        assert all(remaining[k//2] < .001 for k in air[-1]['row'][8])
        result['approach'].append(dict(atLiftCm=before, atTouchCm=remaining,
                                       toFourSeconds=planted['row'][1]-air[-1]['row'][1]))
        if j < len(result['between']):
            assert flight['min_to_lift'] >= result['between'][j]['speed']-.000001
            assert result['between'][j]['afterTouch'] < float(comp)
    return result


if __name__ == '__main__':
    assert not sys.flags.optimize
    report, journal = map(Path, sys.argv[1:])
    print(json.dumps(review(json.loads(report.read_bytes()), journal.read_text(encoding='utf8', errors='replace')),
                     ensure_ascii=False, indent=2))
