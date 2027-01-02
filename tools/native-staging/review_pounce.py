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
    assert (dt > 0).all()
    linked = 'Bound handover ' in play
    initial = np.zeros(3)
    if linked:
        (stamp, vx, vy, vz, wrist), = re.findall(r'Bound handover ([\d.]+) system ([\d.-]+) ([\d.-]+) ([\d.-]+) wrist ([\d.]+)', play)
        initial = np.array([vx, vy, vz], dtype=float)*.01
        assert initial[0] > 0.
        (slot, speed, spin, cost), = re.findall(r'Bound live swing (-?\d+) speed ([\d.]+) spin ([\d.]+) accepted 1 compute ([\d.]+)', play)
        assert (int(slot) < 0) == (mask[0] == 15)
        assert int(slot) == -1 or (int(slot) in (0, 2, 4, 6) and mask[0] == 15 ^ (1 << (int(slot)//2)) and float(wrist) > 0.)
    else:
        assert (loads[:, :, :, 2] >= -.0001).all()
    for k in range(4):
        assert not loads[(mask & (1 << k)) == 0, k].any()
        if linked:
            # Отрицательная реакция разрешена до освобождения только
            # у входного захвата. Новая опора её не наследует.
            release = np.flatnonzero((mask & (1 << k)) == 0)[0]
            assert (loads[:release, k, :, 2] >= min(0., loads[0, k, 0, 2])-.0001).all()
            assert (loads[release:, k, :, 2] >= -.0001).all()
    peak = np.linalg.norm(loads, axis=-1).max(axis=(0, 2))
    assert peak.max() <= 15000.01
    ends = loads.sum(axis=1)/580.
    ends[:, :, 2] -= 9.8
    a = dt[:, None]*ends[:, 0]
    b = dt[:, None]*(ends[:, 1]-ends[:, 0])/2
    v = initial+np.vstack([np.zeros(3), np.cumsum(a+b, axis=0)])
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
    if linked:
        assert abs(zero-float(stamp)) < .00001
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
        lift, touch = (rows[f[key]]['row'][2] for key in ('lift', 'touch'))
        assert abs(math.dist(lift[:2], touch[:2])-f['travel']) < .001
    # При редком тике последняя публикация на четырёх опорах может попасть
    # между видимыми кадрами. Независимо найти конец четвёрки в журнале.
    releases = {}
    for line in re.findall(r'Bound release ([^\r\n]+)', play):
        arc, when, speed, vz, force, *dx = map(float, line.split())
        j = int(arc)
        assert j == arc and 0 < j < len(flights) and j not in releases
        start, end = touches[j-1], takeoffs[j]
        last = start+np.flatnonzero(mask[start:end] == 15)[-1]+1
        assert mask[last] == 3 and np.linalg.norm(loads[last-1, 2:, 1], axis=1).max() < .001
        assert abs(when-zero-t[last]) < .00001 and abs(speed-np.linalg.norm(v[last, :2])) < .00001
        assert 0. < flights[j]['speed']-speed < speed and len(dx) == 4 and vz > 0. > max(dx) and 0. <= force < .001
        left, right = flights[j-1]['rear_on'], flights[j]['lift']
        assert flights[j]['front_off'] == left == right-1 and times[left] < t[last] < times[right]
        releases[j] = dx
    stride = {}
    first = 0
    last = n
    if 'Bound stride ' in play:
        (handoff, ball, system), = re.findall(r'Bound stride (\d+) ball ([\d.]+) system ([\d.]+)', play)
        first = int(handoff)
        assert 0 < first < takeoffs[0] and mask[first-1] == mask[first] == 15
        sequence = [k for k, _ in groupby(mask[:first].tolist())]
        if linked and sequence[0] != 15:
            sequence.insert(0, 15)
        cycles = 1 if linked else 2
        assert sequence[::2] == [15]*(4*cycles+1) and sorted(sequence[1::2]) == sorted([7, 11, 13, 14]*cycles)
        # Если в кадре пропущен взмах, между четырьмя старыми и четырьмя
        # новыми опорами должна разгрузиться ровно одна перемещённая кисть.
        def missed_steps(start, end):
            missed = []
            for i in range(start+1, end+1):
                if len(rows[i-1]['row'][8]) != 4 or len(rows[i]['row'][8]) != 4:
                    continue
                moved = [k for k in range(0, 8, 2) if math.dist(rows[i-1]['feet'][k], rows[i]['feet'][k]) > .001]
                inside = mask[(t[:-1] >= times[i-1]-1.e-8) & (t[1:] <= times[i]+1.e-8)]
                free = {2*k for k in range(4) if ((inside & (1 << k)) == 0).any()}
                assert set(moved) == free and len(free) <= 1
                if moved:
                    missed.append(i)
            return missed
        frame = np.argmin(abs(times-t[first]))
        assert abs(times[frame]-t[first]) < .00001 and abs(rows[frame]['row'][2][0]-(130. if linked else 200.)) < .002
        assert abs(rows[frame]['row'][3][0]*.01-float(ball)) < .00001
        assert abs(v[first, 0]-float(system)) < .00001
        # При переходе со шага подвеска ещё не сжата. Сравниваем векторы
        # каждой из четырёх реакций до и после стыка с измеренной тягой.
        drive = np.asarray(rows[frame]['drive'][::2])
        entry_loads = np.stack([loads[first-1, :, 1], loads[first, :, 0]])
        handoff_error = np.linalg.norm(entry_loads-drive-[0., 0., 98.], axis=2).max()
        assert handoff_error < .001, handoff_error
        # От последнего шага до отрыва проверять и внутренние экстремумы.
        window = slice(first, takeoffs[0])
        bottom = min(v[first:takeoffs[0]+1, 0].min(),
                     (v[:-1, 0]+root*(a[:, 0]+root*b[:, 0]))[window].min())
        assert bottom >= v[first, 0]-.00001 and v[first, 0] > .2
        assert v[1:first, 0].min() > 0.
        # Движение кистей меняет скорость шара относительно центра масс.
        # Проверяем их раздельно на участке от конца шага до полного отрыва.
        launch = rows[frame:flights[0]['lift']+1]
        min_ball = min(q['row'][3][0] for q in launch)*.01
        assert min_ball >= .95*float(ball)-.00001, min_ball
        assert all(sorted(q['row'][8]) == [0, 2, 4, 6] for q in rows[frame:flights[0]['front_off']+1])
        stride = dict(walk=dict(intervals=first, seconds=t[first], frame=int(frame), handoffErrorN=handoff_error,
                                systemMps=v[first, 0], ballMps=float(ball), minimumMps=bottom,
                                minBallSampleMps=min_ball, angularRadS=rows[frame]['rotation_rate'],
                                slots=[2*((15-k).bit_length()-1) for k in sequence[1::2]],
                                betweenFrames=missed_steps(0, frame)))
        if linked:
            (tail, ball, system), = re.findall(r'Bound walk out (\d+) ball ([\d.]+) system ([\d.]+)', play)
            last = n-int(tail)
            frame = int(np.argmin(abs(times-t[last])))
            q = rows[frame]
            assert touches[0] < last < n and abs(times[frame]-t[last]) < .00001
            assert mask[last-1] == mask[last] == 15 and sorted(q['row'][8]) == [0, 2, 4, 6]
            assert abs(q['row'][2][0]-510.) < .002 and abs(q['row'][3][0]*.01-float(ball)) < .00001
            assert abs(v[last, 0]-float(system)) < .00001 and float(system) > .2
            assert q['stored'] < .001 and max(q['spring']) < .001
            joint = np.stack([loads[last-1, :, 1], loads[last, :, 0]])
            err = np.linalg.norm(joint-q['drive'][::2]-np.array([0., 0., 98.]), axis=2).max()
            assert err < .001
            tail_mask = [k for k, _ in groupby(mask[last:].tolist())]
            assert tail_mask[::2] == [15]*5 and sorted(tail_mask[1::2]) == [7, 11, 13, 14]
            # Строго положительная скорость внутри связки. Разрешить
            # ноль лишь в самом конце, включая проверку внутреннего минимума.
            inside = (root > 0.) & (root < 1.-1.e-7)
            roots = v[:-1, 0]+root*(a[:, 0]+root*b[:, 0])
            low = min(v[:-1, 0].min(), roots[inside].min(initial=np.inf))
            assert low > 0., low
            stride.update(resume=dict(slot=int(slot), ballMps=.01*float(speed), spinRadS=float(spin),
                                      systemMps=initial.tolist(), wristMps=.01*float(wrist), computeSeconds=float(cost),
                                      minimumInsideMps=low, tensionN=loads[0, :, 0, 2].min()),
                           walkOut=dict(frame=frame, seconds=t[-1]-t[last], intervals=n-last, handoffErrorN=err,
                                        systemMps=v[last, 0], ballMps=float(ball),
                                        betweenFrames=missed_steps(frame, len(rows)-1),
                                        slots=[2*((15-k).bit_length()-1) for k in tail_mask[1::2]]))
    if play and rows and (first or len(flights) == 11):
        assert [k for k, _ in groupby(mask[first:last].tolist())] == [15]+[3, 0, 12, 15]*len(flights)
    low = [float(first)]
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
    low.append(float(last))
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
    landings = [np.linalg.norm(loads[i:k], axis=-1).max() for i, k in zip(touches, [*takeoffs[1:], last])]
    return dict(intervals=n, seconds=t[-1], firstAt=times[0], maxErrorMps=error, maxErrorN=force_error,
                betweenReleases=list(releases), releaseSpansCm=list(releases.values()),
                maxErrorCm=position_error, minSystemMps=minimum,
                peakN=peak.tolist(), landingPeaksN=landings,
                systemRiseMps2=ends[:, :, 2].max(), fourRiseMps2=ends[mask == 15, :, 2].max()*580./540.,
                between=minima, shares=shares, **stride)


def review(data, play):
    assert data['passed'] and not data['finalPIE'] and not data['fieldPeak']
    assert not data['slip'] and not data['repeats'] and data['rate'] <= 3500.01
    linked = 'link' in data
    assert ('Bound landing estimate matched' if linked else 'Bound preview matched') in play
    if linked:
        seeds = re.findall(r'Bound seed (\d+) ([01]) seconds ([\d.]+)', play)
        preview = re.findall(r'Bound walk forecast at (\d+) poses (\d+) catches (\d+)', play)
        matches = re.findall(r'Bound walk forecast matched at (\d+)', play)
        if preview:
            (gate, poses, catches), = preview
            assert int(gate) > 0 and int(poses) > 1 and int(catches) == 12
            assert matches == ([] if 'shift' in data else [gate])
        else:
            assert not matches
        # После изменения площадки повторно используются лишь начальные
        # приближения. Обе попытки надо различать в том же журнале.
        assert len(seeds) == (4 if preview and not matches else 2)
        for j in range(0, len(seeds), 2):
            pair = seeds[j:j+2]
            assert sorted(int(k) for k, _, _ in pair) == [0, 1]
            assert any(ok == '1' for _, ok, _ in pair)
        assert 'Bound landing estimate expired' not in play
    assert not any(s in play for s in (
        'Bound preview expired', 'Bound refused before takeoff', 'Bound rejected', 'Live physics at '))
    rows, flights = data['bounds'], data['flights']
    case = data['case']
    assert min(data['rest'][i]-data['arrival'][i] for i in (0, 1)) >= .6
    assert len(data['basins']) == len(flights)+1
    states = [k for k, _ in groupby(sorted(q['row'][8]) for q in rows)]
    assert states[-1] == [0, 2, 4, 6] and states.count([]) == len(flights)
    assert len(states[0]) in ((3, 4) if linked else (4,))
    if case == 'bounddiagonal':
        assert [len(s) for s in states] == [4, 3, 2, 0, 2, 3, 4]
        assert 2 in states[2] and 4 in states[4]
    assert all(not q['row'][6] and not any(q['forces'][1::2]) for q in rows)
    assert rows[-1]['stored'] < .001 and min(rows[-1]['lost'], rows[-1]['returned']) > 0.
    result = integrate(play, flights, rows)
    assert result['betweenReleases'] == data.get('betweenReleases', [])
    if linked:
        out = result['walkOut']
        assert data['walkOut'] == out['frame'] and data['tailSteps'] == out['slots']
        assert data.get('tailBetweenFrames', []) == out['betweenFrames']
        assert all(q['row'][9] == ('Bound' if i <= out['frame'] else 'Walk') for i, q in enumerate(rows))
        assert all(q['row'][9] == 'Walk' for q in data['link'])
        assert all(min(q['row'][3][0], q['row'][4][0]) > 0. for q in rows
                   if q['row'][1] < data['arrival'][1]-.00001)
        prefix = data['link']
        all_rows = prefix+rows
        assert data['frames'] == len(all_rows)
        # Порог относится к физическому положению шара, а не к номеру
        # кадра или завершению узла Walk. Отдельно сверить измерение UE.
        (at, threshold), = re.findall(r'Bound command at ([\d.]+) cm threshold ([\d.]+)', play)
        at, threshold = float(at), float(threshold)
        expected = {'boundearly': 1.6, 'boundlate': 6., 'boundfoot6': 9., 'boundfour': 15.,
                    'boundfoot2': 18., 'boundfoot4': 24., 'bounddecline': 9.}
        assert threshold == expected.get(case, 2.) and 0. < at-threshold < .001, (case, at, threshold)
        entry = prefix[-1]['row']
        assert abs(entry[2][0]-at) < .00001 and abs(entry[1]+result['firstAt']-rows[0]['row'][1]) < .00001
        assert abs(entry[3][0]*.01-result['resume']['ballMps']) < .00001
        assert math.dist(np.array(entry[4])*.01, result['resume']['systemMps']) < .00001
        assert entry[7] == ([] if result['resume']['slot'] < 0 else [result['resume']['slot']])
        result['resume'].update(atCm=at, thresholdCm=threshold)
        for key, index, mass in (('impulse', 3, 5.), ('spin_impulse', None, 50.)):
            vel = np.array([q['row'][index] if index else q['rotation_rate'] for q in all_rows])
            impulse = np.array([q[key] for q in all_rows])
            defect = np.linalg.norm(np.diff(impulse-mass*vel, axis=0), axis=1).max()
            assert defect < .01
            result['resume'][key+'Error'] = defect
        result['resume']['walkFrames'] = len(prefix)
        result['resume']['seedSeconds'] = [float(value) for _, _, value in sorted(seeds[:2])]
        result['resume']['matched'] = bool(matches)
        if preview:
            result['resume'].update(gate=int(gate), poses=int(poses), catches=int(catches))
        if len(seeds) > 2:
            result['resume']['retrySeconds'] = [float(value) for _, _, value in sorted(seeds[2:])]
        result['resume']['walkSeconds'] = rows[0]['row'][1]-result['firstAt']-prefix[0]['row'][1]
        if case == 'bounddecline':
            fail = data['declined']
            assert 'MOV-06' in play and fail[7] == [0] and fail[9] == 'Walk'
            assert prefix[-1]['row'][2][0] > fail[2][0]+5. and result['resume']['slot'] == 6
            result['declinedAtCm'] = fail[2][0]
        elif 'MOV-06' in play:
            raise AssertionError(case)
        requested = {'boundfoot2': 2, 'boundfoot4': 4, 'boundfoot6': 6, 'boundfour': -1, 'bounddecline': 6}
        assert result['resume']['slot'] == requested.get(case, 0)
        assert result['resume']['spinRadS'] > .00001
    if linked or case.startswith('boundstep'):
        handoff = result['walk']['frame']
        assert data['handoff'] == handoff and data['steps'] == result['walk']['slots']
        assert data.get('betweenFrames', []) == result['walk']['betweenFrames']
        assert all(b['row'][1] > a['row'][1] and b['row'][2][0] > a['row'][2][0]
                   for a, b in zip(rows[:flights[0]['lift']], rows[1:]))
        # WorldLocation после преобразования через локальные звенья
        # отличается от исходной позиции на округление координат UE.
        drift = max(math.dist(q['feet'][k], rows[handoff]['feet'][k])
                    for q in rows[handoff:flights[0]['front_off']+1] for k in (0, 2, 4, 6))
        assert drift < .00001, drift
        result['walk']['maxDriftCm'] = drift
    if linked or case.startswith(('boundstance', 'boundraised', 'boundrun', 'boundstep')):
        near, far = data['edges']
        assert far > near and len(flights) == (3 if case.startswith('boundrun') else 1)
        assert abs(data['startHeightCm']-(105. if linked or case.startswith(('boundstance', 'boundstep')) else 267.)) < .001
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
        assert sorted(lift[8]) == [0, 2] and sorted(touch[8]) == [4, 6]
        release = result['releaseSpansCm'][-1] if len(flights)-1 in result['betweenReleases'] else left['hand_dx']
        assert max(release) < 0. < min(right['hand_dx'])
        for q in rows:
            on_far_side = q['row'][1] >= touch[1]
            for slot in q['row'][8]:
                x = q['feet'][slot][0]
                assert x >= far if on_far_side else x <= near
        assert min(q['row'][3][0] for q in rows) >= -.001
        height = data['startHeightCm']
        last_air = rows[flights[-1]['lift']:flights[-1]['touch']+1]
        result.update(edgesCm=data['edges'], startHeightCm=data['startHeightCm'], wristMarginsCm=margins,
                      lastFlightXCm=[lift[2][0], touch[2][0]],
                      lastFlightHeightsCm=[height+lift[2][2], height+max(q['row'][2][2] for q in last_air),
                                           height+touch[2][2]],
                      lastReleaseDxCm=release, lastReplantDxCm=right['hand_dx'],
                      firstLowSampleJ=rows[data['basins'][0][1]]['stored'],
                      lowSampleCm=[b[4]+height for b in data['basins']],
                      peakSpinSampleRadS=max(math.hypot(*q['rotation_rate']) for q in rows),
                      minBallSampleMps=min(q['row'][3][0] for q in rows)*.01)
    if linked or case.startswith(('boundstance', 'boundraised', 'boundrun', 'boundstep', 'boundlevels',
                        'boundgaps', 'boundbars', 'boundfifty')):
        # У опоры меняется и пассивная нагрузка. Предел изменения вектора
        # относится только к приводу в мировых осях, даже при снижении тяги.
        sampled = data.get('link', [])+rows
        drive = np.array([q['drive'] for q in sampled])
        dt = np.diff([q['row'][1] for q in sampled])
        assert (dt >= -1.e-8).all()
        moving = dt > .00001
        change = np.linalg.norm(np.diff(drive, axis=0), axis=2)[moving]/dt[moving, None]
        active = np.linalg.norm(drive, axis=2)
        falling = np.diff(active, axis=0)[moving] < 0.
        assert change.max() <= 3500.01 and abs(change.max()-data['rate']) < .001
        result.update(activePeakSampleN=active.max(axis=0).tolist(), fallingRateSampleNps=change[falling].max(initial=0.))
    if 'banks' in data:
        result['banksCm'] = banks = data['banks']
        result['marginsCm'] = []
        assert len(banks) == len(flights)+1
        for j, flight in enumerate(flights):
            left, right = (rows[flight[k]] for k in ('front_off', 'rear_on'))
            lip, landing = banks[j][1], banks[j+1][0]
            assert flight['travel'] >= landing-lip
            margins = [min(lip-h[0] for h in left['feet'][::2]), min(h[0]-landing for h in right['feet'][::2])]
            assert min(margins) >= 15.-.001
            result['marginsCm'].append(margins)
    if 'bars' in data:
        result['barsCm'] = data['bars']
        result['barClearanceSampleCm'] = []
        height = data['startHeightCm']
        for (x, half, top), flight in zip(data['bars'], flights, strict=True):
            assert rows[flight['lift']]['row'][2][0] < x-half < x+half < rows[flight['touch']]['row'][2][0]
            # Учитываем углы преграды для шара. У кисти измеряем высоту
            # центра над верхней гранью; редкий кадр мог её пропустить.
            ball = min(math.hypot(max(0., abs(p['row'][2][0]-x)-half),
                                  max(0., p['row'][2][2]+height-top)) for p in rows)-50.
            wrists = [min((p['feet'][k][2]+height-top for p in rows if abs(p['feet'][k][0]-x) <= half),
                          default=None) for k in (0, 2, 4, 6)]
            assert ball >= 0. and all(z is None or z > 0. for z in wrists)
            result['barClearanceSampleCm'].append(dict(ball=ball, wristCenters=wrists))
    if case.startswith('boundfifty'):
        assert abs(data['arrival'][2][0]-5000.) < .001 and len(result['between']) == len(flights)-1
        # Пересечение на шестом приёме: само расстояние между кистями
        # не обнаруживает смены сторон. Восстановить повёрнутую ось пары
        # из фактических гнёзд UE (spans направлены от гнезда к кисти).
        hands = np.array([q['feet'][::2] for q in rows])
        sockets = hands-np.array([q['spans'] for q in rows])
        axes = sockets[:, 1::2]-sockets[:, ::2]
        axes /= np.linalg.norm(axes, axis=2, keepdims=True)
        separation = ((hands[:, 1::2]-hands[:, ::2])*axes).sum(axis=2).min(axis=0)
        assert separation.min() >= 20.-.001, separation
        result['pairOrderSampleCm'] = separation.tolist()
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
    confirmation = elapsed-result['seconds']
    lag = max((q['row'][0]-rows[0]['row'][0])-(q['row'][1]-rows[0]['row'][1]) for q in rows)
    assert -.00001 <= confirmation <= .7, (case, confirmation)
    result.update(confirmationSeconds=confirmation, maxLagFromFirstSeconds=lag)
    if case.startswith('boundfifty'):
        # Проверка только финиша не обнаружит длинную паузу в середине,
        # если стойка спишет всё оставшееся время за один кадр.
        assert lag <= .7, (case, lag)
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
        ('boundstance', 'boundraised', 'boundrun', 'boundstep', 'boundlevels', 'boundbars', 'boundgaps'))
    check_joint = straight and frame_dt < 1./89.
    for (idx, name, four, total, slots), part in zip(impulses, result['shares'], strict=True):
        assert int(idx)+1 == part['jump'] and name == part['kind']
        assert math.dist([float(x) for x in (four, total, *slots.split())],
                         [part['four'], part['total'], *part['slots']]) < .0001
        a, b, c, d = part['slots']
        if case.startswith('bounddiagonal'):
            assert max(a, b, c, d) == (b if name == 'launch' else c)
        elif linked or case.startswith(('boundseries', 'boundcurve', 'boundstance', 'boundraised', 'boundrun',
                              'boundstep', 'boundlevels', 'boundgaps', 'boundfifty', 'boundbars')) or case in ('bound', 'boundview', 'boundnormal'):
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
