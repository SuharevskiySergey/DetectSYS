"""Проверка четырёхлапой походки по независимому наблюдателю и журналу UE.

python review_stride.py <запись.json> <журнал.verbose> (требуется NumPy).
"""
import json
import math
import re
import sys
from itertools import groupby
from pathlib import Path

import numpy as np


def review(data, play):
    through = data['case'].startswith('road')
    rows = data['straight' if through else 'bounds']
    assert data['passed'] and data['frames'] == data['coupled']
    assert not data['fieldPeak'] and not data['slip'] and not data['repeats'] and not data['tension']
    assert data['rate'] <= 3500.01
    if through:
        arrival = data['through']
        assert rows[-1]['row'] == arrival and arrival[10] == 1 and data['finish'][10] == 2
        assert all(q['row'][10] == 0 for q in rows[:-1])
        assert 'Surface stride through' in play and re.search(r'Wish 2 to .* forecast 1', play)
        assert math.dist(arrival[3], [20., 0., 0.]) < .001 and not arrival[7]
        assert all(math.hypot(*h) < .001 for h in rows[-1]['hands'][::2])
        assert all(math.dist(h, arrival[3]) < .001 for h in rows[-1]['hands'][1::2])
    else:
        arrival = data['arrival']
        assert len(rows) == data['frames'] and 'StandComplete' in data['tags']
        assert data['rest'][1]-arrival[1] >= .6 and data['unloaded'] > arrival[0]
    assert all(q['row'][5] and not q['row'][6] and not any(q['caught']) for q in rows)
    (pattern, seconds, steps, start), = re.findall(
        r'Stride selected (\d+) of \d+ seconds ([\d.]+) steps (\d+) start ([\d.]+)', play)
    n = int(steps)
    start = float(start)
    redirect = re.findall(r'Stride redirect keep (\d+) seconds ([\d.]+) steps (\d+) at ([\d.]+)', play)
    assert len(redirect) == int('redirect' in data)
    original = n
    if redirect:
        (keep, seconds, steps, stamp), = redirect
        n, keep = int(steps), int(keep)
        frame = rows[data['redirect']['frame']]['row']
        assert 0 < keep < n < original and abs(frame[1]-float(stamp)) < .00001
        assert len(frame[8]) == (2 if data['case'] == 'boundstop' else 0)
        assert data['redirect']['contacts'] == 3*len(frame[8])
        assert data['preview'][0][1] == 0 and data['preview'][-1][1] == 1
        (skip, cut, fraction), = re.findall(r'Stride brake forecast matched skip (\d+) step (\d+) u ([\d.]+)', play)
        assert int(skip) > 0 and int(cut) < keep and 0 < float(fraction) <= 1.

    def series(name, cols):
        lines = re.findall(name+r' span ([^\r\n]+)', play)
        result = np.array([line.split() for line in lines], dtype=float)
        if redirect:
            assert np.array_equal(result[:original, 0], np.arange(original))
            result = np.concatenate((result[:keep], result[original:]))
        assert result.shape == (n, cols) and np.isfinite(result).all()
        assert np.array_equal(result[:, 0], np.arange(n))
        return result

    span, detail = series('Bound', 27), series('Stride', 45)
    dt = span[:, 2]
    t = np.r_[0., dt.cumsum()]
    assert dt.min() > 0 and abs(t[-1]-float(seconds)) < 1.e-6
    if redirect:
        assert float(stamp)-start < t[keep]
        assert abs(float(stamp)-start-t[int(cut)]-dt[int(cut)]*float(fraction)) < .000001
    times = np.array([q['row'][1]-start for q in rows])
    assert -.00001 < times[0] < .35
    if through:
        assert abs(times[-1]-t[-1]) < .00001
    else:
        assert times[-1] >= t[-1]+.59
    moving = (times > 1.e-8) & (times < t[-1]-1.e-8)
    assert (np.diff(times)[moving[1:]] > 0.).all()
    index = np.clip(np.searchsorted(t, times-1.e-8)-1, 0, n-1)
    u = np.clip((times-t[index])/dt[index], 0., 1.)[:, None]
    mask = span[:, 1].astype(int)
    assert ((mask >= 0) & (mask <= 15)).all() and mask[0] == mask[-1] == 15
    held = (mask[:, None] & (1 << np.arange(4))) != 0
    count = held.sum(axis=1)
    loads = span[:, 3:].reshape(n, 4, 2, 3)
    assert not loads[~held].any() and loads[:, :, :, 2].min() >= -.0001
    releases = held[:-1] & ~held[1:]
    assert np.max(np.abs(loads[:-1, :, 1][releases])) < .00001
    assert np.array_equal(releases.sum(axis=0), (held[1:] & ~held[:-1]).sum(axis=0))
    assert releases.sum(axis=0).min() > 0
    moves = releases[releases.any(axis=1)]
    assert not (moves[1:] & moves[:-1]).any()
    order = [int(m) for m, _ in groupby(mask)]
    assert all(m in (6, 9) for m in order if m.bit_count() == 2 and int(pattern) != 2)
    # Уравнение центра масс. Внешние силы — только опоры и вес 580 кг.
    a = loads.sum(axis=1)/580.
    a[:, :, 2] -= 9.8
    left = dt[:, None]*a[:, 0]
    slope = dt[:, None]*(a[:, 1]-a[:, 0])*.5
    v = np.vstack([np.zeros(3), (left+slope).cumsum(axis=0)])
    pos = np.vstack([np.zeros(3), (dt[:, None]*(v[:-1]+left/2+slope/3)).cumsum(axis=0)])
    assert np.linalg.norm(v[-1]-[.2*540./580. if through else 0., 0., 0.]) < .00001
    root = np.divide(-left[:, 0], 2*slope[:, 0], out=np.zeros(n), where=slope[:, 0] != 0.).clip(0., 1.)
    assert min(v[:, 0].min(), (v[:-1, 0]+root*(left[:, 0]+root*slope[:, 0])).min()) > -.00001

    def error(actual, expected, tol):
        worst = float(np.linalg.norm(actual-expected, axis=-1).max())
        assert worst < tol, (worst, tol)
        return worst

    expected_v = v[index]+u*(left[index]+u*slope[index])
    expected_x = pos[index]+dt[index, None]*u*(v[index]+u*(left[index]/2+u*slope[index]/3))
    observed_x = np.array([q['center'] for q in rows])
    observed_loads = np.array([q['reactions'][::2] for q in rows])
    expected_loads = loads[index, :, 0]+u[:, :, None]*(loads[index, :, 1]-loads[index, :, 0])
    errors = dict(velocityMps=error(np.array([q['row'][4] for q in rows])*.01, expected_v, .00001),
                  positionCm=error(observed_x-observed_x[0], 100.*(expected_x-expected_x[0]), .001),
                  forceN=error(observed_loads[moving], expected_loads[moving], .001))
    # Момент импульса всех девяти масс из поз и скоростей сравнивается
    # с интегралом внешних моментов фактических троек когтей.
    torque = detail[:, 2:17].reshape(n, 5, 3)
    assert not torque[mask == 0].any()
    powers = np.arange(5)
    basis = np.linalg.inv(np.linspace(0., 1., 5)[:, None]**powers)
    coeff = basis @ torque
    integral = coeff*dt[:, None, None]/(powers+1)[None, :, None]
    spin = np.vstack([np.zeros(3), integral.sum(axis=1).cumsum(axis=0)])
    angular = spin[index]+((u**(powers+1))[:, :, None]*integral[index]).sum(axis=1)
    expected_torque = ((u**powers)[:, :, None]*coeff[index]).sum(axis=1)
    errors['angularNms'] = error(np.array([q['moment'] for q in rows]), angular, .001)
    errors['torqueNm'] = error(np.array([q['torque'] for q in rows])[moving], expected_torque[moving], .001)
    for key, velocity, scale in [('impulse', [q['row'][3] for q in rows], 5.),
                                 ('spin_impulse', [q['rotation_rate'] for q in rows], 50.)]:
        residual = np.array([q[key] for q in rows])-np.array(velocity)*scale
        errors[key] = error(residual, residual[0], .001)
    # Жёсткость и длина покоя не меняются внутри одного захвата.
    # Сохранившаяся в сжатии энергия при освобождении должна быть нулевой.
    x, y, rest, k, work, drive, rate = detail[:, 17:].reshape(n, 4, 7).transpose(2, 0, 1)
    assert rate.max() <= 3500. and drive.max() <= 4910. and k.min() >= 0.
    same = held[:-1] & held[1:]
    for quantity in (rest, k):
        assert np.abs(np.diff(quantity, axis=0)[same]).max() < .00001
    before = .5*k*np.maximum(0., rest-x)**2
    after = .5*k*np.maximum(0., rest-y)**2
    assert np.abs(before[1:]-after[:-1]).max() < .00001
    assert np.max(before[0])+np.max(after[-1]) < .00001
    lost = before-after-work
    assert lost.min() > -.00001
    returned = np.maximum(0., before-after).sum()
    assert returned > 0. and abs(rows[-1]['returned']-returned) < .001
    assert abs(rows[-1]['lost']-lost.sum()) < .001
    # Для границ 30 и 70 % пути используем корни интеграла ускорения, а не
    # ближайшие кадры или среднее скоростей неравномерно снятых поз.
    def crossing(at):
        i = np.searchsorted(pos[:, 0], at)-1
        lo, hi = 0., 1.
        for _ in range(50):
            r = (lo+hi)/2.
            p = pos[i, 0]+dt[i]*r*(v[i, 0]+r*(left[i, 0]/2+r*slope[i, 0]/3))
            if p < at:
                lo = r
            else:
                hi = r
        return float(t[i]+dt[i]*(lo+hi)/2.)

    length = 20. if through else data['goalCm']*.01
    entry, exit_time = crossing(length*.3), crossing(length*.7)
    speed = length*.4/(exit_time-entry)
    straight = (times >= entry) & (times <= exit_time)
    z = np.array([q['row'][2][2] for q in rows])[straight]
    vx = np.array([q['row'][3][0] for q in rows])[straight]*.01
    modes = ['Walk', 'FastWalk', 'Trot', 'Run', 'Gallop']
    sequence = [modes[int(p)] for p, _ in groupby(detail[:, 1])]
    # Метка интервала обязана совпадать с его опорами, даже если редкий
    # кадр пропустил все мгновения полёта или только что принял кисть.
    assert (count >= np.array([3, 2, 2, 1, 0])[detail[:, 1].astype(int)]).all()
    assert all(modes[int(detail[j, 1])] == q['row'][9] for j, q in zip(index, rows))
    assert all(len(q['row'][8]) >= [3, 2, 2, 1, 0][modes.index(q['row'][9])] for q in rows)
    # В узле посадки кисть уже касается земли, реакция появится на
    # следующем интервале. Сопоставляем именно физические номера лап.
    for j, q, fraction in zip(index, rows, u[:, 0]):
        expected = mask[j]
        if fraction >= 1.-1.e-8 and j+1 < n:
            expected |= mask[j+1]
        actual = sum(1 << (k//2) for k in q['row'][8])
        assert actual == expected, (q['row'], j, fraction, actual, expected)
    assert abs(pos[-1, 0]-length) < .00001 and math.dist(arrival[2], (length*100., 0., 0.)) < .001
    reserve = through and int(pattern) == 3
    if reserve:
        # Запасное расписание на T ограничивает вылет, но не включает
        # WalkOnly. Синхронный отрыв диагонали учитывается как рысь.
        strength = data['strength']
        assert 0. < strength < 1. and data['weakened'] in ([0, 2], [4, 6], [0, 4], [2, 6])
        assert all(f'Stride rejected {i} ' in play for i in (0, 1, 2))
        assert drive[:, [slot//2 for slot in data['weakened']]].max() <= 4910.*strength
        assert data['case'] == 'road' and set(count) == {2, 3, 4}
        assert sequence[0] == sequence[-1] == 'Walk' and set(sequence) == set(modes[:3])
        paired = releases.sum(axis=1) == 2
        assert np.array_equal(paired, (detail[1:, 1] == 2) & (mask[:-1] == 15) & (count[1:] == 2))
        assert set(mask[1:][paired]) == {6, 9}
    elif data['case'].startswith(('boundpace', 'boundstop', 'roadwalk')):
        assert count.min() == 2 and releases.sum(axis=1).max() == 1
        assert sequence == ['Walk', 'FastWalk', 'Walk']
        if not redirect:
            # Скорость на прямой проверяем по системе и независимо по
            # центру шара. При частых кадрах даже худшее время между
            # внешними границами двух пар отсчётов должно дать 2 м/с.
            assert speed >= 2.
            if length == 50.:
                x = np.array([q['row'][2][0] for q in rows])
                first, last = (np.flatnonzero(x >= gate)[0] for gate in (1500., 3500.))
                assert first > 0 and last > first
                if np.diff(times).max() < .06:
                    assert 20./(times[last]-times[first-1]) >= 2.
    else:
        assert set(count) == set(range(5)) and sequence == modes+modes[-2::-1], sequence
        assert (count[detail[:, 1] == 3] == 1).any()
        paired = (releases.sum(axis=1) == 2) & (detail[1:, 1] == 2)
        assert paired.any() and all(m in (6, 9) for m in mask[1:][paired])
        assert (detail[mask == 0, 1] == 4).all()
    if data['case'].endswith('normal'):
        assert data['free'] != data['tracking'] and min(q['playback'] for q in rows) < 1.
    elif data['case'] != 'roadvary':
        assert all(q['playback'] == 1. for q in rows)
    half = [crossing(length*.25), crossing(length*.75)]
    return dict(seconds=float(t[-1]), meanMps=float(length/t[-1]), middleMps=speed, start=start,
                innerHalf=half, innerHalfMps=.5*length/(half[1]-half[0]),
                modeSeconds={name:float(dt[detail[:, 1] == i].sum()) for i, name in enumerate(modes)},
                singleSupportRunSeconds=float(dt[(detail[:, 1] == 3) & (count == 1)].sum()),
                pairLifts=int((releases.sum(axis=1) == 2).sum()),
                central=[entry, exit_time], ballMps=[float(vx.min()), float(vx.max())],
                movementCm=float(np.ptp(z)), intervals=n, pattern=int(pattern), modes=sequence,
                swingCount=releases.sum(axis=0).tolist(), supportSeconds=[float(dt[count == k].sum()) for k in range(5)],
                flights=order.count(0), peakRate=float(rate.max()), peakTipN=max(q['peak_tip'] for q in rows),
                peakHandN=float(np.linalg.norm(loads, axis=-1).max()), returnedJ=float(returned), lostJ=float(lost.sum()),
                maxStoredJ=float(after.sum(axis=1).max()), wait=data.get('waitSeconds', 0.), errors=errors,
                redirect=data.get('redirect'))


if __name__ == '__main__':
    print(json.dumps(review(json.loads(Path(sys.argv[1]).read_bytes()), Path(sys.argv[2]).read_text(
        encoding='utf8', errors='replace')), indent=2))
