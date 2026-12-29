"""Сверка записей стенда 4, подъёма и отвода лапы из check_linked_gait.py."""
import json
import math
from pathlib import Path
import sys


def bridge(data):
    case = data['case']
    mixed, ceiling, finish = (data[k] for k in ('mixed', 'ceiling', 'finish'))
    assert mixed[1] < ceiling[1] < finish[1] and finish == data['rows'][-1]
    assert mixed[8] == [0, 2, 5, 7] and ceiling[8] == [1, 3, 5, 7]
    check_rest = case in ('gaprest', 'gaprealview', 'gapfieldvary')
    arrival = data['arrival'] if check_rest else finish
    assert arrival[8] == finish[8] == [0, 2, 4, 6] and math.dist(arrival[2], (900., 0., 0.)) < .1
    assert bool(data['fieldPeak']) == (case in ('gapfield', 'gapfieldvary', 'gapcut', 'gapdamp'))
    if case in ('gapvary', 'gaprest'):
        assert 0. < data['minDt'] < 1./60. < data['maxDt']
    if check_rest:
        settled = data['quietSince']
        assert arrival[1] <= settled[1] <= finish[1]-.5 and finish[0]-settled[0] >= .5
        tail = [r for r in data['rows'] if r[0] >= arrival[0]]
        assert tail[0] == arrival and all(r[8] == arrival[8] and not r[7] for r in tail)
        assert all(a[1] < b[1] for a, b in zip(tail, tail[1:]))
        quiet = tail[tail.index(settled):]
        assert all(math.hypot(*r[3]) < .001 for r in quiet)
        assert all(math.dist(a[2], b[2]) < .001*(b[1]-a[1])+1.e-6 for a, b in zip(quiet, quiet[1:]))
        distance = max(math.dist(r[2], (900., 0., 0.)) for r in tail)
        assert math.isclose(distance, data['postDistance'], abs_tol=1.e-6)
        return dict(settleSeconds=settled[1]-arrival[1], postDistance=distance,
                    heldSeconds=finish[1]-settled[1], postFrames=len(tail),
                    postPeakSpeed=max(math.hypot(*r[3]) for r in tail))
    if case == 'gapcut':
        cut = data['cut']
        assert mixed[1] <= cut[1] < ceiling[1] and cut[8] == mixed[8]
        assert all(r[6] == 0. for r in data['rows'] if r[0] > cut[0])
    if case not in ('gappair', 'gaprecover', 'gapthree', 'gapdamp'):
        assert case in ('gap', 'gapview', 'gapvary', 'gapfield', 'gapcut')
        return {}

    start, live, resumed = (data[k] for k in ('interrupted', 'physics', 'resumed'))
    assert mixed[1] <= start[1] < live[1] < resumed[1] < ceiling[1]
    assert live[8] == start[8] and len(live[8]) == (3 if case == 'gapthree' else 4)
    assert live[0]-start[0] < .5 and resumed[0]-live[0] < 25.
    assert resumed[9] == 'Walk' and resumed[2][0] > 100.
    # В точке «прошёл метр» очередная лапа уже может лететь. Нужен кадр
    # фактической передачи навигатору и все сохранившиеся до него захваты.
    span = [r for r in data['rows'] if live[0] <= r[0] <= resumed[0]]
    back = next(i for i, row in enumerate(span) if row[9] == 'Walk')
    assert span[0] == live and live[9] == 'Physics' and span[back][8] == mixed[8]
    brake = 'Damp' if case == 'gapdamp' else 'Swing'
    modes = [r[9] for r in span[:back]]
    assert modes.index(brake) < modes.index('Regroup')
    assert all(set(live[8]) <= set(r[8]) for r in span[:back+1])
    return dict(handBack=span[back], recoverySeconds=span[back][1]-start[1])


def withdrawal(data):
    pressure = data['pressure']
    seen, zero, off, seated, finish = (data[k] for k in ('detected', 'unloaded', 'removed', 'withdrawn', 'finish'))
    assert seen[1] < zero[1] < off[1] < seated[1]
    assert all(a[0] <= b[0] for a, b in zip(pressure, pressure[1:]))
    reaction = next(f for t, f, _, _ in pressure if t == seen[1])
    replant, load, grips, _ = next(p for p in pressure if p[0] > seated[1] and len(p[2]) == 4)
    assert grips == seen[8] and load < .001
    reached = pressure[-1][0]
    assert reaction > 0. and replant < reached <= finish[1]-.5+1.e-5
    assert math.dist(finish[2], data['target']) < .1 and finish[-1] == 0
    assert seen[8] == zero[8] == [0, 2, 4, 6] and off[8] == seated[8] == [2, 4, 6]
    for t, force, slots, _ in pressure:
        if seen[1] <= t < replant:
            assert set(slots) == set(seen[8] if t < off[1] else off[8])
            assert (force < .001) == (t >= zero[1]), (t, force)
    # До расцепления вес неподвижной кисти постоянен. Изменение модуля
    # её реакции за интервал не может быть больше изменения вектора тяги.
    ramp = [(t, f) for t, f, _, method in pressure if method == 'Regroup' and t <= zero[1]]
    assert len(ramp) > 1 and ramp[-1][0] == zero[1]
    for (t, f), (u, g) in zip(ramp, ramp[1:]):
        assert -.001 <= f-g <= 3500.*(u-t)+.001
    return dict(initialN=reaction, detected=seen[1], unloaded=zero[1], released=off[1],
                releaseAfterUnload=off[1]-zero[1], seated=seated[1], replant=replant,
                reached=reached, afterDetection=reached-seen[1])


def rise(data):
    case = data['case']
    release, planted, standing, finish = (data[k] for k in ('release', 'planted', 'standing', 'finish'))
    assert not release[8] and release[1] < planted[1] < standing[1] < finish[1]
    assert len(planted[8]) == 4 and planted[8] == standing[8]
    assert data['minHeight'] >= 50. and abs(data['startHeight']+standing[2][2]-105.) < .01
    assert math.hypot(*standing[3]) < .001 and math.hypot(*finish[3]) < .001
    assert finish[0]-data.get('resumed', standing)[0] >= .5
    result = {}
    if case != 'midfall' or 'hit' in data:
        hit = data['hit']
        assert release[1] < hit[1] < data['push'][1] < planted[1] and not hit[8]
        when, shell, feet = data['shared']
        assert planted[1] <= when < standing[1] and shell > 0. and sum(feet) > 100.
        assert len(feet) == 8 and all(abs(f) < .001 for i, f in enumerate(feet) if i not in planted[8])
        if case != 'latefield':
            assert abs(shell+sum(feet)-5684.) < .01
        result.update(rise=standing[1]-hit[1], gripSeconds=planted[1]-hit[1])
    if case == 'latefield':
        assert data['restored'][1] < hit[1] and data['floorImpulse'][2] > 1.
    if case == 'openfall':
        assert data['handHit'][1] < hit[1] < data['gather'][1] < data['push'][1]
    if case in ('inverted', 'sideways', 'leanfall'):
        angle = {'inverted': 180., 'sideways': 90., 'leanfall': 0.}[case]
        assert abs(abs(data['endOrientation'][0])-angle) < .01
    if case == 'inverted':
        assert set(standing[8]) == {1, 3, 5, 7}
    if case in ('limping', 'faultleg'):
        assert 0 not in standing[8]
    if case in ('returnfall', 'fallbackfall', 'unreachable', 'openfall'):
        assert hit[-1] == planted[-1] == 0
        if case in ('returnfall', 'fallbackfall'):
            assert data['resumed'][-1] == finish[-1] == int(case == 'fallbackfall')
            assert math.dist(finish[2], data['target']) < .1 and data['swings'] > 0
        else:
            assert 'resumed' not in data and finish[-1] == -1
    if case in ('jam', 'obstruct'):
        result['avoidance'] = withdrawal(data)
    return result


def tile(data):
    """Частичный срыв на T: от первого контакта до следующего желания."""
    points = [data[k] for k in ('armed', 'slow', 'upperTouch', 'beforeLoss', 'lost', 'caught', 'returned', 'finish')]
    assert all(a[0] < b[0] and a[1] < b[1] for a, b in zip(points, points[1:]))
    assert [r[-1] for r in points] == [7]*7+[8]
    assert [r[9] for r in points[2:7]] == ['Walk', 'Walk', 'Physics', 'Physics', 'Walk']
    touch, loaded, lost, caught, returned, finish = points[2:]
    assert lost[8] == [2, 4, 6] and data['physicsSerial'] > 0
    assert all(r[8] == [0, 2, 4, 6] for r in (touch, loaded, caught, returned, finish))
    assert math.dist(points[0][2], (4180., 0., 0.)) < .1 and math.dist(finish[2], (4600., 0., 0.)) < .1
    upper, lower = data['upperTips'], data['lowerTips']
    assert len(upper) == len(lower) == 3
    assert sum(4300. < x < 4420. and y < 0. for x, y, z in upper) == 1
    assert all(4300. < x < 4420. and y < 0. and abs(z+115.) < .01 for x, y, z in lower)
    delta = [[b-a for a, b in zip(u, v)] for u, v in zip(upper, lower)]
    assert all(abs(d[2]+10.) < .01 and math.dist(d, delta[0]) < .01 for d in delta)
    return dict(shiftCm=delta[0], contactToLoad=loaded[1]-touch[1], regrab=caught[1]-lost[1],
                handBack=returned[1]-caught[1], serial=data['physicsSerial'])


def review(data):
    assert data['passed'] and not data['finalPIE'] and data['frames'] == data['coupled'] > 0
    assert not data['repeats'] and not data['worstDelay'] and data['slip'] < .01
    assert data['rate'] <= 3500.01 and data['fieldPeak'] <= 6820.80001
    rows = data['rows']
    for row in rows:
        world, elapsed, position, velocity, system, coupled, field, flying, planted, _, _ = row
        assert all(map(math.isfinite, (world, elapsed, *position, *velocity, *system, field)))
        assert coupled and 0. <= field <= data['fieldPeak']
        slots = flying + planted
        assert len(slots) == len(set(slots)) and set(slots) <= set(range(8)), row
    assert all(a[0] < b[0] and a[1] <= b[1]+1.e-8 for a, b in zip(rows, rows[1:]))
    if data['case'] in ('getupview', 'gapview'):
        shots = data['shots']
        assert len(shots) == len(set(data['images'])) == 6
        assert all(a[0] < b[0] and a[1] < b[1] for a, b in zip(shots, shots[1:]))
        if data['case'] == 'getupview':
            assert data['hit'][1] < shots[0][1] < shots[-1][1] <= data['standing'][1]
            assert not shots[0][8] and shots[-1][8] == data['standing'][8]
        else:
            assert all(a[2][0] < b[2][0] for a, b in zip(shots, shots[1:]))
            assert shots[1][8] == data['mixed'][8] and shots[1][2][0] < 60.1 < shots[2][2][0]
    lag = [(r[0]-rows[0][0])-(r[1]-rows[0][1]) for r in rows]
    assert min(lag) > -.0001
    if data['case'] == 'trailcatch':
        result = tile(data)
    else:
        result = bridge(data) if data['case'].startswith('gap') else rise(data)
    return dict(case=data['case'], maxSampledLag=max(lag), **result)


if __name__ == '__main__':
    if not sys.argv[1:]:
        raise SystemExit('Укажите файлы записей восстановления из check_linked_gait.py.')
    for path in map(Path, sys.argv[1:]):
        print(json.dumps(dict(report=path.name, **review(json.loads(path.read_bytes()))), ensure_ascii=False))
