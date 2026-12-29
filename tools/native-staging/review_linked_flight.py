"""Независимая сверка записей прыжка и огибания кромок из StrideParity."""
import json
import math
from pathlib import Path
import re
import sys


def guides(lines):
    """Для двух вариантов преграды считать реакции, а не только число лап."""
    assert lines[-1] == 'Guide check 1'
    entry, = [s for s in lines if s.startswith('Guide entry ')]
    free, contact = map(int, re.fullmatch(r'Guide entry 0 free (\d+) contact (\d+)', entry).groups())
    assert free + contact == 65 and min(free, contact) > 0
    trials, steps, fixtures = [], [], []
    for line in lines:
        if line.startswith('Guide fixture '):
            slot, length, reach, bend = re.fullmatch(
                r'Guide fixture (\d+) length (\S+) of (\S+) bend (\S+)', line).groups()
            assert 0. < float(length) < float(reach) and 0. < float(bend) < 180.
            fixtures.append(dict(slot=int(slot), lengthCm=float(length), reachCm=float(reach), bendDeg=float(bend)))
        if line.startswith('Guide step '):
            i, mask, taut, edges, error = re.fullmatch(
                r'Guide step (\d+) mask (\d+) taut (\d+) edge (\d+) error (\S+)', line).groups()
            assert int(i) == len(steps) and 0. <= float(error) < 1.e-6
            steps.append((int(mask), int(taut), int(edges)))
        if line.startswith('Guide result '):
            loaded, slide, peak, error, plate = re.fullmatch(
                r'Guide result (\d+) slide (\S+) peak (\S+) error (\S+) plate (\d)', line).groups()
            assert int(plate) == len(trials) and len(steps) == (48, 9)[int(plate)]
            assert [f['slot'] for f in fixtures] == [0, 6] and steps[0][0] == 0b1001
            assert steps[0][0].bit_count() == steps[0][1] == 2 and steps[0][2] == (2, 4)[int(plate)]
            assert 0 < int(loaded) == sum(s[1:] == steps[0][1:] for s in steps)
            changes = [[i, m] for i, (m, _, _) in enumerate(steps) if not i or steps[i-1][0] != m]
            if not int(plate):
                assert steps[8][0] & 8 and all(not (s[0] & 8) for s in steps[9:])
                assert steps[9][0] == 1 and steps[-1] == (0, 0, 0)
            assert float(slide) > .001 and float(peak) > 0. and float(error) < 1.e-6
            trials.append(dict(steps=len(steps), loadedSteps=int(loaded), guideChanges=changes,
                               fixtures=fixtures, contacts=steps[0][2], slideCm=float(slide),
                               peakN=float(peak), impulseErrorNs=float(error)))
            steps.clear()
            fixtures = []
    assert not steps and not fixtures and len(trials) == 2
    return dict(free=free, contact=contact, trials=trials)


def review(d):
    assert d['passed'] and not d['finalPIE'] and d['frames'] == d['coupled']
    assert not d['repeats'] and not d['worstDelay'] and d['slip'] < .01
    assert d['rate'] <= 3500.01 and d['fieldPeak'] <= 6820.80001
    case = d['case']
    if case == 'tether':
        assert not d['frames']
        return guides(d['guide'])
    assert case.startswith('jump')
    if case == 'jumpweak':
        assert d['refused'] and not d['frames'] and 'launch' not in d
        return dict(refused=True)
    path = d['path']
    assert len(path) == d['frames'] and all(r[5] and r[9:] == ['Jump', 0] for r in path)
    assert all(a[0] < b[0] and a[1] <= b[1]+1.e-8 for a, b in zip(path, path[1:]))
    takeoff, catch, stop, held = (d[k] for k in ('launch', 'catch', 'stopped', 'held'))
    left, right = path.index(takeoff), path.index(catch)
    feet = [0, 2, 4, 6]
    hooks = [1, 3, 5, 7] if case == 'jumpceiling' else [5, 7] if case == 'jumpwall' else []
    assert 0 < left < right-2 and takeoff[4][2] > 0. and d['thrust'] < .001
    assert all(r[8] == feet for r in path[:left+1])
    assert min(r[2][2] for r in path[:left+1]) == d['low'] < -5.
    assert all(r[8] == feet+hooks for r in path[right:])
    if hooks:
        assert sorted(map(int, d['hooks'])) == hooks and d['hookLoad'] > 100.
    air = path[left+1:right]
    assert d['air'] == air[0] and len(air) == len(d['free'])
    if case == 'jumplost':
        assert d['removed'] == air[0] and not hooks
    if case == 'jumpcut':
        assert d['cut'] == air[0] and all(not r[6] for r in path[left+1:])
    brake = d.get('brake')
    assert bool(brake) == (case == 'jumpreturn')
    if brake:
        assert brake in air and brake[4][2] < 0. and d['slower'] in air
        assert air[air.index(brake)+1] == d['slower']
        assert abs(catch[4][2]) < .002 and abs(catch[6]-5684.) < .001
    error = 0.
    for r in air+[catch]:
        dt = r[1]-takeoff[1]
        assert dt > 0. and (r == catch or not r[8])
        vz = takeoff[4][2]-980.*dt
        if brake and r[1] > brake[1]:
            vz = min(0., brake[4][2]+196.*(r[1]-brake[1]))
            assert r[6] >= 5684.-.001
        else:
            assert not r[6]
        error = max(error, math.dist(r[4], [*takeoff[4][:2], vz]))
    assert error < .002
    # Интеграл скорости системы между двумя измерениями свободного
    # полёта. При достижении нуля поле меняет ускорение внутри интервала.
    for r, (t, _, v) in zip(air, d['free']):
        assert t == r[1] and v == r[4]
    position_error = 0.
    for (a, x, u), (b, y, v) in zip(d['free'], d['free'][1:]):
        assert a < b
        estimate = [p+.5*(s+t)*(b-a) for p, s, t in zip(x, u, v)]
        if brake and a >= brake[1]:
            # С момента остановки вертикальное перемещение равно нулю.
            # Не усреднять скорость на всё время, включая удержание веса.
            slowing = min(b-a, max(0., -u[2]/196.))
            estimate[2] = x[2]+slowing*(u[2]+98.*slowing)
        diff = math.dist(estimate, y)
        assert diff < .002
        position_error = max(position_error, diff)
    assert held == path[-1] and catch[1] < stop[1] <= held[1]-.5
    for r in path[path.index(stop):]:
        assert math.dist(r[2], d['target']) < .001 and max(math.hypot(*r[k]) for k in (3, 4)) < .001
    if case in ('jumpforward', 'jumpwall'):
        assert 0. < takeoff[2][0] < catch[2][0] < stop[2][0]
    # Различать высоту от исходной стойки и дополнительный подъём
    # корпуса за время без опор. Максимум — только по измеренным позам.
    peak = max(r[2][2] for r in air)
    assert peak > max(takeoff[2][2], catch[2][2])
    return dict(crouchCm=-d['low'], flightSeconds=catch[1]-takeoff[1],
                plannedSeconds=d['scheduled'], toTakeoffSeconds=takeoff[1]-path[0][1],
                toRestSeconds=stop[1]-path[0][1], afterCatchSeconds=stop[1]-catch[1],
                takeoff=takeoff[2], touchdown=catch[2], peakZCm=peak, riseInAirCm=peak-takeoff[2][2],
                lowAfterCatchCm=min(r[2][2] for r in path[right:]), airSamples=len(air),
                flightXCm=catch[2][0]-takeoff[2][0], systemVz=[takeoff[4][2], catch[4][2]],
                speedError=error, positionErrorCm=position_error, grips=held[8],
                peakHooksN=d.get('hookLoad', 0.), target=d['target'], heldSeconds=held[1]-stop[1])


if __name__ == '__main__':
    if not sys.argv[1:]:
        raise SystemExit('Укажите записи jump* или tether.')
    for path in map(Path, sys.argv[1:]):
        print(json.dumps(dict(report=path.name, **review(json.loads(path.read_bytes())))))
