"""Сверка эпизодов J по записи check_jump_stand.py и журналу того же Play."""
from collections import Counter
import json
import math
from pathlib import Path
import re
import sys


def review(data, log, *, stdout=False):
    assert data['passed'] and not data['finalPIE'] and not data.get('error')
    assert data['returned'] > data['keys'][-1][0]
    assert data['slip'] < .01 and data['rate'] <= 3500.01 and not data['repeats']
    case = data['case']
    keys = [k for _, k in data['keys']]
    _, start, play = log.partition('UWorldPartition::PostDuplicatePIE started')
    assert start and play.count('Shutting down PIE online subsystems' if stdout else 'BeginTearingDown for ') == 1
    errors = [s for s in play.splitlines() if any(e in s for e in (
        'Error:', 'Ensure condition failed', 'Assertion failed', 'Fatal error', 'Drive commit refused',
        'Live physics constraint at', 'Frame split refused', 'Surface commit refused',
        'Stand 23 stopped', 'Traceback (most recent call last)'))]
    assert not errors, errors[:3]
    notices = re.findall(r'MOV-\d\d', play)
    summary = {k: data[k] for k in ('case', 'frames', 'keys', 'slip', 'repeats', 'rate', 'returned', 'images')}
    summary['notices'] = notices
    if case == 'controls':
        assert keys == ['LeftShift+J', 'RightShift+J', 'C', 'C', 'O', 'J', 'O', 'Y', 'J', 'O', 'BackSpace']
        assert [row[1:] for row in data['slow']] == [[.1875, s] for s in ('repeat', 'switch', 'exit')]
        assert play.count('Show take 1:') == 3
        return dict(summary, slow=data['slow'])
    assert keys == ['J', *{'slow': ['O'], 'normal': ['O', 'O'], 'field': ['K', 'K']}.get(case, []), 'BackSpace']
    assert len(data['takes']) == 6 and sum(len(t['rows']) for t in data['takes']) == data['frames']
    assert re.findall(r'Show take (\d+):', play) == list('123456')
    ends = re.findall(r'Show take (\d+) complete at ([\d.]+) on (\d+) supports', play)
    assert [k for k, _, _ in ends] == list('123456')
    assert play.count('Show turn at ') == play.count('Show redirect in flight at ') == 1
    change, = re.findall(r'Show turn at X=([\d.]+) .*?velocity X=([\d.]+)', play)
    seconds, = re.findall(r'Stand 23 finished in ([\d.]+) s', play)
    assert abs(float(seconds)-float(ends[-1][1])) < .01
    results = []
    for n, (t, target) in enumerate(zip(data['takes'], (
            (62, 10, 0), (0, 0, 0), (20, 0, 0), (20, 0, 70), (0, 0, 70), (12, 6, 0))), 1):
        rows = t['rows']
        final = rows[-1]
        expected = [0, 2, 4, 6]+{4: [5, 7], 5: [1, 3, 5, 7]}.get(n, [])
        assert int(ends[n-1][2]) == len(expected)
        assert math.dist(final[2], target) < .11 and final[8] == expected and not final[7]
        assert math.hypot(*final[3]) < .001 and abs(final[6]) < .0001 and final[14] == 3*len(expected)
        assert all(a[0] < b[0] and a[1] <= b[1] for a, b in zip(rows, rows[1:]))
        assert final[11] == data['base']
        scales = sorted({round(r[11]/data['base'], 4) for r in rows})
        assert 0. < min(scales) <= max(scales) == 1.
        if case == 'normal' or (n == 1 and case != 'slow'):
            assert scales == [1.]
        elif case == 'slow':
            assert min(scales) <= .25
        elif n > 1 and case != 'main':
            assert min(scales) < 1.
        info = dict(frames=len(rows), position=final[2], yaw=final[5], feet=final[8],
                    scales=scales, end=float(ends[n-1][1]), maxWait=t['maxWait'])
        results.append(info)
        if n == 1:
            # Метка ставится перед очередной интеграцией. Поза совпадает
            # с опубликованным кадром до изменения цели преследования.
            changed, = [r for r in rows if r[7] and abs(r[2][0]-float(change[0])) < .00051
                        and abs(r[3][0]-float(change[1])) < .00051]
            turning = [r for r in rows if r[7] and r[6] > .0001 and r[3][0] > .01]
            assert changed[3][0] > .1 and changed[1] < turning[0][1] and t['turn'] == turning[0]
            assert final[5] > 5. and max(r[3][1] for r in rows) > .1
            moving = [r for r in rows if 2. < r[2][0] < 60.]
            assert min(r[3][0] for r in moving) > .001
            assert all(b[2][0] > a[2][0] for a, b in zip(moving, moving[1:]))
            rest = next(r for r in rows if r[2] == final[2] and math.hypot(*r[3]) < .001)
            assert final[1]-rest[1] >= .9999
            assert all(r[2] == final[2] and r[8] == expected and not r[7] for r in rows[rows.index(rest):])
            info.update(changeX=changed[2][0], changeSlot=changed[7], changeSpeed=changed[3][0],
                        turnTime=turning[0][1]-rows[0][1], overlap=len(turning), held=final[1]-rest[1],
                        minSpeed=min(math.hypot(*r[3]) for r in moving),
                        swings=sum(bool(b[7]) and a[7] != b[7] for a, b in zip(rows, rows[1:])))
            continue
        launch, catch, rest = (t[k] for k in ('launch', 'catch', 'rest'))
        airborne = [r for r in rows if not r[8]]
        assert airborne[0] == t['air'] and not launch[14] and not catch[14]
        assert all(launch[1] < r[1] < catch[1] and not r[14] for r in airborne)
        if case != 'field' or n != 2:
            for r in airborne+[catch]:
                vx, vy, vz = launch[4]
                assert math.dist(r[4], (vx, vy, vz-980.*(r[1]-launch[1]))) < .002
        assert min(r[2][2] for r in rows) < -5. and catch[8] == expected
        assert all(r[9] == 'Jump' for r in rows) and t['release'] < .001
        assert all(r[12] and r[2] == rest[2] and r[8] == expected for r in rows[rows.index(rest):])
        assert final[1]-rest[1] >= .9999 and abs(final[5]-(4. if n == 6 else 0.)) < .001
        serial = launch[10]
        if n == 6:
            assert airborne[0][10] == serial and catch[10] == serial+1 == final[10]
            assert abs(catch[5]) < .001 and abs(catch[2][1]) < .001
            redirected, = re.findall(r'Show redirect in flight at ([\d.]+)', play)
            assert abs(float(redirected)-airborne[0][1]) < .00001
            info['redirectTime'] = float(redirected)
        else:
            assert final[10] == serial
        assert Counter(i for i, _, _ in t['tips']) == Counter({i: 3 for i in expected})
        for i, p, normal in t['tips']:
            if i%2:
                axis = 0 if n == 4 else 2
                assert normal[axis] < -.999 and abs(p[axis]-(172. if n == 4 else 180.)) < 1.
            else:
                assert normal[2] > .999 and abs(p[2]+135.) < .01
        peak = max(r[13] for r in rows)
        if n in (4, 5):
            assert peak > 100. and final[13] > 0.
        info.update(flight=catch[1]-launch[1], airFrames=len(airborne), peak=peak, apex=max(r[2][2] for r in rows),
                    atContact=catch[2], held=final[1]-rest[1])
    if case == 'field':
        assert data['brake'][4][2] < data['braking'][0][4][2] <= .001 and data['braking'][1] >= 5683.999
        assert not data['cut'][8] and data['cut'][0] > data['braking'][0][0]
        summary.update(brake=data['brake'], braking=data['braking'], cut=data['cut'])
    return dict(summary, standSeconds=float(seconds), takes=results)


if __name__ == '__main__':
    print(json.dumps(review(json.loads(Path(sys.argv[1]).read_bytes()),
                            Path(sys.argv[2]).read_text(encoding='utf8', errors='replace')), indent=2))
