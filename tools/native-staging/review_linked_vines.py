"""Сверка перехватов под потолком по записям check_linked_gait.py."""
import json
import math
from pathlib import Path
import sys


UPPER = [1, 3, 5, 7]


def exchanges(path):
    """Смены пар в rows сохраняются и на T, где нет подробных записей arcs."""
    assert path and all(a[1] < b[1] and a[2][0] <= b[2][0]+.001 for a, b in zip(path, path[1:]))
    for row in path:
        moving, held = row[7:9]
        if moving:
            assert moving in ([1, 7], [3, 5]) and held == [k for k in UPPER if k not in moving]
            assert not row[6]
        else:
            assert held == UPPER
    events = [r for i, r in enumerate(path) if not i or r[7] != path[i-1][7]]
    assert len(events) >= 3 and len(events) % 2 == 1
    assert not events[0][7]
    for i in range(1, len(events), 2):
        start, end = events[i:i+2]
        if i > 1:
            assert events[i-2][7] == start[8]
        assert start[7] and not end[7]
        assert end[3][0] > 1. and abs(end[3][2]) < .001
    assert all(r[3][0] > 1. for r in path if events[1][1] <= r[1] <= events[-1][1])
    return events


def review(data):
    case = data['case']
    assert data['passed'] and not data['finalPIE']
    assert data['frames'] == data['coupled'] and not data['repeats']
    assert data['rate'] <= 3500.01 and data['slip'] < .01
    rows = data['rows']
    assert all(a[0] < b[0] and a[1] <= b[1]+1.e-8 for a, b in zip(rows, rows[1:]))
    assert all(r[5] and 0. <= r[6] <= data['fieldPeak'] for r in rows)
    beats = [r[7] for i, r in enumerate(rows) if r[7] and (not i or rows[i-1][7] != r[7])]
    assert len(beats) == data['swings']
    # Не склеивать две серии через отказ, остановку или обычный шаг.
    indices = [i for i, r in enumerate(rows) if r[9] == 'Brachiation']
    path = rows[indices[0]:indices[-1]+1] if indices else []
    assert len(path) == len(indices)
    if case in ('bare', 'course'):
        events = exchanges(path)
        assert all(r[-1] == 5 for r in path)
        return dict(arcs=len(events)//2, firstX=path[0][2][0], lastCatchX=events[-1][2][0],
                    minZ=min(r[2][2] for r in path), minCatchSpeed=min(r[3][0] for r in events[2::2]))
    short = case in ('gap', 'gapfield', 'gaprecover')
    assert short or case.startswith('vine')
    assert bool(data['fieldPeak']) == (case in ('vinefield', 'vinecut', 'gapfield'))
    assert data['mixed'][8] == [0, 2, 5, 7] and data['ceiling'][8] == UPPER
    assert data['mixed'][1] < data['ceiling'][1]
    arcs = data.get('arcs', [])
    result = dict(arcs=len(arcs), samples=sum(a['samples'] for a in arcs))
    if case in ('vineweak', 'vineblock'):
        assert not arcs and not path and data['walked'][2][0] > 382.
        assert data['walked'][9] == 'Walk'
        if case == 'vineweak':
            assert data['singleSteps'] >= 2 and 0. < data['peakRoof'] <= 2890.001
            singles = [r[7] for i, r in enumerate(rows) if r[7] and (not i or r[7] != rows[i-1][7])
                       and len(r[8]) == 3 and sorted(r[7]+r[8]) == UPPER]
            assert len(singles) == data['singleSteps']
            result.update(singleSteps=data['singleSteps'], peakRoof=data['peakRoof'])
        return dict(result, walkedTo=data['walked'][2][0])
    if case == 'vineloss':
        lost, fall = data['lost'], data['fall']
        assert len(arcs) == 1 and 'caught' not in arcs[0] and len(lost[8]) == 2
        assert not fall[8] and fall[9] != 'Brachiation' and fall[2][2] < -65.
        free = [r for r in rows if r[0] > lost[0]]
        assert free and free[-1] == fall and fall[1]-lost[1] >= .45
        # Внутренние силы не ускоряют центр масс всех девяти тел, в том
        # числе при переходах между коротким прогнозом и прямым расчётом.
        for prev, row in zip([lost]+free, free):
            assert prev[1] < row[1] and not row[8] and not row[6]
            dt = row[1]-lost[1]
            assert math.dist(row[4], [*lost[4][:2], lost[4][2]-980.*dt]) < .01
        return dict(result, freeSeconds=dt, systemSpeedZ=fall[4][2])
    # Финиш короткого стенда и возврат навигатору проверяет review_linked_recovery.
    if not short and case != 'vineredirect':
        end = data['finish']
        assert end == rows[-1] and end[8] == [0, 2, 4, 6] and not end[7]
        arrival = end if case == 'vinewalk' else data['arrival']
        goal = [1500., 0., 0.]
        assert math.dist(arrival[2], goal) < .1 and math.hypot(*end[3]) < .001
        if case == 'vinewalk':
            assert not arcs and not path
            return result
        quiet = data['quietSince']
        assert arrival[1] <= quiet[1] and min(end[j]-quiet[j] for j in (0, 1)) >= .5
        tail = rows[rows.index(arrival):]
        assert all(r[8] == end[8] and not r[7] for r in tail)
        assert all(a[1] < b[1] for a, b in zip(tail, tail[1:]))
        assert math.isclose(max(math.dist(r[2], goal) for r in tail), data['postDistance'], abs_tol=1.e-6)
        rest = tail[tail.index(quiet):]
        assert all(math.hypot(*r[3]) < .001 for r in rest)
        assert all(math.dist(a[2], b[2]) < .001*(b[1]-a[1])+1.e-6 for a, b in zip(rest, rest[1:]))
        result.update(settleSeconds=quiet[1]-arrival[1], heldSeconds=end[1]-quiet[1])
        if case == 'vinefield':
            # На дальнем берегу нет контакта корпуса с полом. Независимо
            # сложить внешние силы всех девяти тел, а не только силы в гнёздах.
            stand = data['fieldStand']
            assert len(stand) == len(rest) and len(stand) >= 2
            force_error = moment_error = 0.
            for sample, row in zip(stand, rest):
                assert sample['valid'] and sample['elapsed'] == row[1] and row[6] > 0.
                assert len(sample['forces']) == len(sample['heads']) == len(sample['angles']) == 4
                loaded = [i for i, f in zip(row[8], sample['forces']) if math.hypot(*f) > 0.]
                assert loaded == sample['loaded'] and len(loaded) >= 3
                for key in ('heads', 'angles'):
                    assert all(math.dist(a, b) < .001 for a, b in zip(stand[0][key], sample[key]))
                net = [math.fsum(axis) for axis in zip(sample['field'], *sample['forces'])]
                assert math.dist(net, sample['net']) < .001
                force_error = max(force_error, math.dist(net, [0., 0., 5684.]))
                moment_error = max(moment_error, math.hypot(*sample['moment']))
            assert force_error < .01 and moment_error < .01
            result.update(restSamples=len(stand), restLoaded=stand[-1]['loaded'],
                          restForceError=force_error, restMomentError=moment_error)

    # В rows попадает каждая смена переносимой пары. Сопоставить с
    # накопленными по всем кадрам экстремумами, включая короткие дуги.
    events = exchanges(path)
    assert len(events) == 1+2*len(arcs)
    grips = {}
    last = None
    for n, arc in enumerate(arcs):
        off, start, end = (arc[k] for k in ('released', 'first', 'caught'))
        assert start == events[2*n+1] and end == events[2*n+2]
        assert off[1] < start[1] < end[1] and off[8] == end[8] == UPPER
        assert start[7] == arc['moving']
        assert set(map(int, arc['grips'])) == set(start[8])
        # После переноса каждая кисть следующей опорной пары должна
        # держаться дальше по ходу, а не вернуться в старый след.
        for key, point in arc['grips'].items():
            if key in grips:
                assert point[0] > grips[key][0]+4.99
            grips[key] = point
        if last:
            assert last['caught'][1] < off[1]
            assert off[2][0] > last['caught'][2][0]
            assert math.isclose(off[3][0], last['caught'][3][0], abs_tol=.001)
        assert min(off[3][0], end[3][0]) > 1. and abs(end[3][2]) < .001
        assert abs(end[3][0]-off[3][0]) < .001 and end[2][0] > off[2][0]+25.
        assert arc['down'] and arc['up'] and arc['minZ'] < -10. and arc['peak'] > end[3][0]+5.
        # Это среднее расстояние от гнезда до неподвижной кисти по двум
        # опорам, а не сумма длин секций. В пролёте оно растёт и снова падает.
        spans = arc['length']
        assert arc['samples'] == len(spans) and min(spans) > 0.
        assert max(spans) > max(spans[0], spans[-1])
        assert arc['momentError'] < .01 and arc['maxLoad'] > 0.
        last = arc
    assert all(r[3][0] > 1. for r in path if arcs[0]['released'][1] <= r[1] <= end[1])
    durations = [a['caught'][1]-a['released'][1] for a in arcs]
    relays = [b['released'][1]-a['caught'][1] for a, b in zip(arcs, arcs[1:])]
    result.update(firstX=path[0][2][0], lastCatchX=end[2][0], relayX=data['relay'][2][0],
                  fromReleaseToCatch=end[1]-arcs[0]['released'][1],
                  swingSeconds=[min(durations), max(durations)],
                  relaySeconds=[min(relays), max(relays)] if relays else [],
                  meanSpanCm=[min(min(a['length']) for a in arcs), max(max(a['length']) for a in arcs)],
                  minZ=min(a['minZ'] for a in arcs), peakX=max(a['peak'] for a in arcs),
                  minCatchSpeed=min(a['caught'][3][0] for a in arcs),
                  maxLoad=max(a['maxLoad'] for a in arcs), momentError=max(a['momentError'] for a in arcs))
    if case == 'vineredirect':
        request, new, stop, held = (data[k] for k in ('redirect', 'redirected', 'stopped', 'held'))
        assert len(arcs) == 1 and request[8] == arcs[0]['first'][8]
        assert request[1] < end[1] < new[1] < stop[1] <= held[1]-.5
        assert all(r[8] == UPPER and r[-1] == 0 for r in (end, new, stop, held))
        assert all(math.dist(r[2], data['target']) < .01 and math.hypot(*r[3]) < .001 for r in (stop, held))
        return dict(result, redirectSeconds=stop[1]-request[1], target=data['target'])
    assert len(arcs) >= 3 and end[1] < data['finish'][1]
    if case == 'vinecut':
        assert data['cut'][8] == arcs[0]['first'][8]
        assert all(not r[6] for r in rows if r[1] >= data['cut'][1])
    if case == 'vinewish':
        assert len(data['refusedStep'][8]) == 2 and all(r[-1] == -1 for r in path)
    if case == 'vineview':
        assert len(data['shots']) == len(data['images']) == 8
        assert all(row[7] == arcs[1+i//4]['moving'] for i, row in enumerate(data['shots']))
    return result


if __name__ == '__main__':
    if not sys.argv[1:]:
        raise SystemExit('Укажите сохранённые отчёты стенда «Лианы».')
    for path in sys.argv[1:]:
        print(json.dumps(dict(report=Path(path).name, **review(json.loads(Path(path).read_bytes())))))
