"""Сверка перехватов под потолком по записям check_linked_gait.py."""
import json
import math
from pathlib import Path
import sys


UPPER = [1, 3, 5, 7]
REDIRECTS = ('vineredirect', 'vineturn', 'vineup', 'vinerelay')


def exchanges(path, target=None):
    """Смены пар в rows сохраняются и на T, где нет подробных записей arcs."""
    assert path and all(a[1] < b[1] for a, b in zip(path, path[1:]))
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
    # При смене направления на четырёх захватах меняется и ось хода.
    # До последней посадки требуем продвижения вдоль исходной прямой.
    # После неё проверяем расстояние и проекцию скорости на новую цель.
    catch = events[-1][1]
    for a, b in zip(path, path[1:]):
        if target is None or a[1] < catch:
            assert a[2][0] <= b[2][0]+.001
        else:
            assert math.dist(b[2], target) <= math.dist(a[2], target)+.001
            assert sum((x-y)*v for x, y, v in zip(target, a[2], a[3])) >= -.001
    for i in range(1, len(events), 2):
        start, end = events[i:i+2]
        if i > 1:
            assert events[i-2][7] == start[8]
        assert start[7] and not end[7]
        assert end[3][0] > 1. and abs(end[3][2]) < .001
    assert all(r[3][0] > 1. for r in path if events[1][1] <= r[1] <= events[-1][1])
    return events


def catch_stride(data):
    """Отдельное желание из подвеса. Выход из него и возможный срыв — разные события."""
    case, rows = data['case'], data['rows']
    assert len(rows) == data['frames'] and all(a[1] < b[1] for a, b in zip(rows, rows[1:]))
    anchors = [1, 5] if case in ('vinecatchtwo', 'vinecatchcut') else [5]
    assert sorted(map(int, data['anchors'])) == sorted(map(int, data['peaks'])) == anchors
    assert min(data['peaks'].values()) > 100. and abs(data['turnYaw']-12.) < .01
    request = next(data[k] for k in ('blocked', 'weak', 'catchRequest') if k in data)
    assert request[8:10] == [anchors, 'AnchorTurn'] and request[6] > 0.
    assert data['unloading'][1] < data['one'][1] < request[1] and request in rows
    assert math.dist(request[2], (252., 8., -8.)) < .01 and math.hypot(*request[3]) < .001
    out = dict(arcs=0, initial=anchors, loads=data['peaks'])
    if case == 'vinecatchblock':
        assert request == rows[-1] == data['blocked'] and 'air' not in data
        return dict(out, blocked=True)
    held, rest = data['held'], data['rest']
    assert rows[-1] == held and held[1]-rest[1] >= .5
    tail = rows[rows.index(rest):]
    assert all(math.dist(r[2], rest[2]) < .001 and math.hypot(*r[3]) < .001 and
               math.hypot(*r[4]) < .001 and r[8] == rest[8] for r in tail)
    out.update(rest=rest[2], grips=rest[8], heldSeconds=held[1]-rest[1])
    if case == 'vinecatchweak':
        fall, brake = data['fall'], data['braking']
        assert request[1] < fall[1] < brake[1] <= rest[1] and fall == data['returned']
        assert not fall[6] and brake[6] > 0. and fall[4][2] < min(-.1, brake[4][2])
        assert all(5 in r[8] and r[9] != 'CatchStride' for r in rows[rows.index(request):])
        return dict(out, fallingZ=fall[4][2], brakingZ=brake[4][2], recovered=rest[1]-fall[1])
    air, touch, end = (data[k] for k in ('air', 'caught', 'exit'))
    assert request[1] < air[1] < touch[1] < end[1] < rest[1]
    assert sorted(air[7]+anchors) == touch[8] == end[8] and len(end[8]) == 3
    assert not touch[7] and math.hypot(*touch[3]) > 1.
    for r in rows[rows.index(air):rows.index(end)+1]:
        assert r[9:] == ['CatchStride', 0] and r[7:9] == (air[7:9] if r[1] < touch[1] else touch[7:9])
    assert [k for k, _, _ in data['atContact']] == air[7]
    assert max(max(f, v) for _, f, v in data['atContact']) < .001
    assert data['momentError'] < .01
    assert math.dist(end[2], data['target']) < .001 and math.hypot(*end[3]) < .001
    assert [k for k, f in enumerate(data['loadsAtExit']) if math.hypot(*f) > 1.] == end[8]
    total = [math.fsum(axis) for axis in zip(data['fieldAtExit'], *data['loadsAtExit'])]
    error = math.dist(total, (0., 0., 5684.))
    assert error < .01
    for k in air[7]:
        assert min(data['lookout'][k]) > 0. and max(data['takeoffLids'][k]) < .001
    if case == 'vinecatchcut':
        assert end[1] < data['recover'][1] < rest[1]
        assert all(not r[6] and set(end[8]).issubset(r[8]) for r in rows if r[1] > end[1])
        out['afterCut'] = rest[1]-end[1]
    else:
        assert held[8] == end[8] and math.dist(held[2], data['target']) < .001
    return dict(out, acquired=air[7], contact=touch[2], speedAtContact=math.hypot(*touch[3]),
                catchSeconds=touch[1]-request[1], exitSeconds=end[1]-request[1], exit=end[2],
                forceError=error, momentError=data['momentError'])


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
    if case.startswith('vinecatch'):
        # На границе 240 см может быть опубликован вход в серию, но
        # до смены команды не должно начаться ни одного перехвата.
        assert not path or path == [data['unloading']]
        start = data['unloading']
        assert start[8] == UPPER and not start[7] and math.hypot(*start[3]) < .001
        assert math.dist(start[2], (240., 0., 0.)) < .001
        return catch_stride(data)
    if case in ('bare', 'course'):
        events = exchanges(path)
        assert all(r[-1] == 5 for r in path)
        return dict(arcs=len(events)//2, firstX=path[0][2][0], lastCatchX=events[-1][2][0],
                    minZ=min(r[2][2] for r in path), minCatchSpeed=min(r[3][0] for r in events[2::2]))
    if case in ('vineone', 'vinepair'):
        anchors = [1, 5] if case == 'vinepair' else [5]
        begin, one, leave, stop, held = (data[k] for k in ('unloading', 'one', 'leave', 'stopped', 'held'))
        assert begin[8] == one[8] == UPPER and begin[1] < one[1] < leave[1] < stop[1] <= held[1]-.5
        turn = [r for r in rows if one[1] < r[1] < leave[1]]
        assert turn and all(r[8] == anchors and r[9] == 'AnchorTurn' and r[6] > 0. for r in turn+[leave])
        assert data['unloaded'] < 1.e-6
        if 'peaks' in data:
            refused = data['refusedStep']
            assert one[1] < refused[1] < leave[1] and math.hypot(*refused[3]) > 1.
            assert refused[8] == anchors and refused[9:] == ['AnchorTurn', 0]
            assert sorted(map(int, data['anchors'])) == sorted(map(int, data['peaks'])) == anchors
            assert min(data['peaks'].values()) > 100. and abs(data['turnYaw']-12.) < .01
            peaks = data['peaks']
        else:
            assert case == 'vineone' and data['peakOne'] > 100.
            peaks = {'5': data['peakOne']}
        assert math.dist(leave[2], (252., 8., -8.)) < .01 and math.hypot(*leave[3]) < .001
        for r in (stop, held):
            assert r[9] == 'Levitate' and not r[8] and math.dist(r[2], (342., 8., -8.)) < .01
            assert math.hypot(*r[3]) < .001 and math.hypot(*r[4]) < .001
        return dict(arcs=0, loads=peaks, refused='refusedStep' in data,
                    turnSeconds=leave[1]-one[1], exitSeconds=stop[1]-leave[1])
    if 'injected' in data:
        start = data['injected']
        assert start[2][0] > 207. and start[9] == 'Walk' and not path and not data.get('arcs')
        if case == 'vineabort':
            assert data['unloaded']-start[0] >= 3.
            return dict(arcs=0, unloaded=data['unloaded'])
        if case == 'vinefuture':
            end = data['lost']
            # Короткий прогноз гашения может снова стать доступен после
            # прямого расчёта. Проверять оба режима и передачу, а не фазу
            # чередования Physics/Swing в последней выборке.
            recovery = [r for r in rows if r[0] > start[0]]
            if not recovery or recovery[-1] != end:
                recovery.append(end)
            assert end[1]-start[1] >= 1.35 and end[0]-start[0] < 6.
            assert all(a[1] < b[1] for a, b in zip([start]+recovery, recovery))
            assert any(r[9] == 'Physics' for r in recovery)
            for r in recovery:
                assert r[8] == [0, 2] and r[9] in ('Physics', 'Swing') and not r[6]
                assert sorted(r[7]) == ([] if r[9] == 'Physics' else [1, 3, 4, 5, 6, 7])
        elif case == 'vinenew':
            end = data['newGoal']
            assert math.dist(end[2], data['target']) < .01 and math.hypot(*end[3]) < .001 and end[-1] == 0
        else:
            assert case in ('vinedelay', 'vineturnoff', 'vineswap')
            if case == 'vineswap':
                assert len(set(data['replacement'])) == 2 and start[2][0] > 237.
            end = data['walked']
            assert end[2][0] > 260. and not end[6] and end[9] == 'Walk'
            assert bool(data['fieldPeak']) == (case == 'vineturnoff')
        assert start[1] < end[1]
        return dict(arcs=0, afterChange=end[1]-start[1], method=end[9], held=end[8])
    short = case.startswith('gap')
    assert short or case.startswith('vine')
    assert bool(data['fieldPeak']) == (case in ('vinefield', 'vinecut', 'gapfield', 'gapcut', 'gapdamp',
                                               'vinefieldvary', 'gapfieldvary'))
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
    if not short and case not in REDIRECTS:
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
        if case in ('vinefield', 'vinefieldvary'):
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
    events = exchanges(path, data['target'] if case in REDIRECTS else None)
    assert len(events) == 1+2*len(arcs)
    grips = {}
    last = None
    origin = None
    relay_error = 0.
    for n, arc in enumerate(arcs):
        off, start, end = (arc[k] for k in ('released', 'first', 'caught'))
        assert start == events[2*n+1] and end == events[2*n+2]
        assert off[1] < start[1] < end[1] and off[8] == end[8] == UPPER
        assert start[7] == arc['moving']
        assert set(map(int, arc['grips'])) == set(start[8])
        if 'landed' in arc:
            assert set(map(int, arc['landed'])) == set(start[7])
            if last:
                # landed дано от старта стенда, grips — в мире UE.
                # Для всех переданных кистей должен подходить один сдвиг.
                for key, point in arc['grips'].items():
                    shift = [p-q for p, q in zip(point, last['landed'][key], strict=True)]
                    if origin is None:
                        origin = shift
                    relay_error = max(relay_error, math.dist(shift, origin))
                assert relay_error < .001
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
    if origin is not None:
        result.update(handedOver=2*len(relays), relayErrorCm=relay_error)
    result.update(firstX=path[0][2][0], lastCatchX=end[2][0], relayX=data['relay'][2][0],
                  fromReleaseToCatch=end[1]-arcs[0]['released'][1],
                  swingSeconds=[min(durations), max(durations)],
                  relaySeconds=[min(relays), max(relays)] if relays else [],
                  meanSpanCm=[min(min(a['length']) for a in arcs), max(max(a['length']) for a in arcs)],
                  minZ=min(a['minZ'] for a in arcs), peakX=max(a['peak'] for a in arcs),
                  minCatchSpeed=min(a['caught'][3][0] for a in arcs),
                  maxLoad=max(a['maxLoad'] for a in arcs), momentError=max(a['momentError'] for a in arcs))
    if case in REDIRECTS:
        request, stop, held = (data[k] for k in ('redirect', 'stopped', 'held'))
        assert len(arcs) == 1 and request[1] <= end[1] < stop[1] <= held[1]-.5
        if case == 'vinerelay':
            assert request == end
        else:
            assert request[8] == arcs[0]['first'][8] and request[1] < end[1]
            assert (request[3][2] > 2.) if case == 'vineup' else (request[3][2] < -2.)
        if case == 'vineredirect' and 'redirected' in data:
            assert end[1] < data['redirected'][1] < stop[1]
        assert all(r[8] == UPPER and r[-1] == 0 for r in (stop, held))
        assert all(r[-1] == 0 for r in rows if r[0] > request[0])
        assert all(math.dist(r[2], data['target']) < .01 and math.hypot(*r[3]) < .001 for r in (stop, held))
        approach = [r for r in path if end[1] <= r[1] <= stop[1]]
        assert approach and approach[0] == end
        result.update(pastTargetXCm=max(0., max(r[2][0] for r in approach)-data['target'][0]),
                      minVxAfterCatch=min(r[3][0] for r in approach))
        duration = stop[1]-request[1]
        if 'scheduled' in data:
            planned = data['scheduled']
            assert planned >= (6. if case == 'vineredirect' else 2.)-1.e-6
            assert planned-.001 <= duration <= planned+.1
            result['scheduled'] = planned
        else:
            # В vineE срок не записывался: после Brake остаток исполняла Stance.
            assert case == 'vineredirect' and data['redirected'][9] == 'Stance'
        return dict(result, redirectSeconds=duration, target=data['target'])
    assert len(arcs) >= 3 and end[1] < data['finish'][1]
    if case == 'vinecut':
        assert data['cut'][8] == arcs[0]['first'][8]
        assert all(not r[6] for r in rows if r[1] >= data['cut'][1])
    if case.startswith('vinewish'):
        refused = data['refusedStep']
        assert all(r[-1] == -1 for r in path)
        if case == 'vinewishrelay':
            assert refused == arcs[0]['caught']
        else:
            assert len(refused[8]) == 2 and (refused[3][2] > 2. if case == 'vinewishup' else refused[3][2] < -2.)
    if case == 'vineview':
        assert len(data['shots']) == len(data['images']) == 8
        assert all(row[7] == arcs[1+i//4]['moving'] for i, row in enumerate(data['shots']))
    return result


if __name__ == '__main__':
    if not sys.argv[1:]:
        raise SystemExit('Укажите сохранённые отчёты стенда «Лианы».')
    for path in sys.argv[1:]:
        print(json.dumps(dict(report=Path(path).name, **review(json.loads(Path(path).read_bytes())))))
