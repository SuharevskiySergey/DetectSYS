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
FREE = dict(Walk=1, FastWalk=2, Trot=2, Run=3, Gallop=4)
WALK = ('Walk', 'FastWalk')


def quartet(data, *, mixed=False):
    """Сверить роли 4+4 во всех походках, включая полёт между шагами."""
    roles = data['quartet']
    observed = dict(stance=0, swing=0, transition=0)
    rows = data['rows']
    for i, row in enumerate(rows):
        if row[9] not in FREE:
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
            assert len(free) <= FREE[row[9]], row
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
            if a[9] in FREE and frames == 2:
                assert sorted(a[7]+a[8]) == [0, 2, 4, 6], a
                observed['swing' if a[7] else 'stance'] += 1
        assert all(observed[key] == roles[key] for key in observed)
    assert roles['swing'] <= roles['moving'] <= checked-roles['transition']
    assert roles['minHeld'] == min(len(r[8]) for r in rows if r[9] in FREE) and roles['reserveReaction'] == 0.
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
        if b[9] in FREE:
            for slot in sorted(lifted & previous):
                result.append(dict(slot=slot, goal=b[10]+1, cm=b[2][0], world=b[0]))
        previous = lifted
    if play is not None:
        logged = re.findall(r'Beholder replanted slot (\d+) by ', play)
        assert [x['slot'] for x in result] == list(map(int, logged)), (result, logged)
    return result


def wall_sequence(data, first, last, *, recovery=False):
    """№25: проверять опоры до выхода либо до первого сообщения об отказе."""
    rows = data['rows']
    path = data['detour']
    assert path[0][0] == first and len(path) == 8*(last[0]-first[0])
    assert all(path[int(8*(r[0]-first[0]))][0] == r for r in rows if r[10] == 24 and r[0] < last[0])
    origin = first
    old = {}
    slip = wrist = wait = peak = 0.
    braking = 0
    released = []
    moving = []
    for n, (row, forces, heads, tips) in enumerate(path):
        world, elapsed, pos, vel, system, coupled, field, swing, held, mode, index = row
        assert world == first[0]+n/8. and index == 24 and coupled and not field
        assert sorted(swing+held) == [0, 2, 4, 6]
        if recovery and mode == 'Brake':
            assert not swing and math.hypot(*vel) < .00001 and math.hypot(*system) < .00001
            braking += 1
        else:
            assert mode in FREE and len(swing) <= FREE[mode]
        assert len(heads) == len(forces) == 8
        assert all(len(v) == 3 and all(map(math.isfinite, v)) for v in [pos, vel, system, *heads, *forces])
        assert math.isfinite(elapsed) and (not n or elapsed >= path[n-1][0][1])
        if math.dist(origin[2], pos) > 1.:
            origin = row
        wait = max(wait, world-origin[0])
        assert wait < 90.
        # Ненагруженная кисть может оставаться в planted_slots до отрыва.
        loaded = {str(k) for k, f in enumerate(forces) if math.hypot(*f) > 0.}
        assert tips.keys() == loaded and loaded <= set(map(str, held))
        peak = max(peak, *(math.hypot(*f) for f in forces))
        for k, triple in tips.items():
            assert len(triple) == 3 and all(len(v) == 3 and all(map(math.isfinite, v)) for v in triple)
            if k in old:
                slip = max(slip, *(math.dist(a, b) for a, b in zip(old[k], triple)))
                wrist = max(wrist, math.dist(path[n-1][2][int(k)], heads[int(k)]))
        old = tips
        if set(swing)-set(moving):
            released.extend(sorted(set(swing)-set(moving)))
        moving = swing
    assert not slip and wrist < .001 and peak > 0. and released
    assert not replants([frame[0] for frame in path]+[last])
    side = max(abs(q[0][2][1]) for q in path)
    assert side > 300.
    return dict(seconds=last[0]-first[0], frames=len(path), maxWaitForCm=wait,
                sideCm=side, slipCm=slip, wristCm=wrist, peakN=peak, lifts=released, brakeFrames=braking)


def wall_exit(data, play=None, *, recovery=False):
    """Полный обход: обе проходные скорости, выдача следующей цели без повтора команды."""
    rows = data['rows']
    first, last = (next(r for r in rows if r[10] == k) for k in (24, 25))
    for i, row, x in ((24, first, 12640.), (25, last, 13710.)):
        assert [row[0], row[2]] == data['goals'][str(i)]
        assert math.dist(row[2], (x, 0., 0.)) < .01 and math.dist(row[3], (20., 0., 0.)) < .05
    assert all(r[0] < last[0] for r in rows if r[10] == 24)
    result = wall_sequence(data, first, last, recovery=recovery)
    result['exit'] = last
    if play:
        block, = re.findall(r'Wish 25 to (.*?)Wish 25/27 reached at ', play, re.S)
        assert 'Wish 26 to ' in play and 'Wish 25 retry' not in play and 'Surface search exhausted' not in block
        result['clocks'] = re.findall(r'(?:Detour|Narrow) clock at .*? intervals (\d+) accepted ([01])', block)
        result['alternatives'] = re.findall(r'Narrow alternative (\d+) at ', block)
        result['recoveries'] = block.count('Recovery: replanning')
    return result


def moving_regrip(rows, play):
    """Аварийный отрыв после другой лапы не считается повтором последнего шага."""
    contact, = re.findall(r'Ground contact slot (\d+) at [^\n]+ under ([\d.]+) N', play)
    slot, load = int(contact[0]), float(contact[1])
    assert slot == 0 and load > 98.
    part = play.split('Wish 8 to ')[1].split('Wish 8/27 reached')[0]
    assert 'Wish 8 retry' not in part and part.count('Lower bank regained:') == 1
    assert part.index('Ground contact slot ') < part.index('Lower bank regained:')
    section = [row for row in rows if row[10] == 7]
    # В короткой записи кадр публикации нагрузки может быть прорежен.
    # Смена набора захватов всегда сохраняется.
    i = next(j for j, r in enumerate(section) if r[2][0] > 4480.5 and r[7] == [slot])
    a, b = section[i-1:i+1]
    assert not a[7] and a[8] == [0, 2, 4, 6] and a[3][0] > .01
    j = next(j for j in range(i+1, len(section)) if not section[j][7])
    c = section[j]
    assert c[8] == a[8] and c[1] > b[1] and c[3][0] > .01
    assert all(q[7:9] == [[slot], [2, 4, 6]] for q in section[i:j])
    return dict(slot=slot, loadN=load, firstFreeCm=b[2], caughtCm=c[2], sampledSeconds=c[1]-b[1])


def road_grips(play):
    """Кисти и тяга прогноза №22. В двух стартах различается вход со спуска."""
    prefix, = re.findall(r'Wish 21 to (.*?)Ground stride wish 22 from ', play, re.S)
    rows = re.findall(r'Ground grip (\d+) (.*?) -> (.*?) drive ([^\r\n]+)', prefix)
    assert [int(r[0]) for r in rows] == [0, 2, 4, 6]
    result = {}
    for name, values in zip(('initial', 'exit', 'drive'), zip(*(r[1:] for r in rows)), strict=True):
        result[name] = [list(map(float, v.split())) for v in values]
        assert all(len(v) == 3 and all(map(math.isfinite, v)) for v in result[name])
    return result


def ground_loads(play, goal, rows):
    """Отделить тягу старого захвата от нового и сверить план с фактическим импульсом."""
    block, = re.findall(rf'Wish {goal} to (.*?)Wish {goal}/27 reached', play, re.S)
    assert block.count(f'Ground stride wish {goal} ') == 1
    (duration, steps, start), = re.findall(r'Stride selected \d+ of \d+ seconds (\S+) steps (\d+) start (\S+)', block)
    start = float(start)
    samples = [r for r in rows if r[10] == goal-1 and start < r[1] < start+float(duration)]
    assert samples and all(a[1] < b[1] for a, b in zip(samples, samples[1:]))
    spans = re.findall(r'Bound span ([^\r\n]+)', block)
    detail = re.findall(r'Stride span ([^\r\n]+)', block)
    assert len(spans) == len(detail) == int(steps)
    seconds = peak = 0.
    momentum = [0., 0., 0.]
    angular = [0., 0., 0.]
    stored = [0.]*4
    springs = [None]*4
    returned = lost = worst = 0.
    index = 0
    released = 0
    previous = 15
    last_lift = 0
    for a, b in zip(rows, rows[1:]):
        if b[1] > start:
            break
        lifted = set(b[7])-set(a[7])
        if lifted:
            last_lift = sum(1 << k for k in range(4) if 2*k in lifted)
    pending = 0
    lifts = []
    transfers = 0
    phases = []
    modes = tuple(FREE)
    last = [None]*4
    initial = []
    low = [0.]*4
    for j, (row, metrics) in enumerate(zip(spans, detail)):
        span = list(map(float, row.split()))
        stride = list(map(float, metrics.split()))
        assert len(span) == 27 and len(stride) == 45 and all(map(math.isfinite, span+stride))
        number, mask, dt = span[:3]
        assert number == stride[0] == j and dt > 0. and mask in range(16)
        mask = int(mask)
        assert j or mask == 15
        assert stride[1] in range(5) and mask.bit_count() >= (3, 2, 2, 1, 0)[int(stride[1])]
        mode = int(stride[1])
        if not phases or phases[-1][2:] != [mode, mask]:
            phases.append([seconds, seconds, mode, mask])
        phases[-1][1] = seconds+dt
        leaving = previous & ~mask
        if leaving:
            assert not last_lift & leaving, (goal, j, last_lift, leaving)
            last_lift = leaving
            lifts.append([j, [2*k for k in range(4) if leaving & (1 << k)]])
            pending |= leaving
            transfers += leaving.bit_count()
        released |= leaving
        previous = mask
        # Момент относительно общего центра масс — многочлен степени ≤ 4.
        # Пять отсчётов с равным шагом интегрируются формулой Буля.
        for axis in range(3):
            angular[axis] += dt/90.*math.fsum(w*m for w, m in zip(
                (7, 32, 12, 32, 7), stride[2+axis:17:3], strict=True))
        force = [0., 0., -580.*9.8]
        change = [0.]*3
        for k in range(4):
            a = span[3+6*k:6+6*k]
            b = span[6+6*k:9+6*k]
            x, y, rest, stiffness, work, drive, rate = stride[17+7*k:24+7*k]
            assert 0. <= rate <= 3500.01 and 0. <= drive <= 4910. and stiffness >= 0.
            if mask & (1 << k):
                if springs[k] is not None:
                    assert math.dist(springs[k], (rest, stiffness)) < .00001
                springs[k] = (rest, stiffness)
            else:
                springs[k] = None
            peak = max(peak, rate)
            before = .5*stiffness*max(0., rest-x)**2
            after = .5*stiffness*max(0., rest-y)**2
            assert abs(stored[k]-before) < .00001 and before-after-work > -.00001
            returned += max(0., before-after)
            lost += before-after-work
            stored[k] = after
            if leaving & (1 << k):
                assert math.hypot(*last[k]) < .00001
            last[k] = b
            if not mask & (1 << k):
                assert not any(a+b)
            # В первом интервале допускается натяг при входе. Затем
            # его модуль не должен возрастать даже на стыке интервалов.
            if j == 0:
                initial.append(a[2])
                low[k] = min(a[2], 0.)
            if released & (1 << k):
                assert min(a[2], b[2]) >= -.0001, (goal, j, k, a, b)
            assert a[2] >= low[k]-.0001 and b[2] >= min(0., a[2])-.0001, (goal, j, k, a, b)
            low[k] = min(0., b[2])
            for axis in range(3):
                force[axis] += a[axis]
                change[axis] += b[axis]-a[axis]

        # Реакция линейна по времени, поэтому кадр внутри интервала
        # проверяется по интегралу до его фактической доли.
        def impulse(u):
            return [p+dt*u*(f+.5*u*df) for p, f, df in zip(momentum, force, change)]

        while index < len(samples) and samples[index][1]-start <= seconds+dt+1.e-8:
            row = samples[index]
            u = min(1., (row[1]-start-seconds)/dt)
            assert u >= 0. and row[9] == modes[mode], (goal, j, row)
            # В самой точке посадки касание уже опубликовано, нагрузка
            # начнёт расти со следующего интервала.
            held = mask
            if u >= 1.-1.e-8 and j+1 < len(spans):
                held |= int(spans[j+1].split()[1])
            assert row[8] == [2*k for k in range(4) if held & (1 << k)], (goal, j, row)
            # Два последовательных отрыва могут попасть в один кадр.
            # Порядок проверен выше на физических интервалах, здесь
            # сравниваем набор новых взмахов между наблюдениями.
            raised = set(row[7])-set(samples[index-1][7] if index else ())
            assert raised == {2*k for k in range(4) if pending & (1 << k)}, (goal, j, pending, row)
            pending = 0
            worst = max(worst, math.dist(impulse(u), [5.8*v for v in row[4]]))
            index += 1
        momentum = impulse(1.)
        seconds += dt
    assert previous == released == 15 and abs(seconds-float(duration)) < .000001 and sum(stored) < .00001
    assert not pending and index == len(samples) and worst < .001, (goal, index, worst)
    # На 96 м шар и четыре свободные кисти в гнёздах движутся с 0,20 м/с.
    # На остальных выходах и все четыре ходовые кисти, и шар в покое.
    assert math.dist(momentum, (.2*540. if goal == 22 else 0., 0., 0.)) < .001, momentum
    target = [0., 0., 0.]
    if goal == 22:
        grips = road_grips(play)
        assert all(abs(z+98.-f) < .00001 for (_, _, z), f in zip(grips['drive'], initial, strict=True))
        # При нулевом вращении импульс движущейся группы приложен выше
        # центра масс девяти тел. Четыре опорные кисти остаются на месте.
        socket_z = .27537853240966797  # GaitCat::R, гнездо относительно центра шара, м
        gz = 1.05+40.*socket_z/540.
        for _, y, z in grips['exit']:
            target[1] += (gz-z)*10./580.*108.
            target[2] += y*10./580.*108.
    assert math.dist(angular, target) < .001, (goal, angular, target)
    return dict(intervals=len(spans), seconds=seconds, start=start, phases=phases, lifts=lifts,
                entryN=initial, impulseNs=momentum, angularNms=angular, transfers=transfers, peakRate=peak,
                returnedJ=returned, lostJ=lost, samples=index, maxErrorNs=worst)


def road_join(data, play):
    """От спуска до передачи на 96 м. Отделить подготовку от совместного шага."""
    assert data['case'] in ('bare', 'walklink') and data['passed'] and not data['finalPIE']
    assert not data['fieldPeak'] and not data['repeats'] and not data['slip'] and data['rate'] <= 3500.01
    rows = data['rows']
    start, stop = (next(i for i, r in enumerate(rows) if r[10] == g) for g in (21, 22))
    entry, leave = rows[start], rows[stop]
    for r, cm, speed in ((entry, 8040., 0.), (leave, 9600., 20.)):
        assert data['goals'][str(r[10])] == [r[0], r[2]]
        assert not r[7] and r[8] == [0, 2, 4, 6] and math.dist(r[2], (cm, 0., 0.)) < .1
        assert math.dist(r[3], (speed, 0., 0.)) < .001
        assert math.dist(r[4], (speed*540./580., 0., 0.)) < .001
    block, = re.findall(r'Wish 22 to (.*?)Wish 22/27 reached', play, re.S)
    assert 'Wish 22 retry' not in block and re.search(r'Wish 23 to .* forecast 1', play)
    assert block.count('Surface stride through ') == block.count('Ground stride wish 22 ') == 1
    (layout, seconds, intervals, at), = re.findall(
        r'Stride selected (\d+) of \d+ seconds (\S+) steps (\d+) start (\S+)', block)
    assert abs(leave[1]-float(at)-float(seconds)) < 1.e-6
    part = rows[start:stop+1]
    assert all(r[5] and not r[6] and r[9] in FREE and sorted(r[7]+r[8]) == [0, 2, 4, 6] for r in part)
    assert all(r[10] == 21 for r in part[:-1]) and not replants(rows, play)
    assert all(0. < b[0]-a[0] <= .25 and b[1] >= a[1]-1.e-8 for a, b in zip(part, part[1:]))
    first = next(i for i, r in enumerate(part) if r[1] > float(at)+1.e-6)
    assert first and all(r[3][0] > 0. for r in part[first:])
    assert any(len(r[7]) >= 2 for r in part[first:])
    prefix = walking(part[:first], methods=FREE)['total']
    full = walking(part, methods=FREE)['total']
    lifts = [sorted(set(b[7])-set(a[7])) for a, b in zip(part, part[1:]) if set(b[7])-set(a[7])]
    assert sum(map(len, lifts)) == full['transfers']
    result = dict(world=leave[0]-entry[0], seconds=float(seconds), intervals=int(intervals), layout=int(layout),
                  grips=road_grips(play), lifts=lifts,
                  moves=full['transfers'], prefixMoves=prefix['transfers'], prefixM=prefix['metres'],
                  ballMps=leave[3][0]*.01, systemMps=leave[4][0]*.01)
    if data['case'] == 'walklink':
        assert rows[-1] == data['finish'] == leave and set(data['goals']) == {'20', '21', '22'}
        assert math.dist(rows[0][2], (7730., 0., 105.)) < .1
        assert data['coupled'] == data['frames'] == 1+8*(leave[0]-rows[0][0])
    else:
        after = rows[stop+1]
        assert after[1] > leave[1] and after[2][0] > leave[2][0] and after[3][0] > 0.
        result.update(nextCm=after[2][0]-leave[2][0], nextSeconds=after[1]-leave[1])
    return result


def walking(rows, *, include_terrain=False, methods=WALK):
    """Продвижение по X за всё время шага, включая быстрый. Рысь и бег считаются отдельно."""
    def section():
        return dict(world=0., integrated=0., metres=0., swingMetres=0., lateralMetres=0.,
                    transfers=0, stationary=0.,
                    swinging=0., stillSwing=0., movingOnSupports=0., peakForward=0., minPlanted=8)

    total = section()
    goals = {}
    for a, b in zip(rows, rows[1:]):
        if a[9] not in methods and not (include_terrain and a[9] == 'Terrain'):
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


def grade_exit(data, play=None):
    """№26: от склона через места прежних отказов на сферах и трубах до выдачи №27."""
    assert data['case'] in ('bare', 'walkgrade') and data['passed'] and not data['finalPIE']
    assert not data['fieldPeak'] and not data['repeats'] and data['slip'] < .01 and data['rate'] <= 3500.01
    rows = data['rows']
    assert data['frames'] == data['coupled'] == 1+8*(rows[-1][0]-rows[0][0])
    path = rows[next(i for i, r in enumerate(rows) if r[10] == 25):]
    assert path[-1] == data['finish'] and path[-1][10] == 26
    for r, x in ((path[0], 13710.), (path[-1], 20600.)):
        assert [r[0], r[2]] == data['goals'][str(r[10])]
        assert math.dist(r[2], (x, 0., 0.)) < .1 and math.dist(r[3], (20., 0., 0.)) < .05
        assert not r[7] and sorted(r[8]) == [0, 2, 4, 6]
    order = []
    for a, b in zip(path, path[1:]):
        assert a[10] == 25 and a[5] and not a[6] and sorted(a[7]+a[8]) == [0, 2, 4, 6]
        assert 0. < b[0]-a[0] <= .25 and b[1] >= a[1]-1.e-8
        order.extend(k for k in b[7] if k not in a[7])
    assert order and not replants(path)
    world, physical = crossing(path, 25, 18186.5087)
    result = dict(seconds=path[-1][0]-path[0][0], transfers=len(order), order=order,
                  crossingWorld=world, crossingPhysical=physical)
    if play:
        segment, = re.findall(r'Wish 26 to (.*?)Wish 26/27 reached at ', play, re.S)
        assert 'Wish 27 to ' in play and 'Wish 26 retry' not in segment
        assert 'Beholder fold refused' not in segment and 'Surface search exhausted' not in segment
        result['folds'] = re.findall(r'Beholder fold slot [^\r\n]+', segment)
    return result


def straight(rows):
    """Середина первой прямой без поля: фиксированные границы и полные циклы отрыва."""
    end = next(i for i, r in enumerate(rows) if r[10] == 1)
    path = rows[:end+1]
    assert abs(path[0][2][0]) < .1 and abs(path[-1][2][0]-2000.) < .1
    assert all(r[9] in FREE and not r[6] and len(r[7]) <= FREE[r[9]] and
               sorted(r[7]+r[8]) == [0, 2, 4, 6] for r in path)
    assert all(b[2][0] >= a[2][0]-.001 for a, b in zip(path, path[1:]))
    begin, finish = (crossing(path, 0, x) for x in (500., 1500.))
    world, integrated = (b-a for a, b in zip(begin, finish))
    entry = [begin[k]-path[0][k] for k in (0, 1)]
    exit_time = [path[-1][k]-finish[k] for k in (0, 1)]
    assert min(*entry, world, integrated, *exit_time) > 0.
    lifts = [(i, k) for i, b in enumerate(path) if i and begin[0] <= b[0] < finish[0]
             for k in b[7] if k not in path[i-1][7]]
    cycles = []
    for i in range(0, len(lifts)-4, 4):
        cycle = path[lifts[i][0]:lifts[i+4][0]+1]
        a, b = cycle[0], cycle[-1]
        order = [k for j, k in lifts[i:i+4]]
        part = walking(cycle, methods=FREE)['total']
        if all(r[9] == 'Walk' for r in path):
            assert sorted(order) == [0, 2, 4, 6] and a[7] == b[7] == [order[0]]
            assert part['transfers'] == 4 and part['minPlanted'] == 3
        elif sorted(order) != [0, 2, 4, 6] or part['transfers'] != 4:
            # На редком кадре начала двух разных переносов могут совпасть.
            # Не восстанавливать из них вымышленный порядок.
            continue
        cycles.append(dict(order=order, startCm=a[2][0], endCm=b[2][0],
                           startWorld=a[0]-path[0][0], world=b[0]-a[0], integrated=b[1]-a[1],
                           swinging=part['swinging'], swingMetres=part['swingMetres'],
                           movingOnSupports=part['movingOnSupports'],
                           stationary=part['stationary'], stillSwing=part['stillSwing']))
    middle = [r[3][0]*.01 for r in path if begin[0] <= r[0] < finish[0]]
    assert cycles or any(r[9] != 'Walk' for r in path)
    return dict(startCm=500., endCm=1500., world=world, integrated=integrated, mps=10./world,
                modes={m: walking(path, methods=(m,))['total'] for m in FREE if any(r[9] == m for r in path)},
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


def stride_handoff(data, at):
    """Сверить реальные кисти до и после смены команды, включая расход остатка кадра."""
    rows, samples = data['rows'], data['entry']
    point = rows[at]
    i, = [j for j, q in enumerate(samples) if q['world'] == point[0]]
    assert 0 < i < len(samples)-1
    contact = samples[i]
    assert abs(contact['x']-2000.) < .001 and contact['elapsed'] == point[1]
    assert math.dist(point[4], (20.*540./580., 0., 0.)) < .001
    assert all(len(contact[k]) == 8 for k in ('heads', 'forces', 'handV'))
    width = 82. if data.get('weakened') else 105.
    for k, (head, drive, velocity) in enumerate(zip(contact['heads'], contact['forces'], contact['handV'])):
        assert math.dist(drive, (0., 0., -98. if k%2 else 1323.)) < .001
        assert math.dist(velocity, point[3] if k%2 else (0., 0., 0.)) < .001
        if k%2 == 0:
            square = (2000.+(width if k >= 4 else -width), width if k%4 else -width, -98.04)
            assert math.dist(head, square) < .02
    assert samples[i-1]['world'] == rows[at-1][0] and samples[i+1]['world'] == rows[at+1][0]
    slide = max(math.dist(contact['heads'][k], q['heads'][k])
                for q in (samples[i-1], samples[i+1]) for k in range(0, 8, 2))
    assert slide < .001
    return dict(halfWidthCm=width, maxWristShiftCm=slide, ballMps=point[3][0]*.01, systemMps=point[4][0]*.01,
                nextCm=rows[at+1][2][0]-point[2][0], nextSeconds=rows[at+1][1]-point[1])


def approach(data, play):
    """От первой стойки T до стены. Учитывать ожидание до фактического старта."""
    rows = data['rows']
    assert data['case'].startswith('road') and data['passed'] and not data['finalPIE']
    assert len(rows) == data['frames'] == data['coupled'] and rows[-1] == data['finish']
    assert not data['repeats'] and not data['fieldPeak'] and data['slip'] < .01 and data['rate'] <= 3500.01
    at = rows.index(data['through'])
    assert all(r[10] == (0 if i < at else 1) for i, r in enumerate(rows[:-1]))
    assert rows[-1][10] == 2 and all(r[5] and not r[6] for r in rows)
    assert all(a[0] < b[0] and a[1] <= b[1]+1.e-8 for a, b in zip(rows, rows[1:]))
    assert all(math.dist(r[2], (x, 0., 0.)) < .1 and math.dist(r[3], (v, 0., 0.)) < .001
               and not r[7] and r[8] == [0, 2, 4, 6]
               for r, x, v in [(rows[0], 0., 0.), (rows[at], 2000., 20.), (rows[-1], 2840., 0.)])
    assert not replants(rows, play)
    assert re.search(r'Wish 2 to .* forecast 1', play)
    assert 'Stand 11 stopped' not in play and 'Recovery: replanning' not in play
    end = rows[-1][:2]
    join = rows[at][:2]
    start = rows[0][:2]
    first = crossing(rows, 1, 2104.)
    last = crossing(rows, 1, 2748.)
    # На стыке остаётся ненулевая поступательная скорость. Учитывать
    # неистраченную долю кадра как время следующего участка, а не паузу.
    assert rows[at+1][2][0] > 2000. and rows[at+1][1] > join[1]
    if data['case'] == 'roadslow':
        # Контроль Ctrl+2: у прежнего поверхностного шага есть фазы покоя.
        assert 'Stride selected ' not in play and 'Stride preview deploy ' not in play
        assert all(r[9] == 'Walk' and len(r[7]) <= 1 for r in rows)
    else:
        assert all(math.hypot(*r[3]) > .001 for r in rows[at:-1])

    def span(a, b):
        return dict(world=b[0]-a[0], integrated=b[1]-a[1])

    def stamps(label):
        values = re.findall(r'^\[([^\]]+)\]\[ *\d+\]LogTemp: Display: '+label, play, re.M)
        return [datetime.strptime(value, '%Y.%m.%d-%H.%M.%S:%f') for value in values]

    (begin,), (through,), (finish,) = (stamps(f'Wish {i} to ') for i in (1, 2, 3))
    assert begin < through < finish
    wall = dict(straight=(through-begin).total_seconds(), approach=(finish-through).total_seconds(),
                total=(finish-begin).total_seconds())
    joining = {}
    if 'Surface stride through ' in play:
        # В подробной записи из всей начальной стойки оставлен последний
        # кадр. Дальше до смены цели нужна каждая поза, без остановок.
        start_index = at+1-len(data['straight'])
        assert 0 <= start_index < at
        assert all(math.hypot(*r[3]) < .001 and not r[7] for r in rows[:start_index])
        assert [q['row'] for q in data['straight']] == rows[start_index:at+1]
        assert all(math.hypot(*r[3]) > .001 for r in rows[start_index+1:at])
        joining = stride_handoff(data, at)
        (ready,), (checked,) = stamps('Bound preview matched '), stamps('Surface stride through ')
        assert begin <= ready <= checked < through
        wall.update(wait=(ready-begin).total_seconds(), check=(checked-ready).total_seconds())
        launches = stamps('Stride preview deploy ')
        if launches:
            wall.update(launches=len(launches), beforeStance=(begin-launches[-1]).total_seconds(),
                        preview=(ready-launches[-1]).total_seconds())
    return dict(total=span(start, end), to20=span(start, join), after20=span(join, end),
                wait=held_intervals(rows, (1, 2))[0]['initial']['1']['world'],
                straight=straight(rows), entry=span(join, first), steps=low_steps(rows), braking=span(last, end),
                quartet=quartet(data), walking=walking(rows)['total'], wall=wall, handoff=joining)


def ground_exits(rows):
    """Сопоставить выход с подвеса и весь первый подъём независимо от границы Walk/Terrain."""
    def section(first, last):
        path = rows[first:last+1]
        a, b = path[0], path[-1]
        assert not a[7] and not b[7] and a[8] == b[8] == [0, 2, 4, 6]
        order = []
        methods = []
        for left, right in zip(path, path[1:]):
            assert left[10] == a[10] and (left[9] in FREE or left[9] == 'Terrain'), left
            assert len(left[7]) <= FREE.get(left[9], 1) and sorted(left[7]+left[8]) == a[8], left
            if not methods or methods[-1]['method'] != left[9]:
                methods.append(dict(method=left[9], startCm=left[2][0], world=0.))
            methods[-1]['world'] += right[0]-left[0]
            order.extend(k for k in right[7] if k not in left[7])
        return dict(startCm=a[2][0], endCm=b[2][0], world=b[0]-a[0], integrated=b[1]-a[1],
                    transfers=len(order), order=order, methods=methods)

    # Первое Walk шестого желания ещё на ближнем берегу. Отсчёт
    # начинается только после последнего возврата с подвеса.
    end = next(i for i, r in enumerate(rows) if r[10] == 6)
    start = max(i for i, r in enumerate(rows[:end]) if r[10] == 5 and r[9] not in FREE)+1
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
            if set(b[7])-set(a[7]):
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
            if set(flying)-set(previous[7]):
                beats += 1
                transfers += len(set(flying).difference(previous[7]))
        if previous is None or index != previous[10]:
            assert index == len(marks) and not flying and len(planted) >= 3, row
            assert data['goals'][str(index)] == [world, position]
            expected = (20., 0., 0.) if index == 1 or index >= 22 else (0., 0., 0.)
            if 'edgeDrive' in data:
                expected = {9: (10., 0., 0.), 10: (0., 0., -12.), 12: (0., 0., 8.)}.get(index, expected)
            assert math.dist(speed, expected) < .001, row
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
        if play and 'Ground contact slot ' in play:
            roles['regrip'] = moving_regrip(rows, play)
            assert not roles['replants']
        elif play or roles['replants']:
            assert [(v['goal'], v['slot']) for v in roles['replants']] == [(8, 0)]
        if play and 'Ground stride wish 22 ' in play:
            roles['roadJoin'] = road_join(data, play)
        if play and 'recordLoads' in data:
            roles['loads'] = {str(g): ground_loads(play, g, rows) for g in (14, 17, 22)}
        if data['case'] == 'bare':
            roles['straight'] = straight(rows)
            if 'detour' in data:
                roles['wall'] = wall_exit(data, play)
    return dict(case=data['case'], fps=8, maxMarkerDeltaCm=error if reference is not None else None,
                maxSampledLag=window['peak']['lag'], lagGoalIndex=window['peak']['goal']-1,
                lagWindow=window, maxSampledLead=lead, finishLag=offset,
                held=held_intervals(rows, play=play), walking=walking(rows), lowSteps=low_steps(rows),
                otherPaces=walking(rows, methods=('Trot', 'Run', 'Gallop')),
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
        if data['case'] == 'walkgrade':
            report = dict(grade=grade_exit(data, play), quartet=quartet(data, mixed=True))
            print(json.dumps(dict(report=path.name, **report), ensure_ascii=False))
            continue
        if data['case'] == 'walklane':
            assert data['passed'] and not data['finalPIE'] and not data['fieldPeak']
            assert not data['repeats'] and not data['slip'] and data['rate'] <= 3500.01
            assert data['rows'][-1] == data['finish'] == data['laneExit'] and not replants(data['rows'], play)
            report = dict(wall=wall_exit(data, play), quartet=quartet(data, mixed=True))
            print(json.dumps(dict(report=path.name, **report), ensure_ascii=False))
            continue
        report = review(data, reference, play=play)
        previous = baselines.setdefault(data['case'], data)
        if previous is not data:
            report['swingComparison'] = compare_swings(previous, data)
        print(json.dumps(dict(report=path.name, **report), ensure_ascii=False))
        if reference is None:
            reference = data['goals']
