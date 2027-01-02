"""Сверка записи толстого блока из check_linked_gait.py без запуска UE."""
import csv
import io
import json
import math
from pathlib import Path
import sys


def timeline(info, text):
    """Сверить всё окно наблюдения, а на блоке ещё и каждую позу с тиком GaitFrames."""
    rows = info['rows']
    ticks = [q for q in csv.DictReader(io.StringIO(text))
             if rows[0][0]-.000001 <= float(q['world']) <= rows[-1][0]+.000001]
    assert len(ticks) == info['frames'] > 0
    assert all(int(q['tick']) == int(ticks[0]['tick'])+i for i, q in enumerate(ticks))
    times = [float(q['world']) for q in ticks]
    assert all(a < b for a, b in zip(times, times[1:]))
    # rows может пропускать кадры без смены метода и опор, arc — нет.
    j = 0
    for r in rows:
        while j < len(times) and times[j] < r[0]-.000001:
            j += 1
        assert j < len(times) and abs(times[j]-r[0]) < .000001
        j += 1
    result = dict(observed=len(ticks),
                  editorGaps=sum(int(b['frame']) != int(a['frame'])+1 for a, b in zip(ticks, ticks[1:])))
    path = info.get('arc')
    if path:
        start = min(range(len(times)), key=lambda i: abs(times[i]-path[0][0]))
        block = ticks[start:start+len(path)]
        assert len(block) == len(path)
        assert all(abs(float(q['world'])-p[0]) < .000001 for p, q in zip(path, block))
        result.update(frames=len(block), millisecondsMax=max(float(q['interval']) for q in block))
    return result


def quarter(leg, base, sign):
    # Не включать ни прямые участки, ни выравнивание у касательной.
    curve = [q for q in leg if base+.05 < q[4] < base+89.95]
    assert len(curve) >= 5 and min(q[4] for q in curve) < base+15 and max(q[4] for q in curve) > base+75
    assert all(sign*q[9] >= -.0001 and len(q[8]) >= 4 for q in curve)
    start, end = (base, base+90) if sign > 0 else (base+90, base)
    # Узнаём пары по фактическому удержанию, а не по номеру стенда или курсу.
    hooks = {1, 3, 5, 7}
    for q in curve:
        hooks.intersection_update(q[8])
    assert len(hooks) == 2
    braces = {1, 3, 5, 7}-hooks
    staging = set()
    for q in reversed(leg[:leg.index(curve[0])]):
        if abs(q[4]-start) > .05:
            break
        if braces.issubset(q[8]):
            staging.update(q[7])
        elif staging:
            break
    assert staging == {0, 2, 4, 6}
    flights = [q[7] for i, q in enumerate(curve) if q[7] and (not i or curve[i-1][7] != q[7])]
    assert sorted(k for flight in flights for k in flight) == [0, 2, 4, 6]
    if end != 90:
        assert len(flights) >= 3 and all(len(f) == 1 for f in flights[-2:])
        assert all(len(q[8]) >= 5 for q in curve if q[7] in flights[-2:])
    # Фактическая высота входа может отличаться от номинала стенда.
    radius = [q[6] for q in curve]
    spread = max(radius)-min(radius)
    assert spread < .05
    return dict(start=start, end=end, braces=sorted(braces), hooks=sorted(hooks), flights=flights,
                radiusCm=radius[0], radiusSpreadCm=spread,
                frames=len(curve), seconds=curve[-1][1]-curve[0][1], minHolds=min(len(q[8]) for q in curve))


def check_limbs(path, view, height, far):
    """Проверить гнёзда в системе шара и концы опорных лап в системе блока."""
    indices = [v[0] for v in view]
    assert indices[0] == 0 and indices == sorted(set(indices))
    assert {i for i in range(1, len(path)) if path[i][7:9] != path[i-1][7:9]} <= set(indices)
    previous = {}
    checks = hook_checks = brace_checks = 0
    braced = set()
    root_error = end_error = 0.
    for i, time, free, held, legs in view:
        q = path[i]
        assert [time, free, held] == [q[1], q[7], q[8]] and len(legs) == 8
        # Вращение в плоскости (наружу, вверх). Третья ось идёт вдоль ребра.
        angle = math.radians(q[5])
        c, s = math.cos(angle), math.sin(angle)
        roots = []
        for leg in legs:
            assert len(leg) == 41 and all(len(v) == 3 and all(map(math.isfinite, v)) for v in leg)
            u, v, depth = leg[0]
            x, z = u-q[2], v-q[3]
            roots.append((c*x-s*z, s*x+c*z, depth))
        if not i:
            initial = roots
            assert len(set(initial)) == 8
        root_error = max(root_error, *(math.dist(a, b) for a, b in zip(roots, initial)))
        current = {k: legs[k][-1] for k in held}
        if not i:
            clearance = current[0][1]
            assert clearance > 0.
        for k, (u, v, _) in current.items():
            # Центр опорной кисти отстоит от плоскости на ту же величину,
            # что и в стойке. На дуге верхняя пара уже на следующей грани.
            assert u <= 0. or -height <= v <= 0.
            face, gap = (0, v) if v > 0. else (180, -height-v) if v < -height else (90, u)
            assert abs(gap-clearance) < .02
            if k % 2 and .05 < q[4] % 90 < 89.95:
                base = 0 if q[4] < 90 else 90
                assert face == (base+90 if i < far else base)
                hook_checks += 1
            elif k % 2 and any(slot % 2 == 0 for slot in free):
                # До дуги дальняя пара страхует перестановку на исходной грани.
                assert face == round(q[4]/90.)*90
                braced.add((i < far, face))
                brace_checks += 1
        for k in current.keys() & previous.keys():
            end_error = max(end_error, math.dist(previous[k], current[k]))
            checks += 1
        previous = current
    # Каждая точка выгружена с округлением до 0,01 см по трём осям.
    assert root_error < .02 and checks and hook_checks and end_error < .02
    assert braced == {(True, 0), (True, 90), (False, 180), (False, 90)}
    return dict(samples=len(view), rootErrorCm=root_error, heldChecks=checks, endErrorCm=end_error,
                hookChecks=hook_checks, braceChecks=brace_checks)


def drive(path, forces, first, last, sign):
    """Измерения по опубликованным позам и усилиям, без меток планировщика."""
    angles = [0.]
    for a, b in zip(path[first:last], path[first+1:last+1]):
        angles.append(angles[-1]+sign*math.remainder(b[5]-a[5], 360.))
    def angle(i):
        return angles[i-first]
    def station(degrees):
        return min(range(first, last+1), key=lambda i: abs(angle(i)-degrees))
    def crossing_time(degrees):
        # Если через 0,1° проскочили за один кадр, ближайшим по углу
        # может оказаться самый первый кадр подхода, задолго до толчка.
        i = next(i for i in range(first+1, last+1) if angle(i) >= degrees)
        f = (degrees-angle(i-1))/(angle(i)-angle(i-1))
        return path[i-1][1]+f*(path[i][1]-path[i-1][1])
    def omega(i):
        return sign*math.degrees(path[i][9])
    def speed(i):
        return math.hypot(*forces[i][1:3])
    assert all(forces[i][0] == i and sorted(q[0] for q in forces[i][3]) == sorted(path[i][8])
               for i in range(first, last+1))
    middle = station(90)
    core = set(path[middle][8])
    # Кадр, ближайший к 90°, не обязательно попадает в стык. Сравниваем
    # контрольную позу по двум сторонам стыка, скорости — по реальным кадрам.
    right = next(i for i in range(first+1, last+1) if angle(i) >= 90.)
    weight = (90.-angle(right-1))/(angle(right)-angle(right-1))
    pose90 = [(1.-weight)*a+weight*b for a, b in zip(path[right-1][2:4], path[right][2:4])]
    result = dict(holds=sorted(core), omega=[omega(station(d)) for d in (45, 90, 135)],
                  speed=[speed(station(d)) for d in (45, 90, 135)],
                  middlePose=path[middle][2:4], middleAngle=angle(middle), pose90=pose90,
                  minOmega=min(omega(i) for i in range(station(10), station(170)+1)),
                  spinTime=crossing_time(179.9)-crossing_time(.1))
    # Обе схемы определяются из смены захватов, а не по номеру стенда.
    two = [i for i in range(first, last+1) if len(path[i][8]) == 2]
    if two:
        assert sign > 0 and two == list(range(two[0], two[-1]+1))
        end, grip = two[0]-1, two[-1]+1
        assert angle(end) < 90. < angle(grip) and first < end < grip < last
        pivot = set(path[two[0]][8])
        rear = set(path[end][8])-pivot
        core = set(path[grip][8])
        hooks = core-pivot
        assert not rear.intersection(hooks)
        assert all(set(path[i][8]) == pivot for i in two)
        assert all(len(path[i][8]) <= 4 for i in range(first, grip+1))
        start = end
        while start > first and angle(start) > .00001:
            start -= 1
        assert all(set(path[i][8]) == pivot | rear for i in range(start, end+1))
        reach = next(i for i in range(start, grip) if set(path[i][7]) & hooks)
        assert angle(reach) >= 50. and hooks.issubset(path[reach][7])
        assert all(not set(path[i][7]).intersection(path[i][8]) for i in range(start, grip+1))
        finish = next(i for i in range(grip, last+1) if angle(i) >= 180.-.00001 and abs(omega(i)) < .001)
        assert all(set(path[i][8]) == core for i in range(grip, finish+1))
        result.update(reachFrame=reach, reachAngle=angle(reach), gripFrame=grip,
                      reachFrom=angle(reach-1), wrapFrame=station(125.), wrapAngle=angle(station(125.)),
                      gripAngle=angle(grip), twoFrames=len(two), twoSeconds=path[grip][1]-path[end][1],
                      sequence=[4, 2, 4], launchFrame=start, bendFrame=station(165.),
                       bendAngle=angle(station(165.)), gripOmega=omega(grip), endFrame=finish,
                       rollSeconds=path[finish][1]-path[start][1])
        assert 0. < result['spinTime'] <= result['rollSeconds']
    else:
        overlap = [i for i in range(first, middle) if len(path[i][8]) == 6 and core.issubset(path[i][8])]
        assert overlap, ('Нет передачи на шести опорах перед 90°', first, middle, sorted(core))
        end = overlap[-1]
        start = end
        while start > first and set(path[start-1][8]) == set(path[end][8]):
            start -= 1
        assert start > first, ('Не видны опоры до перехвата', first, end)
        rear = set(path[end][8])-core
        hooks = core-set(path[start-1][8])
        pivot = core-hooks
        result.update(sixFrame=start, sequence=[4, 6, 4])
    # Для направлений, противоположных исходному, считать проекцию
    # на местную ось движения, а не на мировую горизонталь.
    # Нормаль опоры после переворота не совпадает с осью шара.
    # Узнаём её по положению центра относительно коробки.
    face = round(path[first][4]/90.)*math.pi/2
    axis = (sign*math.cos(face), -sign*math.sin(face))
    def push(i):
        return sum(x*axis[0]+z*axis[1] for k,x,z,*_ in forces[i][3] if k in rear)
    def forward(i):
        return sum(a*v for a,v in zip(axis, forces[i][1:3]))
    def torque(i, pair):
        return sign*sum(v[3] for v in forces[i][3] if v[0] in pair)
    def power(i, pair):
        vx, vz = forces[i][1:3]
        return sum(.01*(x*vx+z*vz)+m*path[i][9] for k,x,z,m,*_ in forces[i][3] if k in pair)
    def integrate(begin, finish, value):
        return math.fsum(.5*(value(i)+value(i-1))*(path[i][1]-path[i-1][1])
                         for i in range(begin+1, finish+1))
    spins = range(start, (finish if two else station(179.9))+1)
    later = range(middle, spins.stop)
    # Полная работа и погашенное вращение на приёмной паре различны:
    # при подъёме эта же пара поднимает центр против силы тяжести.
    push_window = range(start, end+1)
    if two:
        # За первым провалом может последовать разгон. По скорости на 90°
        # и разности высот концов такой повторный толчок не обнаружить.
        before90 = range(end, right)
        def minimum_to_90(value):
            limit = value(right-1)*(1.-weight)+weight*value(right)
            return min(limit, min(map(value, before90)))
        height = [-axis[1]*path[i][2]+axis[0]*path[i][3] for i in range(end, finish+1)]
        result.update(rearTorque=max(torque(i, rear) for i in push_window),
                      rearAngularImpulse=integrate(start, end, lambda i: torque(i, rear)),
                      minForwardTo90=minimum_to_90(forward),
                      minSpinTo90=minimum_to_90(omega),
                      minSpinToGrip=min(omega(i) for i in range(end, grip+1)),
                      pivotPositiveWork=integrate(end, grip, lambda i: max(0., power(i, pivot))),
                      pivotNetWork=integrate(end, grip, lambda i: power(i, pivot)),
                      reboundCm=rise(height))
    # Отступление при установке страховки может закончиться ещё до
    # передачи веса. Учитываем весь подход в системе исходной грани.
    travel = [axis[0]*q[2]+axis[1]*q[3] for q in path[first:start+1]]
    result.update(approachReverseCm=math.fsum(max(0., a-b) for a, b in zip(travel, travel[1:])),
                  heldDuringSpin=sum(path[i][1] <= path[i-1][1]+1.e-8 for i in spins if i > start),
                  peakPush=max(map(push, push_window)),
                  sampledImpulse=integrate(start, end, push),
                  propulsiveImpulse=integrate(start, end, lambda i: max(0., push(i))),
                  peakForward=max(map(forward, push_window)), liftForward=forward(end),
                  rearWork=integrate(start, end, lambda i: power(i, rear)),
                  pivotTorque=max(abs(torque(i, pivot)) for i in spins),
                  brakeTorque=min(torque(i, hooks) for i in later),
                  brakeWork=integrate(middle, spins.stop-1, lambda i: min(0., power(i, hooks))),
                  hookWork=integrate(middle, spins.stop-1, lambda i: power(i, hooks)),
                  spinBrake=integrate(middle, spins.stop-1, lambda i: min(0., torque(i, hooks)*math.radians(omega(i)))),
                  pivotBrake=integrate(middle, spins.stop-1, lambda i: min(0., torque(i, pivot)*math.radians(omega(i)))),
                  rollFloor=min(omega(i) for i in range(end, station(175)+1)),
                  minTravel=min(speed(i) for i in spins),
                  hookPull=max(power(i, hooks) for i in spins))
    if len(hooks) == 2 and len(rear) == 2:
        assert len(pivot) == 2 and len(core) == 4
        if not two:
            assert set(path[start-1][8]) == pivot | rear
            assert all(set(path[j][8]) == core for j in range(end+1, spins.stop))
        # Пара с предыдущей грани переставляется только после доворота.
        placements = [k for j in range(spins.stop, last+1) for k in set(path[j][7])-set(path[j-1][7])
                      if k in pivot]
        assert sorted(placements) == sorted(pivot)
        assert not any(pivot.issubset(path[j][7]) for j in range(spins.stop, last+1))
        result.update(replant=placements)
    if len(forces[start][3][0]) >= 11:
        anchors = {v[0]: v[7:10] for v in forces[start][3]}
        if two:
            anchors.update({v[0]: v[7:10] for v in forces[grip][3] if v[0] in hooks})
            # Проекция точки захвата на грань: центр кисти выше неё
            # на величину зазора века, а не в самой точке захвата.
            normal = (-axis[1], axis[0])
            errors = []
            for i in spins:
                for v in forces[i][3]:
                    if v[0] not in pivot:
                        continue
                    x, z = (v[j+7]-normal[j]*6.96-path[i][j+2] for j in (0, 1))
                    errors.append(abs(x*v[6]-z*v[5])/math.hypot(*v[5:7]))
            result.update(lineErrorCm=max(errors), maxHandN=max(v[4] for i in spins for v in forces[i][3]),
                          peakDamperN=max(v[11] for i in spins for v in forces[i][3]))
        for i in spins:
            for k,x,z,m,f,u,v,*rest in forces[i][3]:
                assert all(map(math.isfinite, (x,z,m,f,u,v,*rest)))
                assert abs(.01*(v*x-u*z)-m) < .001
        result.update(heldError=max(math.dist(anchors[v[0]], v[7:10]) for i in spins for v in forces[i][3]),
                      tension=max(v[10] for i in spins for v in forces[i][3]),
                      hookPoints=[anchors[k] for k in sorted(hooks)])
        assert result['heldError'] < .01
    result.update(rear=sorted(rear), hooks=sorted(hooks), pivot=sorted(pivot),
                  overlap=0. if two else path[end][1]-path[start][1], entrySpeed=speed(start),
                  liftSpeed=speed(end), liftOmega=omega(end), liftAngle=angle(end),
                  releaseFrame=end, middleFrame=middle,
                  stopSpeed=speed(last), spinExit=omega(station(179.9)),
                  lastSpeed=speed(station(179.9)), lastOmega=omega(last))
    return result


def rise(values):
    """Наибольший подъём от уже пройденного минимума ряда."""
    low = values[0]
    maximum = 0.
    for v in values:
        low = min(low, v)
        maximum = max(maximum, v-low)
    return maximum


def withdrawal(path, forces, wrists, turn):
    """Измерить однократную уборку в системе исходной грани по обеим кистям."""
    start, end = turn['releaseFrame'], turn['gripFrame']
    face = round(path[turn['launchFrame']][4]/90.)*math.pi/2
    result = []
    for k in turn['rear']:
        anchor, = [v for v in forces[start][3] if v[0] == k]
        points = [[*anchor[7:9], anchor[12]]]+[wrists[i][k] for i in range(start+1, end)]
        spans = [p[2] for p in points]
        stow = next(j for j in range(1, len(spans)) if k not in path[start+j][7])
        assert stow > 1 and max(spans[stow:]) < .001 and all(k not in q[7] for q in path[start+stow:end])
        # Сразу после отрыва кисть ещё неподвижна, гнездо уходит вперёд.
        # Первичное удлинение учитываем отдельно от повторного выдвижения.
        peak = next(j for j in range(stow) if spans[j+1] < spans[j])
        back = [z*math.sin(face)-x*math.cos(face) for x,z,_ in points[:stow+1]]
        result.append(dict(slot=k, stowFrame=start+stow, initialCm=spans[0], peakCm=spans[peak], reverseCm=rise(back),
                           reextendCm=rise(spans[peak:]), stowSeconds=path[start+stow][1]-path[start][1],
                           stowAngle=turn['liftAngle']+math.remainder(path[start+stow][5]-path[start][5], 360.)))
    return result


def joins(path, forces):
    """Измерить стыки независимо от округления экранного угла и шага редактора."""
    assert len(path) == len(forces)
    out = []
    for goal, axis, direction in ((9, 1, 1), (10, 2, -1), (12, 2, 1)):
        indices = [i for i, q in enumerate(forces) if q[5] == goal]
        j = indices[0]
        assert indices == list(range(j, j+len(indices)))
        end = next(i for i in indices if abs(math.remainder(path[i][5]-path[j][5], 360)) > 1.)
        # У входа №9 поступательная скорость поворачивает от +X к +Y.
        # До освобождения последней поворотной опоры проверяем на стене
        # также весь хвост предыдущего переворота.
        begin = j
        if goal != 9:
            while begin and abs(math.remainder(path[begin-1][5]-path[j][5], 360)) < 1.:
                begin -= 1
        y = [direction*path[i][axis+1] for i in range(begin, end+1)]
        dy = [b-a for a, b in zip(y, y[1:])]
        speeds = [math.hypot(*forces[i][1:3], forces[i][4]) for i in range(begin, end+1)]
        # На боковом входе X должен оставаться постоянным с отрыва
        # первой кисти до её посадки. Одного максимума X недостаточно:
        # за ним могло начаться обратное движение ещё на взмахе.
        change = j
        if goal == 9:
            lift = next(i for i in range(j, end) if path[i][7])
            touch = next(i for i in range(lift+1, end) if not path[i][7])
            assert len(path[lift][7]) == 1
            # В первом кадре с опорой уже может идти возврат веса.
            swing_speed = max(abs(forces[i][4]) for i in range(lift, touch))
            assert swing_speed <= .00001, (lift, touch, swing_speed)
            change = max(touch-1, max(range(j, end+1), key=lambda i: -forces[i][6]))
        approach = [-q[6] for q in forces[j:change+1]]
        through = [-q[4] if goal == 9 else direction*q[axis] for q in forces[j:change+1]]
        out.append(dict(goal=goal, frame=j, entry=[-forces[j][4], *forces[j][1:3]],
                        elapsed=path[j][1], world=path[j][0],
                        minSpeed=min(speeds), reverseCm=-sum(d for d in dy if d < 0.),
                        maxRetreatCm=max(0., y[j-begin]-min(y[j-begin:])),
                        minForward=min(direction*forces[i][axis] for i in range(begin, end+1)),
                        minApproach=min(through), approachReverseCm=sum(max(0.,a-b) for a,b in zip(approach,approach[1:])),
                        acrossCm=max(abs(forces[i][6]-forces[j][6]) for i in range(begin, end+1)),
                        heldFrames=sum(path[i][1] <= path[i-1][1]+1.e-8 for i in range(begin+1, end+1))))
    return out


def link_clearance(a, b, height):
    """Минимум по всему звену до сечения блока, продолженного вдоль ребра."""
    x, z = a[:2]
    dx, dz = b[0]-x, b[1]-z
    cuts = [0., 1.]
    for offset, slope in ((x, dx), (z, dz), (z+height, dz)):
        if slope and 0. < -offset/slope < 1.:
            cuts.append(-offset/slope)
    cuts.sort()
    # Между пересечениями прямых граней вектор от ближайшей точки
    # прямоугольника до оси линейный. Найти его кратчайшую длину.
    def delta(t):
        u, v = x+t*dx, z+t*dz
        return max(u, 0.), v-min(0., max(-height, v))
    best = math.inf
    u, v = delta(0.)
    for t in cuts[1:]:
        p, q = delta(t)
        du, dv = p-u, q-v
        span = du*du+dv*dv
        k = min(1., max(0., -(u*du+v*dv)/span)) if span else 0.
        best = min(best, math.hypot(u+k*du, v+k*dv))
        u, v = p, q
    return best


def driven_limbs(path, forces, view, turns, height, wrists=None):
    """Сопоставить опубликованные цепи, неподвижные захваты и импульсы."""
    sample_ids = [q[0] for q in view]
    assert sample_ids[0] == 0 and sample_ids == sorted(set(sample_ids))
    assert {i for i in range(1, len(path)) if path[i][7:9] != path[i-1][7:9]} <= set(sample_ids)
    longest = section = error = 0.
    room = shaft = math.inf
    xy_error = math.sqrt(2)*.005
    length_error = math.sqrt(3)*.01
    spans = [{k: [] for k in t['pivot']} for t in turns]
    bends = []
    excess = []
    retraction = []
    for i, time, free, held, legs in view:
        assert len(legs) == 8 and [time, free, held] == [path[i][1], *path[i][7:9]]
        loads = {v[0]: v for v in forces[i][3]}
        for k, leg in enumerate(legs):
            assert len(leg) == 41 and all(math.isfinite(x) for point in leg for x in point)
            lengths = list(map(math.dist, leg, leg[1:]))
            if wrists and i in wrists:
                x, z, chord = wrists[i][k]
                assert math.dist(leg[-1][:2], (x, z)) <= xy_error
                assert abs(math.dist(leg[0], leg[-1])-chord) <= length_error
            section = max(section, max(lengths))
            longest = max(longest, math.fsum(lengths))
            # По расстояниям до концов отсекаем заведомо далёкие звенья.
            distances = [math.hypot(max(x, 0.), max(z, -height-z, 0.)) for x, z, _ in leg]
            arc = 0.
            for j, length in enumerate(lengths):
                # GaitFilm::ShaftRadius для этого стенда: больший радиус
                # у начала звена. Округление не должно занизить радиус.
                u = min(1., arc/25.)
                radius = 3.75-1.25*u*u*(3.-2.*u)
                if min(distances[j], distances[j+1])-length*.5 < max(room, shaft+radius):
                    gap = link_clearance(leg[j], leg[j+1], height)
                    room, shaft = min(room, gap), min(shaft, gap-radius)
                arc += max(0., length-length_error)
            if k not in loads:
                continue
            load = loads[k]
            error = max(error, math.dist(leg[-1], load[7:10]),
                        math.dist(leg[0][:2], [path[i][2]+load[5], path[i][3]+load[6]]))
            assert abs(load[10]) < 1.e-8
            for t, bucket in zip(turns, spans):
                if t.get('launchFrame', t.get('sixFrame')) <= i <= t['middleFrame'] and k in bucket:
                    bucket[k].append(math.fsum(lengths))
    # Боковая проекция: не сравнивать поперечный разнос гнёзд с изгибом.
    for turn in turns:
        if 'bendFrame' not in turn:
            continue
        # Перемещение конца относительно гнезда не обнаружит удлинения
        # из-за распрямления или изгиба. Отдельно суммируем все 40 секций.
        for k in turn['rear']:
            legs = [legs[k] for frame, _, _, _, legs in view
                    if turn['releaseFrame'] <= frame <= turn['gripFrame']]
            sizes = [math.fsum(map(math.dist, leg, leg[1:])) for leg in legs]
            peak = next(j for j in range(len(sizes)-1) if sizes[j+1] < sizes[j])
            retraction.append(dict(slot=k, peakCm=sizes[peak], reextendCm=rise(sizes[peak:])))
            if wrists:
                assert sizes[-1] < .01 and retraction[-1]['reextendCm'] <= 2.*40*length_error
        # Изменение длины — работа телескопа, а не мера распрямления.
        # Сравнить длину в 3D с хордой до начала обхода кромки.
        slack = []
        for frame, _, _, _, segments in view:
            if not turn['launchFrame'] <= frame <= turn['middleFrame']:
                continue
            for k in turn['pivot']:
                points = segments[k]
                slack.append((math.fsum(map(math.dist, points, points[1:]))-math.dist(points[0], points[-1]),
                              frame, k))
        peak, frame, k = max(slack)
        excess.append(dict(cm=peak, frame=frame, slot=k,
                           angle=turn['middleAngle']+math.remainder(path[frame][5]-path[turn['middleFrame']][5], 360.)))
        i, _, _, held, legs = min(view, key=lambda row: abs(row[0]-turn['bendFrame']))
        def bow(k):
            assert k in held
            x, z, _ = legs[k][0]
            dx, dz, _ = (b-a for a, b in zip(legs[k][0], legs[k][-1]))
            return max(abs((a-x)*dz-(b-z)*dx) for a,b,_ in legs[k])/math.hypot(dx,dz)
        pair = [[bow(k) for k in turn[role]] for role in ('pivot', 'hooks')]
        angle = turn['bendAngle']+math.remainder(path[i][5]-path[turn['bendFrame']][5], 360.)
        assert abs(angle-165.) < 6. and max(map(max, pair))-min(map(min, pair)) < 4., (angle, pair)
        bends.append(dict(frame=i, angle=angle, pivotCm=pair[0], hooksCm=pair[1]))
    # Точки округлены до 0,01 см; предел звена этой модели — 6,25 см.
    room -= xy_error
    shaft -= xy_error
    assert section <= 6.25+length_error and error < .01 and shaft > 0.
    assert longest < 250.-40*length_error
    changes = [[max(v)-min(v) for v in s.values()] for s in spans]
    assert all(min(pair) > 1. for pair in changes)
    return dict(samples=len(view), maxSectionCm=section, longestCm=longest, errorCm=error,
                axisClearanceLowerCm=room, shaftClearanceLowerCm=shaft,
                pivotChangeCm=changes, bends=bends, earlyExcess=excess, rearChains=retraction)


def tether(info):
    import re
    lines = info['guide']
    assert lines[-1] == 'Guide check 1'
    result = {}
    for name in ('first wrap', 'unwrap'):
        line, = [q for q in lines if q.startswith('Guide '+name+' ')]
        impulse, edge, residual = map(float, re.fullmatch(
            rf'Guide {name} tension (\S+) edge (\S+) error (\S+)', line).groups())
        assert impulse > 0. and residual < 1.e-8
        assert edge > 0. if name == 'first wrap' else edge == 0.
        result[name] = dict(tension=impulse, edge=edge, error=residual)
    pair = [q for q in lines if re.match(r'Guide step \d+ mask \d+ taut 2 edge 2 ', q)]
    assert pair and any(q.startswith('Guide result 1 ') and q.endswith('plate 1') for q in lines)
    result['pairError'] = max(float(q.split()[-1]) for q in pair)
    assert result['pairError'] < 1.e-8
    return result


def review(info, play=None):
    assert info['passed'] and info['finalPIE'] is False and not info.get('error')
    case = info['case']
    assert info['frames'] == info['coupled'] and info['slip'] < .01 and info['rate'] <= 3500.01
    assert not info['repeats']
    if case == 'tether':
        return tether(info)
    if case in ('edge', 'bareedge'):
        from review_linked_plan import sheet
        assert play, 'Для сверки оборотов тонкой плиты нужен журнал PIE'
        return sheet(info, play)
    if case == 'ceiling':
        # Внутренний угол: пройти со сменой опор без внешней дуги.
        rows = info['rows']
        top = max(rows, key=lambda r: r[2][2])
        assert info['fieldPeak'] > 0. and math.dist(top[2], (-12., 0., 80.)) < .01
        assert not top[7] and sorted(top[8]) == [1, 3, 5, 7]
        for r in (rows[0], rows[-1]):
            assert not r[7] and sorted(r[8]) == [0, 2, 4, 6] and math.hypot(*r[2]) < .01
        assert math.hypot(*rows[-1][3]) < .001
        return dict(ceiling=top, gameSeconds=rows[-1][0]-rows[0][0])
    if case == 'blockguard':
        assert info['refused'] and not info['swings'] and info['arc']
        assert all(not q[7] and sorted(q[8]) == [0, 2, 4, 6] and math.dist(q[2:4], (-155., 105.)) < .01
                   for q in info['arc'])
        if play:
            assert play.count('Stand 12 stopped') == 1 and 'Stand 12 finished' not in play
        return dict(refused=True)
    if 'arc' not in info:
        assert not case.startswith(('block', 'trailblock')) and case not in ('bare', 'course')
        return {}
    assert (info['fieldPeak'] > 0.) == (case.endswith('field') or case == 'course')
    path = info['arc']
    if case in ('blockvary', 'blockvaryfield'):
        gaps = [b[0]-a[0] for a, b in zip(path, path[1:])]
        assert min(gaps) > 0. and max(gaps) > 3.*min(gaps)
    trail = case in ('bare', 'course', 'trailblock', 'trailblockfield')
    two = 'two' in case or case == 'blockside' or trail
    height = 310. if case == 'blockside' or trail else 340.
    peak = 180 if two else 90
    assert 'side' in info and ('below' in info) == two and 'finish' in info
    target = (-155., -height-105.) if two else (105., -155.)
    far = min(range(len(path)), key=lambda j: math.dist(path[j][2:4], target))
    assert 0 < far < len(path)-1 and abs(path[far][4]-peak) < .01
    assert abs(path[0][4]) < .01 and abs(path[-1][4]) < .01
    if trail:
        # В arc только цели 9…12. Последний её кадр может предшествовать
        # окончанию торможения. Первую фактическую стойку записали на №13.
        top = info['backTop']
        assert sorted(top[8]) == [0, 2, 4, 6] and not top[7] and top[10] == 13
        assert math.dist(top[2], (5300., 0., 0.)) < .05 and math.hypot(*top[3]) < .001
        assert path[-1][0] < top[0] and top[0] == info['goals']['13'][0]
        for j, (y, z) in enumerate(((0, 0), (260, -260), (0, -520), (260, -260), (0, 0)), 9):
            assert math.dist(info['goals'][str(j)][1], (5300., y, z)) < .05
        if case.startswith('trailblock'):
            assert info['finish'][10] == 14
    assert math.dist(path[far][2:4], target) < .1
    motion = info.get('blockMotion')
    if not trail or motion:
        start = (-167. if case == 'blockshift' else -155., 105.)
        for q in ((path[0],) if trail else (path[0], path[-1])):
            assert math.dist(q[2:4], start) < .05 and sorted(q[8]) == [0, 2, 4, 6] and not q[7]
    if motion:
        assert motion == ('Step' if case == 'blockthreshold' else 'TurnOver')
        # Угол корпуса восстанавливаем по его оси, а не по радиусу дуги.
        # Под блоком после двух переворотов +Z снова смотрит вверх.
        stations = [0, far, len(path)-1]
        if two:
            side = (105., -height*.5)
            for i, j in ((0, far), (far, len(path)-1)):
                mid = min(range(i, j+1), key=lambda k: math.dist(path[k][2:4], side))
                assert math.dist(path[mid][2:4], side) < .5
                stations.append(mid)
            assert sorted(path[far][8]) == [1, 3, 5, 7]
        stations.sort()
        expected = 90 if motion == 'Step' else 180
        turns = []
        for i, j in zip(stations, stations[1:]):
            delta = [math.remainder(b[5]-a[5], 360.) for a, b in zip(path[i:j], path[i+1:j+1])]
            assert delta and max(map(abs, delta)) < 90.
            turns.append(math.fsum(delta))
            assert abs(turns[-1]-(expected if i < far else -expected)) < .05, turns
        assert abs(math.fsum(turns)) < .05 and abs(path[0][5]) < .05
        result = dict(turnDegrees=turns, gameSeconds=path[-1][0]-path[0][0],
                      grips=[path[i][8] for i in stations])
        if 'edgeDrive' in info:
            result['drive'] = [drive(path, info['edgeDrive'], i, j, 1 if i < far else -1)
                               for i, j in zip(stations, stations[1:])]
            if 'edgeWrists' in info:
                wrists = dict(info['edgeWrists'])
                assert [k for k, _ in info['edgeWrists']] == [i for i, q in enumerate(path) if len(q[8]) == 2]
                for turn in result['drive'][:len(stations)//2]:
                    pair = withdrawal(path, info['edgeDrive'], wrists, turn)
                    turn['withdrawal'] = pair
                    assert turn['reboundCm'] < .001 and turn['minForwardTo90'] > .5*turn['liftForward']
                    assert turn['minSpinTo90'] > .5*turn['liftOmega']
                    assert max(max(p['reverseCm'], p['reextendCm']) for p in pair) < .01, pair
            if 'edgeTwo' in info:
                if 'edgeImpulseResidual' in info:
                    linear, angular = info['edgeImpulseResidual']
                    assert 0. <= linear < .01 and 0. <= angular < .01
                    result['impulseError'] = dict(linearNs=linear, angularNms=angular)
                checks = info['edgeTwo']
                assert [v[0] for v in checks] == [i for i, q in enumerate(path) if len(q[8]) == 2]
                assert all(len(v[4]) == 2 and min(v[4]) > 0. and v[3] > 0. for v in checks)
                assert all(0. <= v[1] < .01 and 0. <= v[2] < .01 for v in checks)
                result['sixClaws'] = dict(frames=len(checks), momentErrorNm=max(v[1] for v in checks),
                                          tipErrorNm=max(v[2] for v in checks), peakN=max(v[3] for v in checks))
            poses = [(65., 58.), (58., 65.)]
            if two:
                poses[1:1] = [(58., -height-65.), (65., -height-58.)]
            for i, q, pose in zip(stations[:-1], result['drive'], poses, strict=True):
                if q['sequence'] == [4, 2, 4]:
                    assert i < far and 'sixClaws' in result and q['lineErrorCm'] < .1, q
                    assert q['twoSeconds'] > 0. and 50. <= q['reachFrom'] <= q['reachAngle'] < q['gripAngle']
                    assert 145. < q['gripAngle'] < 175. and q['gripOmega'] > 0., q
                    assert q['brakeWork'] < 0. and q['spinBrake'] < 0. and q['peakDamperN'] > 0., q
                    assert q['tension'] == 0. and q['approachReverseCm'] < .001
                else:
                    # Старая схема на спуске допустима только в старых записях.
                    assert i >= far or 'edgeTwo' not in info
                    q['pose90ErrorCm'] = math.dist(q['pose90'], pose)
                    assert q['pose90ErrorCm'] < .5 and q['overlap'] > 0. and q['hookPull'] > 0., q
                assert not q['heldDuringSpin'], q
                assert len(q['rear']) == len(q['hooks']) == len(q['pivot']) == 2
                assert 0. < q['liftAngle'] < 90.
                assert q['peakForward'] > q['entrySpeed'], q
                assert min(q['minOmega'], q['rollFloor'], q['liftForward'], q['liftOmega'],
                           q['minTravel'], q['pivotTorque']) > 0., q
                assert q['spinExit'] < max(q['omega']) and abs(q['lastOmega']) < .001
                assert min(q['sampledImpulse'], q['propulsiveImpulse'], q['rearWork']) > 0., q
                # При спуске под блок приёмная пара тормозит перемещение,
                # а момент против вращения может дать поворотная пара.
                assert min(q['brakeWork'], q['spinBrake']) < 0., q
                assert min(q['spinBrake'], q['pivotBrake']) < 0., q
            if not two:
                down, up = result['drive']
                if case != 'blockyaw':
                    assert [down[k] for k in ('rear','pivot','hooks')] == [[0,2],[4,6],[5,7]]
                assert all(q['brakeWork'] < 0. and q['spinBrake'] < 0. for q in (down, up))
                if case == 'blockhook':
                    x,y,z = info['hookObstacle']
                    moved = min(math.dist(tip[1:], (z+105.,y)) for tip in down['hookPoints'])
                    assert abs(x-155.) < .01 and 4.9 < moved < 16.1
                    result['gripShift'] = moved
            if trail:
                last = next(q[7] for q in reversed(info['rows']) if q[10] == 8 and q[7])
                first = next(q[7] for q in path if q[7])
                assert not set(last).intersection(first), (last, first)
                result['entrySwings'] = [last, first]
                result['joins'] = joins(path, info['edgeDrive'])
                for q, v in zip(result['joins'], ((10., 0., 0.), (0., 0., -12.), (0., 0., 8.))):
                    assert math.dist(q['entry'], v) < .001 and q['minSpeed'] > 0.
                    # Даже если шар не пересёк исходную точку, после разгона
                    # он мог откатиться на части дистанции до следующей опоры.
                    assert not q['heldFrames'] and max(q['maxRetreatCm'], q['reverseCm'],
                                                       q['approachReverseCm']) < .001, q
                    assert min(q['minApproach'], q['minForward']) >= -.00001, q
                if 'sectionView' in info:
                    result['limbs'] = driven_limbs(path, info['edgeDrive'], info['sectionView'],
                                                   result['drive'], height, dict(info.get('edgeWrists', [])))
        return result
    # Старые записи arcFaceK: корпус следовал радиусу на каждой четверти.
    assert sorted(path[far][8]) == [0, 2, 4, 6]
    wall = [q for q in path if -height+.1 < q[3] < -.1]
    assert len(wall) == info['wallFrames'] and wall
    error = radius = omega = 0.
    turns = []
    for x, y, sign in ((0, far, 1), (far, len(path)-1, -1)):
        leg = path[x:y+1]
        for a, b in zip(leg, leg[1:]):
            assert sign*(b[4]-a[4]) >= -.001 and sign*(a[3]-b[3]) >= -.01, (case, a, b)
            assert b[1] >= a[1]-.000001
        for world, elapsed, u, v, plan, angle, r, free, held, w in leg:
            assert all(map(math.isfinite, (world, elapsed, u, v, plan, angle, r, w)))
            assert len(held) >= 3 and len(set(free+held)) == len(free)+len(held)
            assert set(free+held).issubset(range(8))
            if -height+.1 < v < -.1:
                assert abs(angle-90.) < .01 and abs(w) < .0001 and abs(u-105.) < .05
            # Кратчайшее направление от блока до центра, независимо от планировщика.
            cx, cz = max(0., u), v-min(0., max(-height, v))
            measured = math.degrees(math.atan2(cx, cz))
            assert abs(plan-measured) < .000001 and abs(r-math.hypot(cx, cz)) < .000001
            error = max(error, abs(math.remainder(angle-measured, 360.)))
            radius = max(radius, abs(r-105.))
            omega = max(omega, abs(w))
        bases = range(0, peak, 90)
        turns.extend(quarter(leg, base, sign) for base in (bases if sign > 0 else reversed(bases)))
    assert error < .05 and radius < .05
    result = dict(angles=turns, wallFrames=len(wall), angleErrDeg=error, radiusErrCm=radius,
                  wallAngleErrDeg=max(abs(q[5]-90.) for q in wall), wallOmega=max(abs(q[9]) for q in wall),
                  omegaMax=omega, seconds=path[-1][1]-path[0][1], gameSeconds=path[-1][0]-path[0][0],
                  minHolds=min(len(q[8]) for q in path), maxHolds=max(len(q[8]) for q in path))
    if case in ('trailblock', 'blocktwoview'):
        result['limbs'] = check_limbs(path, info['sectionView'], height, far)
    return result


if __name__ == '__main__':
    for file in map(Path, sys.argv[1:]):
        data = json.loads(file.read_bytes())
        log = file.parent.parent / (file.stem+'.verbose')
        stats = review(data, log.read_text('utf8', errors='replace') if log.is_file() else None)
        assert stats, 'Ожидалась запись блока'
        if data.get('series'):
            stats['ticks'] = timeline(data, (file.parent/data['series']).read_text('utf8'))
        print(json.dumps(dict(file=file.name, **stats), ensure_ascii=False))
