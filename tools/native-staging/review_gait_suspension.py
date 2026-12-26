"""Независимая сверка записи перехвата на стенде 13. Unreal не требуется."""
import json
import math
from pathlib import Path
import sys


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return y*w-z*v, z*u-x*w, x*v-y*u


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def axes(rotator):
    """Мировые оси корпуса из опубликованных Roll, Pitch, Yaw в градусах."""
    roll, pitch, yaw = map(math.radians, rotator)
    sr, sp, sy = map(math.sin, (roll, pitch, yaw))
    cr, cp, cy = map(math.cos, (roll, pitch, yaw))
    forward = cp*cy, cp*sy, sp
    side = sr*sp*cy-cr*sy, sr*sp*sy+cr*cy, -sr*cp
    return forward, side, cross(forward, side)


def coast(axis, omega, dt):
    """Положение оси корпуса при свободном вращении однородного шара."""
    speed = math.hypot(*omega)
    if not speed:
        return axis
    n = tuple(w/speed for w in omega)
    c, s = math.cos(speed*dt), math.sin(speed*dt)
    along = (1.-c)*dot(n, axis)
    return tuple(c*x+s*y+along*z for x, y, z in zip(axis, cross(n, axis), n))


def review(record, rate=3500.):
    """Проверить движение от K до возврата поля или достижения равновесия."""
    assert math.isfinite(rate) and rate > 0.
    data = record.get('plate', record)
    rows = data['rows'][data['cut']+1:]
    first = rows[0]
    assert not data['rows'][data['cut']][6]
    assert first[6] and first[8] == 0. and first[7] == 'Swing'
    # В начале сохранены точки лап относительно центра в мировых осях, см.
    basis = axes(first[12])
    sockets = [tuple(dot(axis, chain[0])*.01 for axis in basis) for chain in data['roots']]
    assert len(sockets) == 8
    removed = set(data.get('removed', ()))
    assert removed <= set(first[5])
    fixed = {}
    slip = 0.
    for row in rows:
        assert len(row[10]) == 8
        assert all(str(i) in row[11] or math.hypot(*force) < 1.e-6
                   for i, force in enumerate(row[10]))
        # В кадр касания кисть уже стоит, но кончики без нагрузки ещё
        # не опубликованы. Сравниваем с первой нагрузкой, а не с соседом.
        for slot, tips in row[11].items():
            assert int(slot) in row[5] and len(tips) == 3
            reference = fixed.setdefault(slot, tips)
            slip = max(slip, *(math.dist(x, y) for x, y in zip(reference, tips)))
    assert slip < .01
    count = 0
    turn = 0.
    travel = 0.
    peak_rate = 0.
    for a, b in zip(rows, rows[1:]):
        if not b[6]:
            break
        dt = b[1]-a[1]
        assert dt >= 0. and b[8] == 0. and not b[9]
        live = set(a[5])-removed
        assert live <= set(b[5])
        for i, (old, new) in enumerate(zip(a[10], b[10])):
            if i not in live:
                # Включая кадр касания и потерю фактически сорванной опоры.
                assert math.hypot(*new) < 1.e-6
                continue
            change = math.dist(old, new)
            assert change <= rate*dt + .0001, (count, i, change, dt)
            if dt:
                peak_rate = max(peak_rate, change/dt)
        if not dt:
            assert a[2:5] == b[2:5]
            continue
        frame = axes(a[12])
        arms = {i: tuple(dot(col, sockets[i]) for col in zip(*frame)) for i in live}
        force = [sum(a[10][i][j] for i in live) for j in range(3)]
        force[2] -= 4900.
        acceleration = [f/5. for f in force]  # Н → см/с² для 500 кг
        torques = [cross(arms[i], a[10][i]) for i in live]
        alpha = [sum(m[j] for m in torques)/50. for j in range(3)]
        if not count:
            initial = dict(acceleration=acceleration, angularAcceleration=alpha)
            assert acceleration[2] < 0.
        # Между двумя кадрами возможны внутренние шаги. Проверяем границы
        # интегралов при |dF/dt| ≤ rate, не предполагая профиль контроллера.
        jerk = len(live)*rate/5.
        speed = [v+g*dt for v, g in zip(a[3], acceleration)]
        center = [x+v*dt+g*dt*dt/2 for x, v, g in zip(a[2], a[3], acceleration)]
        assert math.dist(b[3], speed) <= jerk*dt**2/2 + 1.e-5, (count, b[3], speed)
        assert math.dist(b[2], center) <= jerk*dt**3/6 + 1.e-5, (count, b[2], center)
        # У гнезда меняется и плечо: |d(r×F)/dt| ≤ |r|·(rate + |ω|·|F|).
        peak = {i: math.hypot(*a[10][i])+rate*dt for i in live}
        max_alpha = sum(math.hypot(*arms[i])*peak[i] for i in live)/50.
        omega = math.hypot(*a[4])+max_alpha*dt
        angular_jerk = sum(math.hypot(*arms[i])*(rate+omega*peak[i]) for i in live)/50.
        spin = [w+g*dt for w, g in zip(a[4], alpha)]
        assert math.dist(b[4], spin) <= angular_jerk*dt**2/2 + 1.e-5, (count, b[4], spin)
        # При единственном захвате ось меняется. Для каждой оси тела
        # отклонение от вращения по инерции не больше ∫|ω(t)−ω(0)|dt.
        # Без захватов остаётся только погрешность публикации углов UE.
        end = axes(b[12])
        for x, y in zip(frame, end):
            assert math.dist(coast(x, a[4], dt), y) <= max_alpha*dt**2/2 + 2.e-6, count
        cosine = (sum(dot(x, y) for x, y in zip(frame, end))-1.)/2
        skew = [cross(x, y) for x, y in zip(frame, end)]
        sine = math.hypot(*(sum(axis) for axis in zip(*skew)))/2
        travel += math.atan2(sine, cosine)
        if not removed:
            # На симметричной плите поворот вокруг Y измеряем по оси корпуса.
            u, v = frame[0], end[0]
            angle = math.atan2(cross(u, v)[1], dot(u, v))
            predicted = a[4][1]*dt+alpha[1]*dt**2/2
            assert abs(angle-predicted) <= angular_jerk*dt**3/6 + 2.e-6, (count, angle, predicted)
            turn += angle
        count += 1
    assert count and travel > .001 and (removed or abs(turn) > .001)
    residual = None
    last = rows[-1]
    if last[6] and last[5] and data.get('settled') is not None:
        # Итоговый момент в Н·м независимо от телеметрии интегратора.
        frame = axes(last[12])
        arms = [tuple(dot(col, r) for col in zip(*frame)) for r in sockets]
        terms = [cross(r, f) for r, f in zip(arms, last[10])]
        residual = math.hypot(*(sum(axis) for axis in zip(*terms)))
        assert residual < .002  # поворот выгружается из UE с точностью float
        assert math.dist(list(map(sum, zip(*last[10]))), (0., 0., 4900.)) < .0001
        assert math.hypot(*last[3]) < .001 and math.hypot(*last[4]) < 1.e-6
    return dict(intervals=count, turnDegrees=None if removed else math.degrees(turn), travelDegrees=math.degrees(travel),
                peakRate=peak_rate, tipDrift=slip, residualTorque=residual, **initial)


if __name__ == '__main__':
    for name in sys.argv[1:]:
        print(name, review(json.loads(Path(name).read_bytes())))
