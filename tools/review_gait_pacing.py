"""Сравнение соседних игровых кадров T из check_gait_wishes.py с collect_pacing=True."""
import json
from itertools import groupby
from math import dist
from pathlib import Path
import statistics
import sys


def distribution(values):
    ordered = sorted(values)
    changes = sorted(abs(b-a) for a, b in zip(values, values[1:]))
    return dict(min=ordered[0], median=statistics.median(values), max=ordered[-1],
                p95=ordered[int(.95*(len(ordered)-1))],
                meanChange=statistics.mean(changes), p95Change=changes[int(.95*(len(changes)-1))])


def segment(rows, wish, start, end):
    # X отсчитывается от старта. Номер желания отсеивает обратный ход к потолку
    # через тот же диапазон X. Скорость в мире считаем по игровому времени,
    # а не по длительности фактически исполненных интервалов движения.
    frames = [(a, b) for a, b in zip(rows, rows[1:]) if a[2] == wish and start <= a[3][0] < end]
    assert len(frames) > 1 and all(a[1] is b[0] for a, b in zip(frames, frames[1:]))
    assert frames[-1][1][3][0] >= end
    dt = [b[0]-a[0] for a, b in frames]
    hold = [dist(a[3], b[3]) < 1.e-6 for a, b in frames]
    still = [len(list(group)) for locked, group in groupby(hold) if locked]
    contacts = [(b[4][0], (b[1]-a[1])/t, b[3][0]) for (a, b), t in zip(frames, dt) if a[5] and not b[5]]
    moving = [dist(a[9][i], b[9][i]) for a, b in frames for i in set(a[5]).intersection(b[5])]
    locked = [dist(a[9][i], b[9][i]) for a, b in frames for i in set(a[6]).intersection(b[6])]
    # На прямой ориентация камеры постоянна. Изменение расстояния до неё
    # по X показывает, насколько корпус дёргается относительно сопровождения.
    relative = [abs((b[3][0]-b[7][0]) - (a[3][0]-a[7][0])) for a, b in frames]
    assert min(dt) > 0 and contacts and moving and locked

    def observed(index):
        # На ступенях меняются высота корпуса и ракурс камеры. Сохранить
        # также норму изменения вектора скорости, чтобы учесть все три оси.
        velocity = [tuple((y-x)/t for x, y in zip(a[index], b[index])) for (a, b), t in zip(frames, dt)]
        result = distribution([v[0] for v in velocity])
        result['meanVectorChange'] = statistics.mean(dist(a, b) for a, b in zip(velocity, velocity[1:]))
        return result

    slowest = min(contacts, key=lambda hit: hit[0])
    return dict(frames=len(frames), seconds=sum(dt), still=sum(hold), longestStill=max(still, default=0),
                unchangedFlight=sum(d < 1.e-6 for d in moving), flightSamples=len(moving),
                maxLoadedMountCm=max(locked), minLandingSpeedX=slowest[0], slowestLandingCm=slowest[2],
                landings=len(contacts), slowLandings=sum(v < 5. for v, _, _ in contacts),
                # Даже при ровной физической скорости возможна задержка перед
                # касанием. Сравнить исполненную часть кадра с игровым временем.
                minLandingRate=min(rate for _, rate, _ in contacts),
                shortLandings=sum(rate < .8 for _, rate, _ in contacts),
                relativeXOverCm=sum(d > 1. for d in relative), maxRelativeXCm=max(relative),
                bodyX=observed(3), cameraX=observed(7),
                physicalX=distribution([b[4][0] for a, b in frames]),
                simulatedRate=distribution([(b[1]-a[1])/t for (a, b), t in zip(frames, dt)]),
                wallMs=distribution([(b[10]-a[10])*1000. for a, b in frames]))


def review(path):
    data = json.loads(Path(path).read_bytes())
    assert data['passed'] and not data['finalPIE'] and data['maxSlip'] < .01
    rows = data['pacing']
    assert len(rows) == data['frames'] and all(len(r[9]) == 8 for r in rows)
    assert all(a[0] < b[0] and a[1] <= b[1] and a[10] < b[10] for a, b in zip(rows, rows[1:]))
    assert [r[1] for r in data['points'][:4]] == [0, 1, 2, 3]
    # Отдельно проверить разгон, торможение и переход на потолок. Время
    # подготовки, когда скорость ещё нулевая, не считаем задержкой движения.
    stalls = [a[3][0] for a, b in zip(rows, rows[1:]) if a[1] == b[1] and
              (a[5] or any(abs(v) > .001 for v in a[4]))]
    # Отказ публикации на старте подъёма может вызвать восстановление
    # из покоя. Оно не попадает в stalls даже при повторном поиске пути.
    recovery = [r[3][0] for r in rows if r[2] < 0]
    # Первый исполненный интервал третьего желания. Отбираем по часам
    # интегратора, а не по Z: потерянный при публикации сдвиг должен дать 0.
    lift = next((dict(dt=b[0]-a[0], integrated=b[1]-a[1], dzCm=b[3][2]-a[3][2],
                      heldBefore=a[6], heldAfter=b[6])
                 for a, b in zip(rows, rows[1:]) if a[2] == b[2] == 2 and b[1] > a[1]), None)
    return dict(line=segment(rows, 0, 100., 1900.), stairs=segment(rows, 1, 2000., 2830.),
                stalledFrames=len(stalls), firstStallsCm=stalls[:10],
                recoveryFrames=len(recovery), firstRecoveryCm=next(iter(recovery), None), firstLift=lift)


if __name__ == '__main__':
    for name in sys.argv[1:]:
        print(name, json.dumps(review(name), indent=2))
