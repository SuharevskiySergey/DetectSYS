"""Сравнение записей bare/course из check_linked_gait.py на первых 206 м T."""
import json
import math
from pathlib import Path
import sys


# Индекс следующего желания на выходе с каждого из 13 участков.
EXITS = (1, 2, 5, 6, 8, 13, 16, 21, 22, 23, 24, 25, 26)


def review(data, reference=None):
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
    error = lag = lead = 0.
    lag_goal = 0
    previous = None
    for row in rows:
        world, elapsed, position, speed, system, coupled, field, flying, planted, _, index = row
        assert all(map(math.isfinite, (world, elapsed, *position, *speed, *system, field)))
        assert coupled and 0. <= field <= data['fieldPeak']
        slots = flying + planted
        assert len(set(slots)) == len(slots) and set(slots).issubset(range(8)), row
        offset = (world-rows[0][0])-(elapsed-rows[0][1])
        if offset > lag:
            lag, lag_goal = offset, index
        lead = max(lead, -offset)
        if previous is not None:
            assert world > previous[0] and elapsed >= previous[1]-1.e-8
            if flying and flying != previous[7]:
                beats += 1
                transfers += len(set(flying).difference(previous[7]))
        if previous is None or index != previous[10]:
            assert index == len(marks) and not flying and len(planted) >= 3, row
            assert data['goals'][str(index)] == [world, position]
            expected = 20. if index == 1 or index >= 22 else 0.
            assert math.dist(speed, (expected, 0., 0.)) < .001, row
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

    return dict(case=data['case'], fps=8, maxMarkerDeltaCm=error if reference is not None else None,
                maxSampledLag=lag, lagGoalIndex=lag_goal, maxSampledLead=lead, finishLag=offset,
                total=between(0, 26), parts=[between(a, b) for a, b in zip((0, *EXITS), EXITS)])


if __name__ == '__main__':
    if not sys.argv[1:]:
        raise SystemExit('Укажите отчёт-эталон и сравниваемые записи bare/course при 8 Гц.')
    reference = None
    for path in map(Path, sys.argv[1:]):
        data = json.loads(path.read_bytes())
        print(json.dumps(dict(report=path.name, **review(data, reference)), ensure_ascii=False))
        if reference is None:
            reference = data['goals']
