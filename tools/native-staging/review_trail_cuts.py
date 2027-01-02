"""Разбор контрольных участков T из check_linked_gait.py без подключения к UE."""
import json
import math
import re
import sys
from bisect import bisect_right
from pathlib import Path


def after_landing(data, play):
    """Отличить пересчёт из устойчивой стойки от отказа на трёх опорах."""
    def standing(entry):
        row, spin, _, _, hands = entry
        return (row[10] == 7 and not row[6] and not row[7] and row[8] == [0, 2, 4, 6] and
                math.hypot(*row[3]) < 1.e-7 and math.hypot(*spin) < 1.e-9 and
                all(math.hypot(*v) < 1.e-7 for v in hands))

    samples = [q for q in data['cuts'] if q[0][0] > data['caught'][0]]
    start = next(i for i, q in enumerate(samples) if standing(q))
    end = next(i for i in range(start+1, len(samples)) if not standing(samples[i]))
    held = [q[0] for q in samples[start:end]]
    first, moving = held[0], samples[end][0]
    assert all(r[2] == first[2] for r in held)
    assert all(a[1] < b[1] for a, b in zip(held, held[1:]+[moving]))
    assert moving[10] == 7 and moving[9] == 'Walk' and math.hypot(*moving[3]) > .001
    result = dict(restCm=first[2], world=moving[0]-first[0], integrated=moving[1]-first[1],
                  samples=len(held), replanned=False)
    if 'Dynamics stretch refusal' in play:
        # Допустим только один отказ прогноза ПОСЛЕ посадки и торможения.
        # Сверяем кадр с журналом и с неподвижной позой всех девяти тел.
        before, refusal = play.split('Dynamics stretch refusal')
        assert before.count('Lower bank regained:') == 1 and 'Recovery: replanning' not in before
        assert 'Wish 8 retry' not in play and play.count('Recovery: replanning') == 1
        brake, resume = refusal.split('Recovery: replanning')
        assert 'on 4 grips' in resume.splitlines()[0] and 'Wish 8/27 reached' in resume
        tick = float(re.search(r'Gait frame ([\d.]+) surface', brake)[1])
        handback = float(re.search(r'Gait frame ([\d.]+) surface', resume)[1])
        assert first[0] < tick < handback < moving[0]
        assert any(abs(r[0]-tick) < 1.e-5 and r[9] == 'Brake' for r in held)
        assert any(abs(r[0]-handback) < 1.e-5 and r[9] == 'Walk' for r in held)
        result.update(replanned=True, rejection=refusal.splitlines()[0].strip(), brakeSeconds=handback-tick)
    return result


def tile_heading(data, play):
    """Поворот засчитывается только при движении, измеренном на тех же четырёх захватах."""
    enabled, tile, off, back, last = (data[k] for k in ('enabled', 'tile', 'off', 'back', 'finish'))
    assert enabled[0] < tile[0] <= off[0] < back[0] < last[0]
    assert off[7:9] == [[2], [0, 4, 6]] and off[6] > 0. and not back[6]
    assert back[1]-off[1] >= .19 and off[10] == back[10] == 7
    samples = data['heading']
    assert samples[0][0] == tile and samples[-1][0] == last
    assert all(a[0][0] < b[0][0] and a[0][1] <= b[0][1]+1.e-8 for a, b in zip(samples, samples[1:]))
    assert any(r == off for r, *_ in samples) and any(r == back for r, *_ in samples)
    assert all(not r[6] for r, *_ in samples if off[0] < r[0] <= back[0])
    reset = data['case'] in ('trailreset', 'trailsecond')
    assert reset == ('reset' in data)
    if reset:
        assert data['reset'][1]-back[1] >= .3 and data['reset'][0] < last[0]
        assert all(not r[6] for r, *_ in samples if r[0] > data['reset'][0])
    methods = [r[9] for r, *_ in samples]
    assert methods.index('Damp') < methods.index('Regroup')
    assert play.count('Lower bank regained:') == play.count('Recovery: regrouped 4 grips') == 1
    assert 'Wish 8 retry' not in play and 'Stand 11 stopped' not in play
    assert play.index('Recovery: replanning') < play.index('Wish 8/27 reached') < play.index('Wish 9 to ')
    assert abs(samples[-1][1]) < .01146 and math.hypot(*samples[-1][2]) < .0001
    result = dict(offCm=off[2][0], backAfter=back[1]-off[1], yawDeg=samples[-1][1])
    if data['case'] == 'trailsecond':
        match = re.search(r'Recovery: sharing load ([\d.]+) N over ([\d.]+) s', play)
        assert match and 2500. < data['pace'][2][0] < 2750.
        shift, period = map(float, match.groups())
        assert 0. < shift <= period*3500.01
        shared = [q for q in data['cuts'] if q[0][9] == 'Regroup']
        assert shared and all(q[0][8] == [0, 2, 4, 6] and not q[0][7] for q in shared)
        loads = [v[2] for v in shared[-1][2][::2]]
        assert max(loads)-min(loads) < 1.
        assert all(len(r[7]) <= 1 for r, *_ in samples if r[1] > shared[-1][0][1])
        result.update(shiftN=shift, shareSeconds=period, afterN=loads)
    if 'Stance' in methods:
        turn = samples[methods.index('Stance'):]
        initial = turn[0][1]
        assert abs(initial) > .01146 and play.count('Ground align ') == 1
        assert abs(float(re.search(r'Ground align ([\d.]+) deg', play)[1])-abs(initial)) < 1.e-4
        assert all(r[7:9] == [[], [0, 2, 4, 6]] and math.dist(r[2], last[2]) < .001
                   and math.hypot(*r[3]) < .001 for r, *_ in turn)
        assert all(abs(b[1]) <= abs(a[1])+1.e-6 for a, b in zip(turn, turn[1:]))
        shift = max(math.dist(p, q) for _, _, _, hands in turn
                    for p, q in zip(hands, turn[0][3], strict=True))
        peak = max(-math.copysign(1., initial)*omega[2] for _, _, omega, _ in turn)
        assert shift < .001 and peak > 0. and any(0. < abs(q[1]) < abs(initial) for q in turn)
        result.update(initialDeg=initial, peakRadS=peak, wristCm=shift, turnFrames=len(turn))
    else:
        assert reset and 'Ground align ' not in play and 'Ground stride wish 8 ' in play
    return result


def moving_tile(data, play):
    """На T утеряна именно нагруженная тройка. Сравнить обе стороны передачи."""
    forced = data['case'] == 'trailfree'
    load, free, hold = (data[k] for k in ('loaded', 'lost', 'caught'))
    slot = data['brokenSlot']
    others = [i for i in (0, 2, 4, 6) if i != slot]
    assert load[0] < free[0] < hold[0] < data['finish'][0]
    assert len(others) == 3 and load[8] == hold[8] == [0, 2, 4, 6] and free[8] == others
    assert load[2][0] > 4480.5 and load[3][0] > .01 and not load[7]
    assert all(len(data[k]) == 3 for k in ('upperTips', 'lowerTips'))
    for tips, height in (('upperTips', -105.), ('lowerTips', -115.)):
        assert all(4300. < x < 4420. and y < 0. and abs(z-height) < .01 for x, y, z in data[tips])
    records = data['bank']
    assert records[0][0] == data['ranges']['7'] and records[-1][0] == data['finish']
    assert all(row[-1] == 7 and not row[6] for row, *_ in records[:-1])
    i, j, k = [next(t for t, q in enumerate(records) if q[0] == r) for r in (load, free, hold)]
    assert j == i+1 and all(q[1] == (n > i) for n, q in enumerate(records))
    assert all(q[0][8] == others for q in records[j:k])
    assert all(q[2] == records[j][2] for q in records[j:k+1])
    assert records[j][2] == records[i][2]+int(forced)
    assert all(q[3] == records[i][3] for q in records[j:k+1])
    for a, b in zip(records, records[1:]):
        assert b[0][0] > a[0][0] and b[0][1] >= a[0][1]-1.e-8
        for u, v, impulse, mass in ((a[0][3], b[0][3], 5, 5.), (a[4], b[4], 6, 50.)):
            assert math.dist([x-y for x, y in zip(b[impulse], a[impulse])],
                             [(x-y)*mass for x, y in zip(v, u)]) < .01
    assert re.search(rf'Ground contact slot {slot} at .* under [\d.]+ N', play)
    assert 'Ground stride wish 8 from X=-2760.' in play and 'Wish 8 retry' not in play
    assert play.count('Lower bank regained:') == 1 and play.count('Live physics at ') == int(forced)
    assert play.count('Live physics: returning four grips to navigator') == int(forced)
    assert all((r[9] == 'Physics') == forced for r, *_ in records[j:k+1])
    return dict(slot=slot, speedMps=load[3][0]*.01, catchSeconds=hold[1]-load[1], world=hold[0]-load[0],
                atCm=load[2], landingCm=hold[2], work=records[i][3], physics=forced, frames=k-j)


def bank_exit(data, play, *, verbose=True):
    """Измерить срыв, фактическую нижнюю тройку и подъём за кромку."""
    records = data['exit']
    assert records[0][0] == data['ranges']['7'] and records[-1][0] == data['finish']
    assert all(b[0][0] > a[0][0] and b[0][1] >= a[0][1]-1.e-8 for a, b in zip(records, records[1:]))
    loss = next(i for i, q in enumerate(records) if q[1])
    assert loss and all(q[1] for q in records[loss:])
    before, free = records[loss-1:loss+1]
    assert before[0][7:9] == [[], [0, 2, 4, 6]] and before[0][3][0] > 0.
    assert free[0][7:9] == [[0], [2, 4, 6]] and not math.hypot(*free[2][0]) and '0' not in free[4]
    load, = re.findall(r'Ground contact slot 0 at .* under ([\d.]+) N', play)
    assert before[2][0][2] > 98. and abs(float(load)-before[2][0][2]) < .001
    landing = next(i for i in range(loss+1, len(records)) if '0' in records[i][4])
    lower = records[landing]
    assert all(q[0][8] in ([2, 4, 6], [0, 2, 4, 6]) for q in records[loss:landing+1])
    for obs, z in ((before, -105.), (lower, -115.), (records[-1], -105.)):
        tips = obs[4]['0']
        assert len(tips) == 3 and all(abs(t[2]-z) < .01 for t in tips)
        assert all((t[0] > 4420. if obs is records[-1] else 4300. < t[0] < 4420. and t[1] < 0.) for t in tips)
    rest = next(i for i in range(landing, len(records)) if math.hypot(*records[i][0][3]) < 1.e-7)
    assert records[rest][0][7:9] == [[], [0, 2, 4, 6]] and records[rest][2][0][2] > 98.
    assert all(q[4]['0'] == lower[4]['0'] for q in records[landing:rest+1])
    # Аварийный возврат уже завершён. При выходе каждую кисть переносим
    # только один раз, а шесть нагруженных кончиков 2/4 остаются на месте.
    exit_rows = records[rest:]
    lifts = [k for a, b in zip(exit_rows, exit_rows[1:]) for k in b[0][7] if k not in a[0][7]]
    assert sorted(lifts) == [0, 6]
    stroke = [r for r, *_ in exit_rows if r[7]]
    overlap = [r for r in stroke if r[7] == [0, 6]]
    assert overlap and all(r[8] == [2, 4] and r[3][0] > 0. for r in overlap)
    for k in (2, 4):
        tips = records[-1][4][str(k)]
        assert len(tips) == 3
        assert all(q[2][k][2] > 0. and q[4][str(k)] == tips and
                   math.dist(q[3][k], records[-1][3][k]) < .001 for q in exit_rows)
    assert play.count('Lower bank regained:') == 1 and play.count('Ground stride wish 8 from ') == 2
    assert 'Wish 8 retry' not in play and 'Wish 9 to ' in play
    after = play.split('Lower bank regained:')[1].split('Wish 8/27 reached')[0]
    assert 'Motion sweep' not in after and 'Bound rejected' not in after
    lips = re.findall(r'Ground lip 0 at .* travel ([\d.]+) cm rise ([\d.]+) cm', after)
    travel = 4420.-max(t[0] for t in lower[4]['0'])
    # В основном редакторе журнал не включает Verbose. Там вылет измеряем
    # по нагруженным кончикам, в изолированном прогоне сверяем ещё и с лучом.
    assert (not verbose or lips) and 0. < travel < 120.
    assert all(abs(float(x)-travel) < .01 and abs(float(z)-10.) < .01 for x, z in lips)
    times = [b[0][0]-a[0][0] for a, b in zip(records, records[1:])]
    if data['case'] == 'trailedge':
        assert max(times) > 1.9*min(times)
    return dict(loadN=before[2][0][2], travelCm=travel, restCm=records[rest][0][2],
                swingFrames=len(stroke), overlapFrames=len(overlap), lifts=lifts,
                minDt=min(times), maxDt=max(times))


def review(data, play):
    case = data['case']
    assert data['passed'] and not data['finalPIE'] and not data.get('error')
    assert not data['repeats'] and not data['stalled'] and not data['worstDelay']
    assert data['rate'] <= 3500.01 and data['slip'] < .01
    if case == 'liveblock':
        assert play.count('Live physics constraint at ') == play.count('Нет допустимого физического подшага') == 1
        assert play.count('Live physics at ') == 1
        assert play.count('Stand 5 stopped') == 1 and 'Stand 5 finished' not in play
        assert data['observed'] >= 1. and data['failedSerial'] > 0
        at = data['blocked']
        assert len(at[8]) == 3 and math.hypot(*at[3]) > .01
        held = [r for r in data['rows'] if r[0] >= data['failedAt']]
        assert len(held) > 1 and at[0] < held[0][0] == data['failedAt']
        assert held[-1][0]-held[0][0] == data['observed']
        assert all(r[1:5] == at[1:5] and r[8] == at[8] for r in held)
        return dict(held=len(held), observed=data['observed'], velocity=at[3], grips=at[8])

    assert data['coupled'] == data['frames'] and not data['quartet']['reserveReaction']
    assert all(key not in play for key in ('Live physics constraint at ', 'Frame split refused',
               'Drive commit refused', 'Stand 11 stopped', 'Surface commit refused'))
    assert set(data['ranges']) == set(map(str, range(9)))
    marks = [data['ranges'][str(i)] for i in range(9)]
    assert [r[10] for r in marks] == list(range(9))
    assert all(a[0] < b[0] and a[1] < b[1] for a, b in zip(marks, marks[1:]))
    assert marks[3][0] < data['gateAt'] < marks[4][0]
    last = data['finish']
    assert marks[-1] == last and abs(marks[1][2][0]-2000.) < .1
    assert abs(marks[1][3][0]-20.) < .05
    assert last[10] == 8 and math.dist(last[2], (4600., 0., 0.)) < .1
    assert not last[7] and last[8] == [0, 2, 4, 6] and math.hypot(*last[3]) < .001
    assert re.findall(r'Wish (\d+)/27 reached', play) == list('12345678')
    result = dict(world=last[0]-data['ranges']['0'][0], integrated=last[1]-data['ranges']['0'][1],
                  windows=[], regrips=play.count('Lower bank regained:'))
    sample_times = [r[0] for r in data['rows']]
    assert all(t < u for t, u in zip(sample_times, sample_times[1:]))
    for start, end in ((2290., 2385.), (4210., 4280.), (4510., 4565.)):
        window = [item for item in data['cuts'] if start < item[0][2][0] < end]
        assert len(window) >= 2 and window[0][0][2][0] < (start+end)/2. < window[-1][0][2][0]
        times = {q[0][0] for q in window}
        assert all(r[0] in times for r in data['rows'] if start < r[2][0] < end)
        intervals = []
        visits = 1
        peak = 0.
        for entry, following in zip(window, window[1:]):
            a, b = entry[0], following[0]
            dt = b[1]-a[1]
            assert dt >= 0. and b[0] > a[0]
            delta = max(math.dist(f, g) for f, g in zip(entry[2], following[2], strict=True))
            assert delta <= 3500.01*dt+1.e-5
            # После провала плитки шар может выйти за границу 45,10 м
            # и войти снова. Время вне окна не является длинным кадром.
            i = bisect_right(sample_times, a[0])
            if i < len(sample_times) and sample_times[i] < b[0]:
                assert not start < data['rows'][i][2][0] < end
                visits += 1
                continue
            intervals.append(b[0]-a[0])
            if dt > 0.:
                peak = max(peak, delta/dt)
        for row, spin, forces, limits, velocities in window:
            assert len(forces) == len(limits) == len(velocities) == 8
            assert all(math.hypot(*f) <= cap+.001 for f, cap in zip(forces, limits))
            assert row[5] and set(row[8]) <= {0, 2, 4, 6}
        if case in ('trailcuts', 'trailslow', 'trailpace') or case == 'trailctrl' and start != 4210.:
            assert max(intervals) > min(intervals)*3.
        result['windows'].append(dict(fromCm=start, toCm=end, frames=len(window), visits=visits,
                                      minDt=min(intervals), maxDt=max(intervals), peak=peak))
    if case in ('trailloss', 'traillean', 'trailhand'):
        at, omega = data['cut']
        landed = data['caught']
        if 'pace' in data:
            assert 2500. < data['pace'][2][0] < 2750. and 'Ground stride wish ' not in play
        assert at[7:9] == [[2], [0, 4, 6]] and at[6] > 0. and math.hypot(*at[3]) < .001
        limit = -.01155 if case == 'traillean' else -.01095
        assert max(omega[:2]) < limit and not landed[6] and landed[8] == [0, 2, 4, 6]
        assert data['enabled'][0] < at[0] < landed[0] < last[0]
        assert at[10] == landed[10] == 7
        assert result['regrips'] == 1 and 'Live physics at ' not in play
        assert any(r == at and spin == omega for r, spin, *_ in data['cuts'])
        after = [r for r, *_ in data['cuts'] if r[0] > at[0]]
        assert all(not r[6] for r in after)
        assert landed == next(r for r in after if 2 in r[8])
        assert case != 'trailhand' or data['handover']
        result.update(rest=after_landing(data, play), cutCm=at[2][0], omega=omega, catchSeconds=landed[1]-at[1],
                      dropCm=at[2][2]-min(r[2][2] for r in after))
    elif case in ('trailyaw', 'trailback', 'trailreset', 'trailsecond'):
        result['heading'] = tile_heading(data, play)
    else:
        assert not data['fieldPeak'] and 'Dynamics stretch refusal' not in play
        if case in ('trailgrip', 'trailfree'):
            result['tile'] = moving_tile(data, play)
        if case in ('trailplain', 'trailclock', 'trailedge'):
            result['exit'] = bank_exit(data, play)
        if case in ('trailslow', 'trailpace', 'trailauto'):
            start, end = (1600., 1990.) if case == 'trailslow' else (3960., 4120.)
            assert start < data['pace'][2][0] < end
    result['notices'] = re.findall(r'MOV-\d\d', play)
    return result


if __name__ == '__main__':
    for name in sys.argv[1:]:
        path = Path(name)
        log = path.parent.parent/(path.stem+'.verbose')
        print(path.stem, review(json.loads(path.read_bytes()), log.read_text('utf8', errors='replace')))
