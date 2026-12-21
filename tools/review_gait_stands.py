"""Independent checks for recordings from native-staging/check_gait_stands.py."""
import itertools
import json
import math
from pathlib import Path
import sys


def cross(a, b):
    return [a[i-2]*b[i-1]-a[i-1]*b[i-2] for i in range(3)]


def review(path):
    data = json.loads(Path(path).read_bytes())
    assert data['finalPIE'] is False and 'error' not in data
    results = {}
    cases = [int(k) for k in data if k.isdigit()]
    assert cases and (sorted(cases) == list(range(5, 10)) or
                      all(data[str(n)].get('autonomous') for n in cases))
    for number in cases:
        case = data[str(number)]
        rows = case['samples']
        final = rows[-1]
        assert case['passed'] and final['result'] == 2 and final['stance']
        assert len(final['toes']) == 12 and {k for k, _, _ in final['toes']} == {0, 2, 4, 6}
        assert case['view'] == 'CameraActor'
        if case.get('autonomous'):
            if number == 8 and case.get('layout') not in ('mixed','wall','half','chasm','collapse','short','single','triple'):
                assert 'pushed' in case
            if number == 9:
                assert 'removed' in case
        expected = case.get('finish',3140 if 'initial' in case else [5000, 3840, 3000, 3360, 3120][number-5])
        assert abs(final['x']-expected) < .11
        order = [k for k, _ in itertools.groupby(r['slot'] for r in rows) if k >= 0]
        assert order and all(a != b for a, b in zip(order, order[1:]))
        count = 0
        peak = 0
        previous = {}
        simultaneous = 0
        previous_beat = set()
        active = set()
        max_slip = 0.
        for r in rows:
            if not r['toes']:
                if 'drop' in case and r['t']>case['drop']:
                    assert not r['stance'] and abs(r['acceleration'][2]+980)<.01
                    previous = {}
                    continue
                assert not previous
                continue
            assert r['stance']
            assert len(r['toes']) in ((9, 12) if number < 8 else (9, 12, 15, 18, 21, 24))
            beat = set(r.get('swing', [r['slot']] if r['slot'] >= 0 else []))
            assert len(beat)<=2 and (not beat or r['slot'] in beat)
            if len(beat)==2:
                assert {s%2 for s in beat}=={0,1}
            if beat != active:
                if beat:
                    assert not (beat & previous_beat), (number,r['t'],previous_beat,beat)
                    previous_beat = beat
                    simultaneous += len(beat)==2
                active = beat
            groups = {}
            grip_loads = {}
            torque = [0., 0., 0.]
            net = [0., 0., 0.]
            for slot, p, f in r['toes']:
                assert slot not in beat
                # The adaptive fixtures use level banks/decks below and
                # strength-3 penetrating grips above, including the wall.
                if 'layout' in case:
                    if slot % 2:
                        assert math.hypot(*f) <= .8*3+1e-6
                        grip_loads.setdefault(slot, []).append(f)
                    else:
                        assert f[2] >= .035/3-1e-6
                        assert math.hypot(*f[:2]) <= .65*f[2]+1e-6
                relative = [x-y for x, y in zip(p, r['deck'])] if 'deck' in r else p
                if 'frames' in r:
                    frame = 1 if len(r['frames'])==2 and slot in (2,6) else 0
                    origin, yaw = r['frames'][frame]
                    x,y,z = [a-b for a,b in zip(p,origin)]
                    c,s = math.cos(math.radians(yaw)),math.sin(math.radians(yaw))
                    relative = [x*c+y*s, -x*s+y*c,z]
                    assert abs(z-10)<.001
                groups.setdefault(slot, []).append(relative)
                if number == 8 and not slot % 2:
                    assert p[0] <= 3130.01 or p[0] >= case.get('far',3220)-.01
                moment = cross([x-y for x, y in zip(p, r['pos'])], f)
                for i in range(3):
                    torque[i] += moment[i]
                    net[i] += f[i]
                count += 1
            for k, tips in groups.items():
                assert len(tips) == 3
                if k in grip_loads:
                    assert math.hypot(*map(sum, zip(*grip_loads[k]))) <= .8*3+1e-6
                if k in previous:
                    max_slip=max(max_slip,max(map(math.dist, tips, previous[k])))
                    assert max_slip < .001
            previous = groups
            target = [x/980. for x in r['acceleration']]
            target[2] += 1
            assert math.dist(net, target) < .00002 and math.hypot(*torque) < .002, (number, r['t'], net, torque)
            peak = max(peak, sum(f[2] for k, p, f in r['toes'] if k % 2))
        if 'drop' in case:
            flight=[r for r in rows if r['t']>case['drop'] and not r['toes']]
            assert len(flight)>=2 and flight[0]['pos'][2]>flight[-1]['pos'][2]
            touchdown=next(r for r in rows if r['t']>flight[-1]['t'] and r['toes'])
            assert len(touchdown['toes'])==12 and abs(touchdown['pos'][2]-2585)<.01
            assert abs(min(r['pos'][2] for r in rows)-2560)<.02 and abs(final['pos'][2]-2585)<.01
            assert all(abs(p[2]-2480)<.01 for r in rows if r['t']>case['drop'] for _,p,_ in r['toes'])
        elif 'bases' in case:
            assert max(abs(r['frames'][0][1]) for r in rows) > .95
            assert max(abs(r['frames'][0][0][2]-case['bases'][0][2]) for r in rows) > 1.9
            for j,p in enumerate(case['bases']):
                assert math.dist(final['frames'][j][0],p)<.001
            if len(case['bases'])==2:
                assert max(abs(r['frames'][0][0][2]-r['frames'][1][0][2]) for r in rows)>3.9
        elif 'initial' in case:
            assert max(math.dist(r['deck'], case['initial']) for r in rows) > 5.9
            assert math.dist(final['deck'], case['initial']) < .001
        if 'pushed' in case:
            excursion = max(abs(r['pos'][1]+4200) for r in rows if r['t'] > case['pushed'])
            assert excursion > (8 if case.get('layout')=='impact' else 1)
            assert abs(final['pos'][1]+4200) < .001
        if number == 6:
            assert any(p[2] > 2498 for r in rows for k, p, f in r['toes'])
        if number == 7:
            inverted = next(i for i, r in enumerate(rows) if r['up'][2] < -.999)
            theta = math.radians(case.get('wall', 0))
            normal = [-math.cos(theta), -math.sin(theta), 0.]
            assert all(any(math.dist(r['up'], normal) < .04 for r in half) for half in (rows[:inverted], rows[inverted:]))
            assert final['up'][2] > .999
            assert abs(rows[inverted]['pos'][2]-2680) < .1
            def on_wall(p):
                return abs((p[0]-3136)*normal[0]+(p[1]+4200)*normal[1]-10) < .01
            assert all(any(len(r['toes']) == 12 and all(on_wall(p) for _, p, _ in r['toes'])
                           for r in half) for half in (rows[:inverted], rows[inverted:]))
            assert any(len(r['toes']) == 12 and all(p[2] > 2700 for _, p, _ in r['toes']) for r in rows)
        layout = case.get('layout')
        if number == 8 and layout in ('mixed','wall','half','short','single','triple'):
            assert max(len(r['toes']) for r in rows)=={'mixed':24,'single':15,'triple':21}.get(layout,18)
            assert any(len(r['toes'])==12 and r['x']>3300 for r in rows)
            for r in rows:
                for k,p,f in r['toes']:
                    if k%2:
                        assert (abs(p[2]-2732)<.01 if k in (1,5) or layout=='short' else abs(p[1]+4038)<.01)
            if layout=='mixed':
                assert simultaneous>0
                assert any({0,1,3} <= {k for k,p,f in r['toes']} for r in rows)
        elif number >= 8:
            assert {s for r in rows for s in r.get('swing',[r['slot']]) if s>=0} == set(range(8)) and peak > .4
            assert any(len(r['toes']) == 24 for r in rows)
            assert all(abs(p[2]-2732) < .01 for r in rows for k, p, _ in r['toes'] if k % 2)
        if number == 8 and layout in ('chasm','collapse'):
            assert any(len(r['toes']) and all(k%2 for k,p,f in r['toes']) for r in rows)
            assert peak>.99
            if layout=='collapse':
                first=next(r for r in rows if r['t']>case['crash'])
                assert len(first['toes'])==12 and all(k%2 for k,p,f in first['toes'])
                assert all(p[0]>=case['far']-.01 for r in rows if r['t']>case['crash']
                           for k,p,f in r['toes'] if not k%2)
        elif number == 8 and layout not in ('half','wall','short','single','triple'):
            assert any(3130 < r['x'] < 3220 and sum(f[2] for k, _, f in r['toes'] if k % 2) > .4
                       for r in rows)
        if number == 9:
            held = 15 if 'removed' in case else 18
            loss = next(i for i, r in enumerate(rows) if r['x'] > 3000.5 and len(r['toes']) == held)
            assert rows[loss]['slot'] != 0 and all(k != 0 for k, _, _ in rows[loss]['toes'])
            restored = next(r for r in rows[loss:] if any(k == 0 for k, _, _ in r['toes']))
            assert math.dist(restored['pos'], rows[loss]['pos']) < .001
            assert all(abs(p[2]-2485) < .01 for k, p, _ in restored['toes'] if k == 0)
            if 'removed' in case:
                assert all(k not in (0, 2) for k, _, _ in rows[loss]['toes'])
                both = next(r for r in rows[loss:] if {0, 2} <= {k for k, _, _ in r['toes']})
                assert math.dist(both['pos'], case['removed']) < .001
                assert all(abs(p[2]-2485) < .01 for k, p, _ in both['toes'] if k in (0, 2))
        summary = dict(swings=len(order), tips=count, peakUpper=peak, seconds=final['t'], maxSlipCm=max_slip)
        if 'swing' in final:
            summary.update(swings=len(order)+simultaneous,pairs=simultaneous)
        if any('boneError' in r for r in rows):
            summary['maxBoneErrorCm'] = max(r['boneError'] for r in rows if r['toes'])
            assert summary['maxBoneErrorCm'] < .005, (number, summary)
        results[number] = summary
    return results


if __name__ == '__main__':
    print(review(sys.argv[1]))
