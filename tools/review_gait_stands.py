"""Independent checks for recordings from native-staging/check_gait_stands.py."""
import itertools
import json
import math
from pathlib import Path
import sys


def cross(a, b):
    return [a[i-2]*b[i-1]-a[i-1]*b[i-2] for i in range(3)]


def check_faces(case, rows):
    """Classify support from tip positions, independently of shell rotation."""
    tilt = case.get('tilt', 90.)
    exchange = tilt > case.get('phi', 90.)
    normal = case.get('normal')
    if not normal:
        theta = math.radians(case.get('wall', 0))
        normal = [-math.cos(theta), -math.sin(theta), 0.]
    center = [3000., -4200., 2600.]
    depth = case.get('depth', 136.*-normal[0]-10.)
    floor = {0, 2, 4, 6}
    # Four corners of the horizontal socket square, each with a lower
    # and upper socket. Pick the near side in the measured heading.
    corners = [(-1, -1), (-1, 1), (1, -1), (1, 1)]
    nearest = {2*i+j for i, (x, y) in enumerate(corners) for j in (0, 1)
               if x*normal[0]+y*normal[1] < 0}
    wall = nearest if exchange else floor
    ceiling = {1, 3, 5, 7} if exchange else floor
    visits = []
    hooked = False
    approach = 'tilt' in case and 'excursion' in case
    for r in rows:
        if not r['toes']:
            continue
        slots = {k for k, _, _ in r['toes']}
        if approach and not hooked and slots <= floor and r['slot'] not in wall-floor:
            # The route can walk along the floor first and traverse the
            # tilted panel on return. Ordinary walking includes shell lean.
            assert all(abs(p[2]-2495) < .01 for _, p, _ in r['toes'])
            if slots == floor and not visits:
                visits.append('floor')
            continue
        if exchange and r['slot'] >= 0:
            assert r['up'][2] >= math.cos(math.radians(15.01))
        elif exchange:
            assert math.dist(r['up'], [0, 0, 1]) < .001
        if not exchange:
            assert slots <= floor
        at_wall = set()
        for k, p, f in r['toes']:
            d = sum((a-b)*n for a, b, n in zip(p, center, normal))
            if abs(d+depth) < .01 and math.hypot(*f) > 1e-6:
                at_wall.add(k)
        if exchange and not hooked:
            assert slots >= floor
            # The original four tripods must still carry the first reach.
            # The paired stroke can spend up to 1/4 of the 20 cm advance
            # (or compress 4 cm on an in-place pivot) before both grips seat.
            assert math.dist(r['pos'], case['excursion'] if approach else center) <= (
                5.01 if case.get('pairTracking') else .01)
            hooked = at_wall >= wall-floor
        if len(slots) != 4:
            continue
        if 'turn' in case and all(abs(p[1]+4046)<.01 for _,p,_ in r['toes']):
            assert slots == {2,3,6,7}
            face = 'side'
        elif at_wall == slots:
            assert slots == wall
            # Touchdown precedes the final settling turn in step mode.
            if not exchange and math.dist(r['up'], normal) >= .04:
                continue
            face = 'wall'
        elif all(abs(p[2]-2807) < .01 for _, p, _ in r['toes']):
            assert slots == ceiling
            if abs(r['pos'][2]-2680) >= .1 or (not exchange and r['up'][2] >= -.999):
                continue
            face = 'ceiling'
        elif all(abs(p[2]-2495) < .01 for _, p, _ in r['toes']):
            assert slots == floor
            face = 'floor'
        else:
            continue
        if not visits or face != visits[-1]:
            visits.append(face)
    assert not exchange or hooked
    if 'turn' in case:
        assert case['turn'] == [[0,2,4,6],[4,5,6,7],[2,3,6,7],[4,5,6,7],[0,2,4,6]]
        assert visits == ['floor','wall','floor','wall','side','wall','floor'], visits
        assert rows[-1]['up'][2] > .999
        return
    assert visits == (['floor', 'wall', 'floor'] if 'tilt' in case else
                      ['floor', 'wall', 'ceiling', 'wall', 'floor']), visits
    assert rows[-1]['up'][2] > .999


def check_support_exchange(rows):
    # These are the observed physical sockets for the +X stand, not a
    # prescribed pairing in the planner.
    stages = [{0, 2, 4, 6}, {0, 2, 5, 7}, {1, 3, 5, 7}, {1, 3, 4, 6}, {0, 2, 4, 6}]
    index = 0
    previous, released = {}, []
    for r in rows:
        slots = {i for i, _, _ in r['toes']}
        assert len(slots) <= 6 and len(slots)+len(r['swing']) <= 6
        # Static parallel banks/roof. Compare tripods, not individual
        # claws, and include returns by a different socket.
        points = {k: tuple(sum(axis)/3 for axis in zip(*(p for i,p,_ in r['toes'] if i == k)))
                  for k in slots}
        released.extend(previous[k] for k in previous.keys()-slots)
        for k in slots-previous.keys():
            assert all(math.dist(points[k], p) >= 15 for p in released[-4:]), (r['x'], k)
        previous = points
        if index < len(stages) and stages[index] == slots and not r['swing']:
            index += 1
    assert index == len(stages), index


def check_pairs(rows):
    """Classify the contact changes either side of each two-wrist flight."""
    def loaded(row):
        reactions = {}
        for slot, _, force in row['toes']:
            reactions.setdefault(slot, []).append(force)
        # Count a foot only if the three tips actually take load together.
        for forces in reactions.values():
            assert len(forces) == 3 and math.hypot(*map(sum, zip(*forces))) > 1.e-6
        return set(reactions)

    result = []
    start = 0
    for swing, samples in itertools.groupby(rows, lambda r: r['swing']):
        flight = list(samples)
        end = start+len(flight)
        if len(swing) == 2:
            assert start and end < len(rows) and not rows[start-1]['swing'] and not rows[end]['swing']
            pair = set(swing)
            held = loaded(flight[0])
            assert len(pair) == 2 and len(held) >= 4 and not held & pair
            assert all(loaded(r) == held for r in flight)
            before, after = loaded(rows[start-1]), loaded(rows[end])
            assert before in (held, held | pair) and after in (held, held | pair)
            assert (before | after) == held | pair
            if len(held) > 4:
                # The separate reserve gait pairs a lower and an upper reach.
                assert {s%2 for s in pair} == {0,1}
            else:
                kind = 'attach' if before == held else 'release' if after == held else 'replant'
                # A reserve can compress and return to the same centre.
                # Require motion during the flight, not just on touchdown.
                travel = sum(math.dist(a['pos'], b['pos']) for a, b in zip(flight, flight[1:]))
                assert travel > .05, (kind, swing, travel)
                for i in range(2):
                    assert max(math.dist(flight[0]['wrists'][i], r['wrists'][i]) for r in flight) > 1.
                result.append((kind, sorted(pair)))
        start = end
    return result


def check_progress(rows):
    # The fixed 20 Hz fixture observes both ends of each swing, including
    # deployment and withdrawal. Stationary turns and rescues are separate.
    beats = [(k, list(group)) for k, group in itertools.groupby(rows, lambda r: r['slot']) if k >= 0]
    for slot, group in beats:
        advance = group[-1]['x'] - group[0]['x']
        assert advance > 1., (slot, group[0]['x'], advance)
    return len(beats)


def check_arrest(number, case):
    """Review actual reactions on the temporary floor, including non-static moments."""
    rows = case['samples']
    hook = case.get('hook','')
    if 'weak' in hook:
        assert not case['passed'] and rows[-1]['result']<0 and not rows[-1]['toes']
        assert not any(i%2 for r in rows for i,p,f in r['toes'])
        assert not any(i%2 for r in rows for i in r['swing'])
        assert 'disturbed' in case
        return dict(refused=True,seconds=rows[-1]['t'])
    assert case['passed'] and case['view']=='CameraActor'
    end = rows[-1]
    assert end['stance'] and end['result']==2 and {k for k,p,f in end['toes']}=={0,2,4,6}
    fall = number==17 or 'cascade' in case
    assert math.dist(end['pos'],[3240,-4200,2568 if fall else 2600]) < .15
    index = next(i for i,r in enumerate(rows) if r['t']==case['disturbed'])
    drop = rows[index]
    assert len(drop['toes']) == (9 if number in (15,18) or 'air' in case else 12)
    if number==15:
        assert drop['swing']==[0] and 2 in {i for i,p,f in drop['toes']}
    current = {}
    slip = peak = error = moment = 0.
    for r in rows:
        if not r['toes']:
            assert not current or fall and r['t']>drop['t']
            current = {}
            continue
        assert r['stance'] and r['boneError'] < .005
        error = max(error,r['boneError'])
        loaded = {k for k,p,f in r['toes']}
        assert not loaded.intersection(r['swing'])
        if not hook or r['t'] <= drop['t']:
            assert loaded <= {0,2,4,6} and not any(k%2 for k in r['swing'])
        prev,current = current,{}
        arm = [0.,0.,0.]
        net = [0.,0.,0.]
        for k,p,f in r['toes']:
            if k%2:
                assert hook and (abs(abs(p[1]+4200)-162)<.01 if 'wall' in hook else abs(p[2]-2732)<.01)
            else:
                assert f[2]>=.035/3-1e-6 and math.hypot(*f[:2])<=.65*f[2]+1e-6
            current.setdefault(k,[]).append(p)
            torque = cross([a-b for a,b in zip(p,r['pos'])],f)
            for j in range(3):
                net[j]+=f[j]
                arm[j]+=torque[j]
        for k,points in current.items():
            assert len(points)==3
            if k%2:
                forces = [f for i,p,f in r['toes'] if i==k]
                assert math.hypot(*map(sum,zip(*forces))) <= .8*3+1e-6
            if k in prev:
                slip=max(slip,*map(math.dist,points,prev[k]))
        target = [a/980. for a in r['acceleration']]
        target[2]+=1.
        assert math.dist(net,target)<.00002 and slip<.001
        peak=max(peak,net[2])
        if len(loaded)==2:
            assert number in (15,16) and loaded=={4,6} and {0,2} <= set(r['swing'])
            assert arm[1]<-20. and net[2]<1.
            moment=max(moment,math.hypot(*arm))
    after = rows[index+1:]
    if number in (15,16) and not fall:
        assert moment>20 and len(after[0]['toes'])==6
        land = next(r for r in after if len(r['toes'])==12)
        assert land['pos'][2]<drop['pos'][2]-1. and land['up'][0]<drop['up'][0]-.02
        if hook:
            assert len({k for k,p,f in land['toes'] if k%2}) == (1 if number==15 else 2)
            assert not any(k%2 for k,p,f in rows[index+1]['toes'])
        else:
            assert all(abs(p[2]-(2485 if k==2 or (k==0 and number==16) else 2495))<.01
                       for k,p,_ in land['toes'])
            assert all(math.dist(drop['heads'][k],land['heads'][k])>.1 for k in (0,1))
        assert peak>1.05
    elif fall:
        if 'cascade' in case:
            assert moment>20 and case['cascade']>case['disturbed']
            after = [r for r in rows if r['t']>case['cascade']]
        air = [r for r in after if not r['toes']]
        assert len(air)>=2 and all(not r['stance'] and
            math.dist(r['acceleration'],[0,0,-980])<.01 for r in air)
        land = next(r for r in after if r['toes'])
        assert len(land['toes'])==12 and all(abs(p[2]-2463)<.01 for k,p,f in land['toes'])
        assert land['pos'][2]>2568 and min(r['pos'][2] for r in after)<2566 and peak>1.2
        assert land['x']>drop['x']+1 and air[-1]['pos'][2]<air[0]['pos'][2]
        for k in range(4):
            # Downward extension precedes contact; compression follows it.
            length = lambda r: r['pos'][2]-r['heads'][k][2]
            assert length(air[-1])>length(drop)+1 and length(land)>length(drop)+5
    else:
        assert max(r['pos'][1] for r in after)>drop['pos'][1]+3.
    return dict(seconds=end['t'],peak=peak,peakMoment=moment,maxSlipCm=slip,maxBoneErrorCm=error)


def review(path):
    data = json.loads(Path(path).read_bytes())
    assert data['finalPIE'] is False and 'error' not in data
    results = {}
    cases = [int(k) for k in data if k.isdigit()]
    assert cases and (sorted(cases) in (list(range(5, 10)),list(range(15,19))) or cases in ([7], [8], [9], [7,8]) or
                      (cases==[15,16] and all(data[str(n)].get('hook') for n in cases)) or
                      (cases==[17] and 'air' in data['17']) or (cases==[16] and 'cascade' in data['16']) or
                      (cases == [6] and 'pace' in data['6']) or
                      all(data[str(n)].get('autonomous') for n in cases))
    for number in cases:
        case = data[str(number)]
        if 15<=number<=18:
            results[number]=check_arrest(number,case)
            continue
        if 'pace' in case:
            assert 0 <= case['pace'] <= 5 and case['confirmed'] > case['pressed']
        rows = case['samples']
        final = rows[-1]
        if number == 9 and case.get('layout') in ('farbare','farweak'):
            # There is neither a local landing nor a usable hook. Do not publish
            # the vanished tile as a load-bearing contact after stopping.
            assert not case['passed'] and final['result'] < 0 and not final['stance'] and not final['toes']
            drop = next(r for r in rows if r['t'] == case['dropped'])
            assert {k for k,p,f in drop['toes']} == {0,2,4,6}
            assert math.dist(drop['pos'],final['pos']) < .001
            assert all(not any(k%2 for k in r['swing']) and not any(k%2 for k,p,f in r['toes']) for r in rows)
            results[number] = {'refused': True, 'seconds': final['t']}
            continue
        assert case['passed'] and final['result'] == 2 and final['stance']
        assert len(final['toes']) == 12 and {k for k, _, _ in final['toes']} == {0, 2, 4, 6}
        assert case['view'] == 'CameraActor'
        if case.get('autonomous'):
            if number == 8 and case.get('layout') not in ('floor','mixed','wall','half','chasm','collapse','short','single','triple'):
                assert 'pushed' in case
            if number == 9:
                assert 'removed' in case
        expected = case.get('finish',3140 if 'initial' in case else [5000, 3840, 3000, 3360, 3120][number-5])
        assert abs(final['x']-expected) < .11
        order = [k for k, _ in itertools.groupby(r['slot'] for r in rows) if k >= 0]
        # The first lost touchdown can be the foot that just landed.
        # Permit only its forced retry, checked against the drop time below.
        reactive = number == 9 and 'removed' not in case
        assert order and (reactive or all(a != b for a, b in zip(order, order[1:])))
        retried = False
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
            assert len(r['toes']) in ((9, 12) if number < 7 else (9, 12, 15, 18, 21, 24))
            beat = set(r.get('swing', [r['slot']] if r['slot'] >= 0 else []))
            assert len(beat)<=2 and (not beat or r['slot'] in beat)
            if len(beat)==2:
                assert len(r['toes']) >= 12
                if not case.get('pairTracking'):
                    assert {s%2 for s in beat}=={0,1}
            if beat != active:
                if beat:
                    if beat & previous_beat:
                        assert reactive and not retried and beat == previous_beat == {0}
                        assert previous_time <= case['dropped'] <= r['t']
                        retried = True
                    previous_time = r['t']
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
                if 'layout' in case or number == 9:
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
                if number == 8 and case.get('layout') != 'floor' and not slot % 2:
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
            # Measure the crossing separately from deployment and goal braking.
            # Include the front and rear feet, which lead/trail the body by 105 cm.
            treads = case.get('shifted', [(3300 + 145*i, 4) for i in range(3)])
            for x, height in treads:
                assert any(abs(p[0]-x) <= 50.01 and abs(p[2]-2495-height) < .01
                           for r in rows for _, p, _ in r['toes']), (number, x, height)
            entry = next(r['t'] for r in rows if r['x'] >= 3110-.01)
            exit_time = next(r['t'] for r in rows if r['x'] >= 3780-.01)
        if number == 7:
            check_faces(case, rows)
            if 'excursion' in case:
                assert case['reached'] and case['carries'] >= 2, (case['excursion'], case['carries'])
        layout = case.get('layout')
        if number == 8 and layout in ('floor', 'short'):
            assert all(not (k%2) for r in rows for k, _, _ in r['toes'])
            assert all(not (k%2) for r in rows for k in r['swing'])
            if layout == 'short':
                assert any(r['x'] < case['far'] and p[0] > case['far'] for r in rows for _,p,_ in r['toes'])
        elif number == 8 and layout in ('mixed','wall','half','single','triple'):
            assert max(len(r['toes']) for r in rows)=={'single':15,'triple':21}.get(layout,18)
            assert any(len(r['toes'])==12 and r['x']>3300 for r in rows)
            for r in rows:
                for k,p,f in r['toes']:
                    if k%2:
                        assert (abs(p[2]-2732)<.01 if k in (1,5) else abs(p[1]+4038)<.01)
            if layout == 'mixed':
                check_progress(rows)
                for group in ({0,2,5,7}, {1,3,4,6}):
                    assert any(group == {k for k,p,f in r['toes']} for r in rows)
        elif number == 8 or (number == 9 and 'removed' in case):
            assert {s for r in rows for s in r.get('swing',[r['slot']]) if s>=0} == set(range(8)) and peak > .4
            if number == 8 and (case.get('far') == 3740 or layout == 'chasm'):
                check_support_exchange(rows)
                assert check_progress(rows) < 62
            else:
                assert any(len(r['toes']) == 24 for r in rows)
            assert all(abs(p[2]-2732) < .01 for r in rows for k, p, _ in r['toes'] if k % 2)
        if number == 8 and (layout in ('chasm','collapse') or case.get('far') == 3740):
            hanging = [r['x'] for r in rows if r['toes'] and all(k%2 for k,p,f in r['toes'])]
            assert hanging
            if case.get('far') == 3740:
                assert max(hanging)-min(hanging) > 200.
                suspended = [r for r in rows if 'folded' in r]
                assert suspended and all(r['folded']==[0,2,4,6] for r in suspended)
                assert suspended[-1]['x']-suspended[0]['x'] > 200.
                leaning = set()
                for r in suspended:
                    assert r['up'][2] >= math.cos(math.radians(15.01))
                    assert 2579.99 <= r['pos'][2] <= 2600.01
                    if r['up'][2] > .99999:
                        continue
                    k, = r['swing']
                    assert {i for i,_,_ in r['toes']} == {1,3,5,7}-{k}
                    assert r['up'][0]*(1 if k>=4 else -1) > 0
                    assert r['up'][1]*(1 if k%4==3 else -1) > 0
                    if r['pos'][2] < 2599.:
                        leaning.add(k)
                assert leaning == {1,3,5,7}, leaning
                assert final['up'][2] > .99999 and abs(final['pos'][2]-2600.) < .01
            assert peak>.99
            if layout=='collapse':
                first=next(r for r in rows if r['t']>case['crash'])
                assert len(first['toes'])==12 and all(k%2 for k,p,f in first['toes'])
                assert all(p[0]>=case['far']-.01 for r in rows if r['t']>case['crash']
                           for k,p,f in r['toes'] if not k%2)
        elif number == 8 and layout not in ('floor','half','wall','short','single','triple'):
            assert any(3130 < r['x'] < case.get('far',3220) and sum(f[2] for k, _, f in r['toes'] if k % 2) > .4
                       for r in rows)
        if reactive:
            drop = case['dropped']
            assert any(r['t'] < drop and len(r['toes']) == 12 and
                       any(k == 0 and 2820 < p[0] < 2940 and abs(p[2]-2495) < .01
                           for k,p,_ in r['toes']) for r in rows)
            emergency = layout and 'far' in layout
            assert all(r['folded'] == [1,3,5,7] and not any(k%2 for k in r['swing'])
                       and not any(k%2 for k,p,_ in r['toes'])
                       for r in rows if r['toes'] and (not emergency or r['t'] <= drop))
            loss = next(i for i,r in enumerate(rows) if r['t'] >= drop and 0 not in {k for k,p,f in r['toes']})
            assert {k for k,p,f in rows[loss]['toes']} == {2,4,6}
            restored = next(r for r in rows[loss:] if any(k==0 for k,p,_ in r['toes']))
            if emergency:
                hook = next(r for r in rows[loss:] if any(k%2 for k,p,f in r['toes']))
                assert peak > 0 and hook['t'] < restored['t']
                assert math.dist(hook['pos'],rows[loss]['pos']) < .001
                assert all(abs(p[2]-2732)<.01 for r in rows[loss:] for k,p,f in r['toes'] if k%2)
                assert all(p[0] > 3060 for k,p,_ in restored['toes'] if k == 0)
            else:
                assert rows[loss]['slot']==0 and math.dist(restored['pos'],rows[loss]['pos']) < .001
                # A short recovery can be followed by repeated lifts back
                # onto the same patch even when no leg swings twice in a row.
                last_x = {}
                held = set()
                for r in rows[loss:]:
                    loaded = {i for i,_,_ in r['toes']}
                    for k in loaded:
                        x = sum(p[0] for i,p,_ in r['toes'] if i == k)/3.
                        if k in last_x and k not in held:
                            assert x > last_x[k]+1., (k,r['t'],x,last_x[k])
                        last_x[k] = x
                    held = loaded
                if layout and 'deep' in layout:
                    assert all(p[0] > 2940 or p[0] < 2820 for k,p,_ in restored['toes'] if k == 0)
                else:
                    assert all(abs(p[2]-2485)<.01 for k,p,_ in restored['toes'] if k == 0)
        elif number == 9:
            loss = next(i for i, r in enumerate(rows) if r['x'] > 3000.5 and len(r['toes']) == 15)
            assert rows[loss]['slot'] != 0 and all(k != 0 for k, _, _ in rows[loss]['toes'])
            restored = next(r for r in rows[loss:] if any(k == 0 for k, _, _ in r['toes']))
            assert math.dist(restored['pos'], rows[loss]['pos']) < .001
            assert all(abs(p[2]-2485) < .01 for k, p, _ in restored['toes'] if k == 0)
            assert all(k not in (0, 2) for k, _, _ in rows[loss]['toes'])
            both = next(r for r in rows[loss:] if {0, 2} <= {k for k, _, _ in r['toes']})
            assert math.dist(both['pos'], case['removed']) < .001
            assert all(abs(p[2]-2485) < .01 for k, p, _ in both['toes'] if k in (0, 2))
        summary = dict(swings=len(order), tips=count, peakUpper=peak, seconds=final['t'], maxSlipCm=max_slip)
        if number == 6:
            summary['crossingSeconds'] = exit_time - entry
            if 'mode' in final:
                summary['crossingModes'] = sorted({r['mode'] for r in rows
                                                   if entry <= r['t'] < exit_time and r['slot'] >= 0})
        if 'swing' in final:
            summary.update(swings=len(order)+simultaneous,pairs=simultaneous)
        if case.get('pairTracking'):
            pairs = check_pairs(rows)
            summary.update(sixFoot=pairs, beats=len(order))
            if not case.get('autonomous') and not ('tilt' in case or 'turn' in case or 'excursion' in case):
                kinds = {kind for kind, _ in pairs}
                if number == 8:
                    assert {'attach','release','replant'} == kinds, pairs
                elif case['phi'] < 90.:
                    assert kinds == {'attach','release','replant'}, pairs
        if any('boneError' in r for r in rows):
            summary['maxBoneErrorCm'] = max(r['boneError'] for r in rows if r['toes'])
            assert summary['maxBoneErrorCm'] < .005, (number, summary)
        results[number] = summary
    return results


if __name__ == '__main__':
    print(review(sys.argv[1]))
