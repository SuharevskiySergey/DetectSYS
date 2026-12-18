"""Numeric UE check: clamped ends, clearance, flexion and drift over repeated strides."""
import json
import math
import uuid
from pathlib import Path

import unreal as ue


def main():
    lib = ue.BeholderGaitMathLibrary
    vec = ue.Vector
    frame = ue.Transform(location=[3200, 180, 1415], rotation=[0, 0, 0], scale=[.25]*3)
    seed = [vec(i*6.64, i*6.64, -i*6.64) for i in range(41)]
    original = seed[:]
    max_turn = 0
    max_bend = 0
    shortest, longest = 25., 0.
    for cycle in range(4):
        for body in (True, False):
            count = 32 if body else 96
            last = seed
            for i in range(1, count+1):
                t = i/count
                blend = t**3*(10+t*(-15+6*t))
                delta = vec(14, 0, 0)
                shift = delta*blend if body else lib.walking_offset(delta, 6., i)*-1.
                ok, pose = lib.fit_walking_arch(seed, frame, shift, 25., blend,
                                               0. if body else 16*t*t*(1-t)**2)
                assert ok and len(pose) == 41 and pose[0] == seed[0] and pose[1] == seed[1]
                assert (pose[40]-seed[40]+shift*4).length() < .000001
                assert (pose[40]-pose[39]-original[40]+original[39]).length() < .000001
                edges = [q-p for p, q in zip(pose, pose[1:])]
                lengths = [e.length() for e in edges]
                shortest, longest = min(shortest, *lengths), max(longest, *lengths)
                assert 0 < shortest <= longest <= 25
                for a, b in zip(edges, edges[1:]):
                    cosine = sum(x*y for x, y in zip(a.to_tuple(), b.to_tuple()))/(a.length()*b.length())
                    max_bend = max(max_bend, math.degrees(math.acos(min(1., max(-1., cosine)))))
                safe, turn, _ = lib.evaluate_gait_slice(last, pose, 10.)
                assert safe and turn <= 720*(1 if body else 2)/count, (cycle, body, i, turn)
                max_turn = max(max_turn, turn)
                last = list(pose)
            seed = last
        assert (seed[-1]-original[-1]).length() < 1.e-6
        assert (seed[20]-original[20]).z > 25
        if cycle:
            assert max((p-q).length() for p, q in zip(seed, previous)) < 1.e-6
        previous = seed
    for rise in (-5., 0., 5.):
        d = vec(20, 0, rise)
        route = [lib.walking_offset(d, 8., i) for i in range(97)]
        assert route[0] == vec() and route[-1] == d
        assert all(b.x >= a.x for a, b in zip(route, route[1:]))
        assert all(p.z >= max(0., rise)+2 for p in route[32:65])
    assert not lib.fit_walking_arch(original, frame, vec(-60, 0, 0), 11.6, 1., 0.)[0]
    assert not lib.fit_walking_arch(original[:-1], frame, vec(), 25., 0., 0.)[0]
    assert max_bend < 15 and shortest < 11.5 < longest
    seated = [vec()]*6 + original[1:36]
    ok, pose = lib.fit_walking_arch(seated, frame, vec(2, 0, 0), 25., 1., 0.)
    assert ok and list(pose)[:7] == seated[:7]
    saved = Path(ue.Paths.convert_relative_path_to_full(ue.Paths.project_saved_dir()))
    def loads(points, axis, grip, stable):
        n = len(points)
        forces = lib.balance_surface_contacts(vec(), points, [axis]*n, [grip]*n)
        assert (forces is not None) == stable, (points, axis, grip, forces)
        if stable:
            assert len(forces) == n
            net, torque = vec(0, 0, -1), vec()
            for arm, force in zip(points, forces):
                net += force
                x, y, z = arm.to_tuple()
                a, b, c = force.to_tuple()
                torque += vec(y*c-z*b, z*a-x*c, x*b-y*a)
            assert net.length() < 1.e-5 and torque.length() < .001
    floor = [vec(x, y, -100) for x, y in [(-90, -80), (-90, 80), (100, 0)]]
    wall = [vec(105, p.y, p.x) for p in floor]
    roof = [vec(p.x, p.y, 105) for p in floor]
    loads(floor, vec(0, 0, 1), 0., True)
    loads(wall, vec(-1, 0, 0), 0., False)
    loads(wall, vec(-1, 0, 0), 2., True)
    loads(roof, vec(0, 0, -1), .1, False)
    loads(roof, vec(0, 0, -1), 2., True)
    loads([floor[0]]*3, vec(0, 0, 1), 0., False)
    (saved / f"GaitArchParity_{uuid.uuid4().hex}.json").write_text(json.dumps(
        dict(passed=True, transitions=512, surfaceLoads=6, maxTurn=max_turn, maxBend=max_bend,
             sectionRange=[shortest, longest], middleRiseCm=(seed[20]-original[20]).z*.25)))


if __name__ == "__main__":
    main()
