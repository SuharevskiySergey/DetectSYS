"""Run with Unreal Python in the isolated Win64 plugin host."""
import json
import time
import uuid
from pathlib import Path

import unreal as ue


def main():
    lib = ue.BeholderGaitMathLibrary
    driver = ue.get_default_object(ue.Actor)
    vec = ue.Vector
    frame = ue.Transform(location=[3200, 180, 1415], rotation=[12, -40, 27], scale=[.25]*3)
    seed = [vec(5 * max(0, i - 5), 0, 0) for i in range(41)]
    delta = vec(4, 1, 0)
    checked = 0
    for eased, lift in [(True, 0.), (True, 4.), (False, 0.), (False, 4.)]:
        route = seed.copy()
        count = 32 if eased else 8
        args = driver, seed, frame, delta, lift, eased, 50., 2.
        assert lib.route_slice(*args, route, 1)[0] == 0
        deadline = time.monotonic() + 5
        for i in range(1, count * (3 if lift else 1) + 1):
            status, turn, pair, pose = lib.route_slice(*args, route, i)
            while status == 0 and time.monotonic() < deadline:
                time.sleep(.001)
                status, turn, pair, pose = lib.route_slice(*args, route, i)
            assert status == 1, (i, status)
            phase, k = divmod(i - 1, count)
            t = (k + 1) / count
            a = t**3 * (10 + t * (-15 + 6*t)) if eased else t
            high = vec(0, 0, lift)
            shift = delta*a if not lift else [high*(-a), (high+delta*a)*-1, (delta+high*(1-a))*-1][phase]
            ok, expected = lib.solve_gait_chain(seed, frame, shift, 50.)
            safe, cost, both = lib.evaluate_gait_slice(route, expected, 2.)
            assert ok and safe and list(pose) == list(expected) and list(pair) == list(both) and cost == turn
            route.extend(pose)
            valid, local, before, after = lib.read_gait_transition(route, i-1, frame, vec(), delta)
            assert valid and list(local) == list(pose)
            assert all((b-frame.transform_location(p)-delta).length() < 1e-8 for b, p in zip(after, pose))
            valid, start, end = lib.pack_gait_peers(seed*8, 5, before, after)
            assert valid and list(start) == seed*5 + list(before) + seed*2
            assert list(end) == seed*5 + list(after) + seed*2
            checked += 1
        bad = route[:82]
        bad[-1] = vec()
        assert lib.route_slice(*args, bad, 3)[0] == -1
        assert lib.route_slice(driver, seed, frame, vec(), lift, eased, 50., 2., route[:82], 3)[0] == -1
        lib.release_route(driver)
    assert not lib.read_gait_transition(seed, 0, frame, vec(), vec())[0]
    assert not lib.pack_gait_peers(seed*8, 8, seed, seed)[0]
    saved = Path(ue.Paths.convert_relative_path_to_full(ue.Paths.project_saved_dir()))
    (saved / f"GaitRouteParity_{uuid.uuid4().hex}.json").write_text(json.dumps(
        dict(transitions=checked, refusals=10, passed=True)))


if __name__ == "__main__":
    main()
