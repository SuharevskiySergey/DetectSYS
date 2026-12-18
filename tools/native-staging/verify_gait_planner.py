"""Unreal Python checks for the native support and step planner."""
import json
import uuid
from pathlib import Path

import unreal as ue


def main():
    lib = ue.BeholderGaitMathLibrary
    vec = ue.Vector
    center = vec(3200, 180, 1415)
    step = vec(12, 0, 0)
    slots = [0, 2, 4, 6]
    feet = [center + vec(x, y, -105) for x in (-94, 94) for y in (-94, 94)]
    stable, weights = lib.solve_stance(slots, feet, center)
    assert stable and list(weights) == [.25, 0.] * 4
    found = 0
    for i, slot in enumerate(slots):
        ok, delta = lib.plan_support(slot, slots, feet, center, center + step*.25, center, step, 8., 12.)
        if not ok:
            continue
        found += 1
        body = center + delta
        valid, loads = lib.solve_stance(slots[:i]+slots[i+1:], feet[:i]+feet[i+1:], body)
        assert valid and loads[slot] == 0 and abs(sum(loads)-1) < 1e-10
        for axis in ("x", "y"):
            weighted = sum(getattr(p, axis)*loads[k] for k, p in zip(slots, feet))
            assert abs(weighted-getattr(body, axis)) < 1e-8
    assert found >= 2
    assert tuple(lib.pick_stable_pair(slots, feet, [], center, step)) == (-1, -1)
    for n in range(5, 9):
        ids = slots + [1, 5, 3, 7][:n-4]
        pts = feet + [center + vec(x, y, -105) for x, y in [(-132, 0), (132, 0), (0, 132), (0, -132)]][:n-4]
        a, b = lib.pick_stable_pair(ids, pts, [], center, step)
        assert 0 <= a < b < 8
        rest = [(k, p) for k, p in zip(ids, pts) if k not in (a, b)]
        assert lib.solve_stance([k for k, _ in rest], [p for _, p in rest], center)[0]
    for ids, pts, body in [(slots[:2], feet[:2], center), (slots, feet[:-1], center),
                           ([0, 0, 4, 6], feet, center), (slots, feet, center+vec(200, 0, 0)),
                           (slots, feet[:3]+[feet[3]+vec(0, 0, 9)], center),
                           (slots, [feet[0]]*4, center)]:
        valid, loads = lib.solve_stance(ids, pts, body)
        assert not valid and not loads
    saved = Path(ue.Paths.convert_relative_path_to_full(ue.Paths.project_saved_dir()))
    (saved / f"GaitPlannerParity_{uuid.uuid4().hex}.json").write_text(json.dumps(
        dict(stableShifts=found, pairCounts=[5, 6, 7, 8], blocked=6, passed=True)))


if __name__ == "__main__":
    main()
