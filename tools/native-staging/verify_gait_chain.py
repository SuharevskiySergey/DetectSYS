"""Unreal Python parity checks; run in an isolated host with a copy of Content."""
import json
import uuid
from pathlib import Path

import unreal as ue


def main():
    native = ue.BeholderGaitMathLibrary
    driver = ue.get_default_object(ue.load_class(
        None, "/Game/BeholderPrototype/PointChain/Independent/BP_PointLimbDriver.BP_PointLimbDriver_C"))
    frame = ue.Transform(location=[3200, 180, 1415], rotation=[12, -40, 27], scale=[.25]*3)
    seed = [ue.Vector(5 * max(0, i - 5), 0, 0) for i in range(41)]
    cases = []
    for i in range(33):
        cases.append((seed, ue.Vector(i * .25, -i * .125, i * .1), 50))
    collapsed = seed.copy()
    collapsed[18] = collapsed[17]
    cases.extend([(collapsed, ue.Vector(1, 2, 3), 50), (seed, ue.Vector(64, 0, 0), 50),
                  (seed, ue.Vector(65, 0, 0), 50), (seed, ue.Vector(), 4),
                  (seed[:-1], ue.Vector(), 50), ([ue.Vector()]*41, ue.Vector(), 50),
                  (seed, ue.Vector(), 0)])
    accepted = 0
    max_error = max_turn_error = 0
    for points, delta, limit in cases:
        args = points, frame, delta, limit
        old, expected = driver.call_method("ProposeFootTranslation", args)[-2:]
        ready, pose = native.solve_gait_chain(*args)
        assert old == ready
        if not ready:
            continue
        accepted += 1
        assert len(pose) == len(expected) == 41
        max_error = max(max_error, max((a-b).length() for a, b in zip(pose, expected)))
        safe, turn, pair = native.evaluate_gait_slice(seed + points, pose, 2)
        assert list(pair) == points + list(pose)
        reference = driver.call_method("Leg7TurnCost", (pair, 41))[-1]
        max_turn_error = max(max_turn_error, abs(turn - reference))
        if delta == ue.Vector():
            assert safe
    assert accepted == 35 and max_error < 1e-8 and max_turn_error < 1e-6
    cross = [ue.Vector(i, 0, 0) for i in range(41)]
    cross[30] = ue.Vector(10, -5, 0)
    cross[31] = ue.Vector(10, 5, 0)
    for route, pose, diameter in [(cross, cross, 2), (seed[:-1], seed, 2),
                                  (seed, seed[:-1], 2), (seed, seed, 0)]:
        assert not native.evaluate_gait_slice(route, pose, diameter)[0]
    saved = Path(ue.Paths.convert_relative_path_to_full(ue.Paths.project_saved_dir()))
    (saved / f"GaitChainParity_{uuid.uuid4().hex}.json").write_text(json.dumps(
        dict(cases=len(cases), accepted=accepted, maxError=max_error, maxTurnError=max_turn_error,
             blockedSlices=4, passed=True)))


if __name__ == "__main__":
    main()
