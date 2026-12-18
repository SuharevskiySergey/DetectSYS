"""Run with Unreal Python after loading BeholderGaitMath, before BP migration."""
import json
import time
import uuid
from pathlib import Path

import unreal as ue


def fixture(fields):
    name, *values, expected = fields
    y, dx, dy, dz, eye = map(float, values)
    before, after = [], []
    for slot in range(8):
        for k in range(41):
            p = ue.Vector(k, y if slot == 1 else slot * 1000, 0)
            if name == "crossing" and slot == 1:
                p = ue.Vector(20, k - 20, 0)
            if name == "collapsed" and slot == 0:
                p = ue.Vector()
            before.append(p)
            after.append(p + ue.Vector(dx, dy, dz) if slot == 1 else p)
    return name, (before, after, [1.0] * 8, [eye] * 8), bool(int(expected))


def main():
    assert not ue.get_editor_subsystem(ue.UnrealEditorSubsystem).get_game_world()
    native = ue.BeholderGaitMathLibrary
    host = ue.get_default_object(ue.load_class(
        None, "/Game/BeholderPrototype/PointChain/Independent/BP_BeholderEight.BP_BeholderEight_C"))
    saved = Path(ue.Paths.convert_relative_path_to_full(ue.Paths.project_saved_dir()))
    cases = Path(__file__).with_name("GaitSweepCases.txt").read_text().splitlines()
    rows = []
    for line in cases:
        name, args, expected = fixture(line.split())
        start = time.perf_counter()
        old = host.call_method("CheckMovingPeerPair", (*args, 0, 1))[-1]
        middle = time.perf_counter()
        new = native.check_gait_pair(*args, 0, 1)
        end = time.perf_counter()
        assert old == new == expected, (name, old, new, expected)
        assert native.check_gait_transition(*args, -1) == expected, name
        assert native.check_gait_transition(*args, 0) == expected, name
        assert native.check_gait_transition(*args, 7), name
        rows.append(dict(name=name, clear=new, bpSeconds=middle-start, nativeSeconds=end-middle))
    assert len(rows) == 25
    assert not native.check_gait_transition(*args, 8)
    assert not native.check_gait_pair(*args, 1, 0)
    assert not native.check_gait_pair([], *args[1:], 0, 1)
    assert not native.check_gait_pair(*args[:2], [0.0]*8, args[3], 0, 1)
    receipt = saved / f"GaitSweepParity_{uuid.uuid4().hex}.json"
    receipt.write_text(json.dumps(dict(rows=rows, invalid=4, passed=True), indent=2))
    ue.log(str(receipt))


if __name__ == "__main__":
    main()
