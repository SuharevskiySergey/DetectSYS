"""Check claw landmarks, forces and moments from a surface-gait PIE receipt."""
import argparse
import json
import math
from pathlib import Path


def cube_clearance(sample):
    """World distance between shell and the placed, rotated 100 cm cube."""
    origin, x, y, z, scale = sample["box"]
    center, radius = sample["sphere"]
    offset = [a-b for a, b in zip(center, origin, strict=True)]
    outside = []
    for axis, stretch in zip((x, y, z), scale, strict=True):
        along = sum(a*b for a, b in zip(offset, axis, strict=True))
        outside.append(max(0., abs(along)-50.*abs(stretch)))
    return math.hypot(*outside)-radius


def review(path):
    receipt = json.loads(path.read_text())
    if not receipt.get("passed") or receipt["finalPIE"]:
        raise ValueError("Incomplete run")
    checked = 0
    max_error = max_moment = max_acceleration = 0.
    minimum_clearance = math.inf
    moving = set()
    for sample in receipt["samples"]:
        if not sample["upper"]:
            raise ValueError("Upper limb deployed")
        if "box" in sample:
            clearance = cube_clearance(sample)
            if not clearance > 0:
                raise ValueError(f"Shell intersects overhead cube at {sample['t']}")
            minimum_clearance = min(minimum_clearance, clearance)
        if not sample["forces"]:
            if sample["slot"] >= 0:
                raise ValueError("Missing support reactions during swing")
            continue
        if not sample["stance"] or len(sample["forces"]) != 4 or sample["slot"] not in (-1, 0, 2, 4, 6):
            raise ValueError("Invalid support set")
        force = [0., 0., -1.]
        moment = [0., 0., 0.]
        for i, (p, tip, normal, reaction) in enumerate(zip(
                sample["contacts"], sample["tips"], sample["normals"], sample["forces"], strict=True)):
            if i*2 == sample["slot"]:
                moving.add(i*2)
                if any(reaction):
                    raise ValueError("Swinging foot under load")
                continue
            if not abs(math.hypot(*normal)-1) < .0001:
                raise ValueError("Invalid contact normal")
            # Contact is the surface point. A wall grip embeds the claw by 8 mm.
            depth = .8 if normal[2] < .85 else 0.
            if not depth:
                pressure = sum(x*y for x, y in zip(normal, reaction, strict=True))
                shear = math.hypot(*(f-pressure*n for f, n in zip(reaction, normal, strict=True)))
                if not (pressure >= .035-1.e-6 and shear <= .65*pressure+1.e-6):
                    raise ValueError("Contact slipped or lost compression")
            expected = [x-depth*n for x, n in zip(p, normal)]
            error = math.dist(expected, tip)
            if not error < .01:
                raise ValueError(f"Claw {i*2} missed by {error} cm at {sample['t']}")
            max_error = max(max_error, error)
            arm = [x-y for x, y in zip(p, sample["pos"])]
            for j in range(3):
                force[j] += reaction[j]
                moment[j] += arm[j-2]*reaction[j-1] - arm[j-1]*reaction[j-2]
            checked += 1
        if "acceleration" in sample:
            acceleration = sample["acceleration"]
            if len(acceleration) != 3 or not math.hypot(*acceleration) <= 980*.65:
                raise ValueError("Acceleration outside gait limit")
            if math.hypot(*acceleration[:2]) > .65*(980+acceleration[2])+1.e-6:
                raise ValueError("Acceleration outside ground friction cone")
            max_acceleration = max(max_acceleration, math.hypot(*acceleration))
            force = [x-a/980 for x, a in zip(force, acceleration, strict=True)]
        if not math.hypot(*force) < .00001 or not math.hypot(*moment) < .001:
            raise ValueError(f"Unbalanced at {sample['t']}")
        max_moment = max(max_moment, math.hypot(*moment))
    if not checked or not moving:
        raise ValueError("No surface gait observed")
    result = dict(contacts=checked, maxClawErrorCm=max_error,
                  maxMomentWeightCm=max_moment, moving=sorted(moving),
                  maxPreviewAcceleration=max_acceleration)
    if math.isfinite(minimum_clearance):
        result["minShellClearanceCm"] = minimum_clearance
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("receipts", nargs="+", type=Path)
    for file in parser.parse_args().receipts:
        print(file, review(file))
