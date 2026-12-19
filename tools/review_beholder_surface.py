"""Check claw landmarks, forces and moments from a surface-gait PIE receipt."""
import argparse
import json
import math
from pathlib import Path


def box_distance(point, box):
    """World distance to the solid scaled, rotated 100 cm cube."""
    origin, x, y, z, scale = box
    offset = [a-b for a, b in zip(point, origin, strict=True)]
    outside = []
    for axis, stretch in zip((x, y, z), scale, strict=True):
        along = sum(a*b for a, b in zip(offset, axis, strict=True))
        outside.append(max(0., abs(along)-50.*abs(stretch)))
    return math.hypot(*outside)


def cube_clearance(sample):
    center, radius = sample["sphere"]
    return box_distance(center, sample["box"])-radius


def check_traffic(rows):
    """Crossing fixture: check actual separation and the decision before the crossing."""
    choices = []
    warnings = []
    tip_gap = link_gap = math.inf
    for row in rows:
        choice, hit, times, centers, speeds = row["forecast"]
        if 0 <= choice <= 5:
            if (times != [.25, .5, 1., 2., 3., 4., 5.] or len(centers) != len(times)
                    or len(speeds) != len(times) or not all(0 <= v <= 350 for v in speeds)
                    or any(not math.isfinite(x) for p in centers for x in p)):
                raise ValueError("Invalid travel checkpoints")
            if not choices or choices[-1] != choice:
                choices.append(choice)
            if hit >= 0:
                warnings.append((row["t"], hit, row["pos"][0]))
            if choice == 5 and (row["slot"] != -1 or len(row["claws"]) != 12 or any(speeds)):
                raise ValueError("Yield outside a stationary four-foot stance")
        box = row["box"]
        tip_gap = min(tip_gap, *(box_distance(p, box) for foot in row["digits"] for p in foot))
        link_gap = min(link_gap, *(box_distance(p, box) for curve in row["curves"] for p in curve))
    if not choices or tip_gap <= 0 or link_gap <= 0 or rows[-1]["result"] != 2:
        raise ValueError("Missing forecast, intersection or unfinished crossing")
    x = rows[0]["box"][0][0]
    if not rows[0]["pos"][0] < x-150 < x+150 < rows[-1]["pos"][0]:
        raise ValueError("Missing approach or departure")
    crossing = min(rows, key=lambda q: abs(q["box"][0][1]-180.))
    center_pass = min(rows, key=lambda q: abs(q["pos"][0]-x))
    return dict(choices=choices, firstConflictSec=warnings[0][1] if warnings else None,
                firstWarningDistanceCm=x-warnings[0][2] if warnings else None,
                passAfterObstacleSec=(center_pass["t"]-crossing["t"]
                                      if abs(crossing["box"][0][1]-180.) < 25 else None),
                minMovingTipGapCm=tip_gap, minMovingCurveSampleGapCm=link_gap)


def check_bypass(rows, trial):
    """The bp+Pawn6 road fixture and its mirrored and moving variants."""
    wall = [s for s in rows if "box" in s and s["box"][4] == [.265625, 7.546875, 2.5]]
    if not wall:
        raise ValueError("No bypass wall observed")
    x, y, _ = wall[-1]["box"][0]
    sign = -1 if trial in ("mirror", "change") else 1
    if trial == "change" and wall[0]["box"][0][1] == y:
        raise ValueError("Passage never moved")
    if not wall[0]["pos"][0] < x-150 < x+150 < wall[-1]["pos"][0]:
        raise ValueError("Missing approach or exit")
    if abs(wall[-1]["pos"][1]-180.) > 4.:
        raise ValueError("Did not return to the road centre")
    crossing = [s for s in wall if abs(s["pos"][0]-x) < 25.]
    if not crossing or any(sign*(s["pos"][1]-y) <= 50.*7.546875 for s in crossing):
        raise ValueError("Did not pass on the open side")
    if any(not -320. < contact[1][1] < 680. for s in wall for contact in s["claws"]):
        raise ValueError("Support beyond the road edge")
    min_gap = min(box_distance(tip, s["box"]) for s in wall for foot in s["digits"] for tip in foot)
    if not min_gap > 0.:
        raise ValueError("Toe intersected bypass wall")

    def span(sample):
        lateral = [c[1][1] for c in sample["claws"]]
        return max(lateral)-min(lateral)

    stances = [s for s in wall if len(s["claws"]) == 12]
    narrow = [span(s) for s in stances if abs(s["pos"][0]-x) < 25.]
    if not narrow or max(narrow) >= 220. or span(stances[-1]) < 240.:
        raise ValueError("Missing narrow stance or recovery")
    return dict(bypassSpanCm=max(narrow), exitSpanCm=span(stances[-1]),
                minWallTipGapCm=min_gap, minWallShellGapCm=min(map(cube_clearance, wall)))


def swing_motion(rows):
    """Use elapsed game time; unchanged samples count even if the cursor stalled."""
    elapsed = still = travel = backwards = longest = hold = 0.
    active = set()
    for a, b in zip(rows, rows[1:]):
        dt = b["t"] - a["t"]
        if a["slot"] < 0 or a["slot"] != b["slot"] or dt <= 0:
            hold = 0.
            continue
        active.add(a["slot"])
        elapsed += dt
        distance = math.dist(a["pos"], b["pos"])
        travel += distance
        backwards += max(0., a["pos"][0]-b["pos"][0])
        if distance < .00001:
            still += dt
            hold += dt
            longest = max(longest, hold)
        else:
            hold = 0.
    if not elapsed or active != {0, 2, 4, 6}:
        raise ValueError("Incomplete swing motion trace")
    return dict(seconds=elapsed, stationaryPct=100.*still/elapsed, longestHold=longest,
                travelCm=travel, reverseXCm=backwards)


def check_synchronization(rows):
    """Select the multi-swing segments by observed support behaviour, not IDs."""
    groups = {}
    for s in rows:
        groups.setdefault(s["seg"], []).append(s)
    crossings = []
    for group in groups.values():
        if max(s["cur"] for s in group) < 500:
            continue
        motion = swing_motion(group)
        if motion["stationaryPct"] > 25. or motion["travelCm"] < 25. or motion["reverseXCm"] > .01:
            raise ValueError(f"Body motion during terrain swing: {motion}")
        crossings.append(motion)
    if not crossings:
        raise ValueError("No multi-step terrain crossing observed")
    return crossings


def check_ramp(rows):
    """Check both mixed stances, every loaded tripod on the face, and the exit."""
    slope = [s for s in rows if "box" in s and s["box"][4] == [.265625, 15.09375, 4.375]]
    if not slope:
        raise ValueError("Missing ramp observations")
    center, x, _, z, scale = slope[0]["box"]
    normal = [-v for v in x]
    lip = [p+50.*(scale[0]*n+scale[2]*a) for p, n, a in zip(center, normal, z)]
    ascent = descent = all_on_face = recovered = False
    owners = set()
    pitch = math.degrees(math.acos(normal[2]))
    peak = max(math.degrees(math.atan2(-s["up"][0], s["up"][2])) for s in slope)
    if not pitch-2. < peak < pitch+2.:
        raise ValueError("Body did not follow the incline")
    for s in slope:
        ground = []
        count = 0
        for slot, point, n, _ in s["claws"]:
            if n[2] > .99999:
                if abs(point[2]-1310.) > .01:
                    raise ValueError("Unexpected flat support on ramp")
                ground.append(point[0])
                continue
            if math.dist(normal, n) > .001 or box_distance(point, s["box"]) > .01:
                raise ValueError("Support outside the measured ramp")
            count += 1
            owners.add(slot)
        if count and ground:
            ascent |= max(ground) < center[0]
            descent |= min(ground) > lip[0]
        all_on_face |= count == 12
        recovered |= len(ground) == 12 and min(ground) > lip[0] and s["up"][2] > .99999
    if not (ascent and descent and all_on_face and recovered and owners == {0, 2, 4, 6}):
        raise ValueError("Incomplete ramp crossing")
    return dict(rampHeightCm=lip[2]-1310., peakPitchDeg=peak,
                minRampShellGapCm=min(map(cube_clearance, slope)))


def check_joined_slopes(rows, plates):
    """Identify each loaded patch independently from its measured plane and bounds."""
    if len(plates) != 5:
        raise ValueError("Expected approach, ridge and valley")
    normals = [[v if x[2] > 0 else -v for v in x] for _, x, *_ in plates]
    full, mixed = set(), set()
    gap = math.inf
    peak = 0.
    for s in rows:
        if "sphere" not in s or s["pos"][0] < plates[0][0][0]-400:
            continue
        center, radius = s["sphere"]
        gap = min(gap, *(box_distance(center, box)-radius for box in plates))
        peak = max(peak, math.degrees(math.atan2(-s["up"][0], s["up"][2])))
        if len(s["claws"]) != 12:
            continue
        contacts = []
        for _, p, n, *_ in s["claws"]:
            if abs(p[2]-1310.) < .01 and n[2] > .99999:
                contacts.append(-1)
                continue
            hits = [i for i, normal in enumerate(normals)
                    if math.dist(normal, n) < .001 and box_distance(p, plates[i]) < .01]
            if len(hits) != 1:
                raise ValueError(f"Unidentified plate contact {p}")
            contacts.append(hits[0])
        patches = frozenset(contacts)
        if len(patches) == 1 or all(contacts.count(i) == 6 for i in patches):
            full.add(patches)
        if all(contacts.count(i) % 3 == 0 for i in patches):
            mixed.add(patches)
    for required in ((0,), (1, 2), (3, 4)):
        if frozenset(required) not in full:
            raise ValueError(f"No full stance on {required}")
    for required in ((-1, 0), (0, 1, 2), (1, 2, 3, 4), (3, 4, -1)):
        if frozenset(required) not in mixed:
            raise ValueError(f"Missing transfer {required}")
    if not (0. < gap < math.inf and 18. < peak < 22. and
            any(s["pos"][0] > plates[-1][0][0]+50*plates[-1][4][1]+100 and
                s["up"][2] > .99999 and len(s["claws"]) == 12 and
                all(abs(c[1][2]-1310.) < .01 for c in s["claws"]) for s in rows)):
        raise ValueError("Missing clearance, tilt or level recovery")
    return dict(minJoinedShellGapCm=gap, peakPitchDeg=peak, mixedTransfers=4)


def check_hurdle(samples):
    """A narrow box is crossed in flight by all four feet, not used as a step."""
    crossed = set()
    minimum = math.inf
    for sample in samples:
        if "box" not in sample or not sample["claws"]:
            continue
        center, x, y, z, scale = sample["box"]
        if scale[0] > .42 or scale[2] < 2. or z[2] < .99999:
            continue
        half = [50.*abs(v) for v in scale]
        for slot, tips in enumerate(sample["digits"]):
            for toe, point in enumerate(tips):
                relative = [p-c for p, c in zip(point, center, strict=True)]
                local = [sum(a*b for a, b in zip(relative, axis)) for axis in (x, y, z)]
                if abs(local[0]) > half[0] or abs(local[1]) > half[1]:
                    continue
                gap = local[2]-half[2]
                if sample["slot"] != 2*slot or gap <= 0.:
                    raise ValueError(f"Toe touched narrow hurdle at {sample['t']}")
                minimum = min(minimum, gap)
                crossed.add((slot, toe))
    if len(crossed) != 12:
        raise ValueError(f"Only {len(crossed)} toes observed above hurdle")
    return minimum


def check_tripods(sample, planted):
    """Compare all actual mesh-bone landmarks with individually probed patches."""
    claws = sample["claws"]
    seen = set()
    error, clearance = 0., math.inf
    if len(claws) % 3:
        raise ValueError("Partial tripod")
    for start in range(0, len(claws), 3):
        group = claws[start:start+3]
        slot = group[0][0]
        if slot in seen or slot not in (0, 2, 4, 6) or slot == sample["slot"]:
            raise ValueError("Invalid claw owner")
        seen.add(slot)
        k = slot//2
        tips = sample["digits"][k]
        center = sample["heads"][k]
        if len(tips) != 3 or min(math.dist(tips[j], tips[j-1]) for j in range(3)) < 1.:
            raise ValueError("Collapsed tripod")
        if slot in planted and any(math.dist(a, b) > .01 for a, b in zip(planted[slot], tips, strict=True)):
            raise ValueError(f"Loaded tripod slid at {sample['t']}")
        planted[slot] = tips
        # A small block below one tip need not extend underneath the eye.
        # Only infer a plane gap from coplanar tripods; the independent
        # sphere overlap covers finite patches and nearby geometry.
        distances = []
        for tip, (owner, point, normal, force) in zip(tips, group, strict=True):
            if owner != slot or not abs(math.hypot(*normal)-1.) < .0001:
                raise ValueError("Invalid claw patch")
            depth = 0. if normal[2] >= .85 else .8
            target = [p-depth*n for p, n in zip(point, sample["normals"][k])]
            error = max(error, math.dist(target, tip))
            distances.append(sum((h-p)*n for h, p, n in zip(center, point, normal))-6.75)
            if math.dist([f*3 for f in force], sample["forces"][k]) > 1.e-6:
                raise ValueError("Incorrect claw load")
            if not depth:
                pressure = sum(f*n for f, n in zip(force, normal))
                shear = math.hypot(*(f-pressure*n for f, n in zip(force, normal)))
                if pressure <= 0 or shear > .65*pressure+1.e-6:
                    raise ValueError("Claw slipped")
        if max(distances)-min(distances) < .001:
            clearance = min(clearance, min(distances))
        if math.dist([sum(v)/3 for v in zip(*(r[1] for r in group))], sample["contacts"][k]) > .001:
            raise ValueError("Incorrect force application point")
    for slot in set(planted)-seen:
        del planted[slot]
    if clearance < .2 or sample.get("lidOverlap", False):
        raise ValueError(f"Lid clearance below 2 mm at {sample['t']}")
    if error > .01:
        raise ValueError(f"Tip error {error} at {sample['t']}")
    return error, clearance


def check_deployment(rows):
    """Unloaded until the four open tripods land together, with no earlier toe strike."""
    if not rows or len(rows[-1]["claws"]) != 12 or not rows[-1]["stance"]:
        raise ValueError("Missing first landing")
    end = rows[-1]
    check_tripods(end, {})
    seen = set()
    for row in rows[:-1]:
        if row["stance"] or row["forces"] or row["claws"] or row["pos"] != end["pos"]:
            raise ValueError("Loaded or translated during initial extension")
        for k, (angles, tips) in enumerate(zip(row["angles"], row["digits"], strict=True)):
            if min(angles) > 5. and max(angles) < 62.:
                seen.add(k)
            floor = max(c[1][2] for c in end["claws"] if c[0] == 2*k)
            if min(p[2] for p in tips) <= floor+.001 and min(angles) < 60.:
                raise ValueError("Closed claw touched before first landing")
    if seen != {0, 1, 2, 3}:
        raise ValueError("Missed in-air spread")
    return end["t"]-rows[0]["t"]


def review(path):
    receipt = json.loads(path.read_text())
    if not receipt.get("passed") or receipt["finalPIE"]:
        raise ValueError("Incomplete run")
    return review_samples(receipt)


def review_samples(receipt):
    """Measure recorded poses only; completion and PIE shutdown require review()."""
    checked = 0
    max_error = max_moment = max_acceleration = 0.
    minimum_clearance = math.inf
    planted = {}
    claw_checks = 0
    overlap_frames = 0
    min_plane_gap = math.inf
    spread = False
    moving = set()
    last_foot = previous_slot = -1
    swings = 0
    for sample in receipt["samples"]:
        slot = sample["slot"]
        if slot >= 0 and slot != previous_slot:
            if receipt.get("checkOrder") and slot == last_foot:
                raise ValueError(f"Repeated step by foot {slot} at {sample['t']}")
            swings += 1
            last_foot = slot
        previous_slot = slot
        if not sample["upper"]:
            raise ValueError("Upper limb deployed")
        if "box" in sample:
            clearance = cube_clearance(sample)
            if not clearance > 0:
                raise ValueError(f"Shell intersects cube at {sample['t']}")
            minimum_clearance = min(minimum_clearance, clearance)
        if not sample["forces"]:
            if sample["slot"] >= 0:
                raise ValueError("Missing support reactions during swing")
            continue
        if not sample["stance"] or len(sample["forces"]) != 4 or sample["slot"] not in (-1, 0, 2, 4, 6):
            raise ValueError("Invalid support set")
        if "claws" in sample:
            error, gap = check_tripods(sample, planted)
            overlap_frames += int("lidOverlap" in sample)
            max_error = max(error, max_error)
            min_plane_gap = min(gap, min_plane_gap)
            claw_checks += len(sample["claws"])
            spread |= len(sample["claws"]) == 12
            if spread and len(sample["claws"]) != (9 if sample["slot"] >= 0 else 12):
                raise ValueError("Lost a supporting tripod")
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
    if receipt.get("checkOrder"):
        result["observedSwings"] = swings
        if "forecast" in receipt["samples"][0]:
            result.update(check_traffic(receipt["samples"]))
        if "schedule" in receipt:
            stamp, times, centers, speeds = receipt["schedule"]
            if times != [.25, .5, 1., 2., 3., 4., 5.] or len(speeds) != len(times):
                raise ValueError("Missing scheduled checkpoints")
            errors = []
            for dt, center in zip(times, centers, strict=True):
                actual = min(receipt["samples"], key=lambda s: abs(s["t"]-stamp-dt))
                if abs(actual["t"]-stamp-dt) > .05:
                    raise ValueError("Missing observation near checkpoint")
                errors.append(math.dist(center, actual["pos"]))
            if not all(error < 2. for error in errors):
                raise ValueError("Scheduled ramp motion drifted")
            result["checkpointErrorsCm"] = errors
        if receipt.get("checkSynchronization"):
            result["terrainMotion"] = check_synchronization(receipt["samples"])
        # The isolated post-tick observer samples every swing. A throttled
        # editor polled over RPC can miss a toe crossing the narrow box.
        if receipt.get("trial") in ("placed", "thin"):
            result["minHurdleTipGapCm"] = check_hurdle(receipt["samples"])
        trial = receipt.get("trial")
        if trial in ("side", "mirror", "change") or (trial in ("placed", "main")
                                                    and receipt["samples"][-1]["pos"][0] >= 6850.):
            result.update(check_bypass(receipt["samples"], trial))
        if "plates" in receipt:
            result.update(check_joined_slopes(receipt["samples"], receipt["plates"]))
        elif trial in ("ramp", "gentle") or (trial in ("placed", "main")
                                          and receipt["samples"][-1]["pos"][0] >= 7650.):
            result.update(check_ramp(receipt["samples"]))
    if "opening" in receipt:
        result["deploymentSeconds"] = check_deployment(receipt["opening"])
        if receipt.get("trial") in ("walk", "normal", "run", "fast"):
            # Compare with each foot's own landing angles; the individual
            # landmark offsets make a single nominal angle inappropriate.
            rest = receipt["opening"][-1]["angles"]
            floor = receipt["opening"][-1]["claws"][0][1][2]
            min_flight = math.inf
            curl = [0.]*4
            reopened = set()
            previous = None
            for sample in receipt["samples"]:
                if previous and previous["slot"] >= 0 and sample["slot"] == -1:
                    k = previous["slot"]//2
                    if math.dist(previous["angles"][k], sample["angles"][k]) > .001:
                        raise ValueError(f"Claw still changing at touchdown on {2*k}")
                    reopened.add(k)
                previous = sample
                if sample["slot"] < 0:
                    continue
                k = sample["slot"]//2
                # These four pace fixtures have an uninterrupted flat floor.
                # Measure the bones too: a late rig tick can leave the tips
                # below that floor despite an already-open command.
                min_flight = min(min_flight, *(p[2]-floor for p in sample["digits"][k]))
                change = min(a-b for a, b in zip(rest[k], sample["angles"][k], strict=True))
                curl[k] = max(curl[k], change)
            if min(curl) < 1.:
                raise ValueError(f"No observed curl on a free foot: {curl}")
            if len(reopened) != 4:
                raise ValueError("Incomplete pre-landing spread coverage")
            if min_flight < 0.:
                raise ValueError(f"Swing hit floor: {min_flight} cm")
            result["minFreeTipHeightCm"] = min_flight
            result["maxCurlDegrees"] = max(curl)
    if math.isfinite(minimum_clearance):
        result["minShellClearanceCm"] = minimum_clearance
    if any("claws" in s for s in receipt["samples"]):
        if not spread:
            raise ValueError("No four-tripod stance")
        result.update(loadedClaws=claw_checks, lidOverlapFrames=overlap_frames)
        if math.isfinite(min_plane_gap):
            result["minLocalPlaneGapCm"] = min_plane_gap
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("receipts", nargs="+", type=Path)
    for file in parser.parse_args().receipts:
        print(file, review(file))
