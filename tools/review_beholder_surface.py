"""Check claw landmarks, forces and moments from a surface-gait PIE receipt."""
import argparse
import itertools
import json
import math
import statistics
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


def bypass_motion(rows):
    """Measure complete cycle chords in the isolated 680 cm wall fixture."""
    starts = [next(group) for _, group in itertools.groupby(rows, key=lambda s: s["seg"])]
    headings, straight, exit_speeds = [], [], []
    x = rows[0]["box"][0][0]
    for a, b in zip(starts, starts[1:]):
        dx, dy = (b["pos"][i]-a["pos"][i] for i in range(2))
        distance = math.hypot(dx, dy)
        if distance < 1.:
            continue
        speed = distance / (b["t"]-a["t"])
        headings.append(math.atan2(dy, dx))
        if abs(dx) < .1 or (abs(dy) < .1 and abs(a["pos"][1]-180.) > 300.):
            straight.append(speed)
        # Last bend back towards the original line, before the local exit.
        if a["pos"][0] > x+120. and b["pos"][0] <= rows[0]["pos"][0]+600.1:
            exit_speeds.append(speed)
    changes = [abs(math.degrees(math.remainder(b-a, math.tau)))
               for a, b in zip(headings, headings[1:])]
    if not changes or not straight or not exit_speeds:
        raise ValueError("Incomplete wall turn or run-out")
    return dict(bypassSeconds=rows[-1]["t"]-rows[0]["t"],
                maxHeadingChangeDeg=max(changes), straightMedianCmSec=statistics.median(straight),
                exitCycleSpeedsCmSec=exit_speeds)


def swing_motion(rows):
    """Use elapsed game time; unchanged samples count even if the cursor stalled."""
    elapsed = still = slow = travel = backwards = longest = hold = 0.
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
        if distance < dt:  # below 1 cm/s, including near-static descents
            slow += dt
        backwards += max(0., a["pos"][0]-b["pos"][0])
        if distance < .00001:
            still += dt
            hold += dt
            longest = max(longest, hold)
        else:
            hold = 0.
    if not elapsed or active != {0, 2, 4, 6}:
        raise ValueError("Incomplete swing motion trace")
    return dict(seconds=elapsed, stationaryPct=100.*still/elapsed, slowSeconds=slow, longestHold=longest,
                travelCm=travel, reverseXCm=backwards)


def terrain_dynamics(rows):
    """Compare complete terrain segments sampled at the same fixed game rate."""
    dt = rows[1]["t"]-rows[0]["t"]
    if dt <= 0 or any(abs(b["t"]-a["t"]-dt) > 1.e-5 for a, b in zip(rows, rows[1:])):
        raise ValueError("Expected uniformly sampled terrain poses")
    tilt, jerk, velocity = [], [], []
    arrival, release, leads = [], [], []
    slow = lateral = 0.
    for i, (a, b) in enumerate(zip(rows, rows[1:])):
        # Acceleration is the inertial load preview, whereas position
        # and up are the published body transform, including suspension.
        jerk.append(math.dist(a["acceleration"], b["acceleration"])/dt)
        tilt.append(math.degrees(2*math.asin(min(1., math.dist(a["up"], b["up"])/2)))/dt)
        velocity.append([(y-x)/dt for x, y in zip(a["pos"], b["pos"], strict=True)])
        lateral += abs(b["pos"][1]-a["pos"][1])
        if math.hypot(*velocity[-1]) < 5.:
            slow += dt
        if a["slot"] < 0 <= b["slot"]:
            release.append(a["forces"][b["slot"]//2][2])
        if a["slot"] < 0 or b["slot"] >= 0:
            continue
        k = a["slot"]//2
        arrival.append(b["forces"][k][2])
        # Require both the angles and all three mesh tip offsets to stay
        # at their landing values. A turned mount with equal angles is
        # still moving until its world-space offsets match.
        j = i
        while j >= 0 and rows[j]["slot"] == a["slot"]:
            s = rows[j]
            delta = [x-y for x, y in zip(s["heads"][k], b["heads"][k], strict=True)]
            if (math.dist(s["angles"][k], b["angles"][k]) > .001 or
                    any(math.dist([x-d for x, d in zip(p, delta, strict=True)], q) > .01
                        for p, q in zip(s["digits"][k], b["digits"][k], strict=True))):
                break
            j -= 1
        leads.append((i-j)*dt)
    if not arrival or len(arrival) != len(release):
        raise ValueError("Incomplete terrain transfers")
    changes = [math.dist(u, v) for u, v in zip(velocity, velocity[1:])]
    acceleration = [[(y-x)/dt for x, y in zip(u, v, strict=True)]
                    for u, v in zip(velocity, velocity[1:])]
    frame_jerk = [math.dist(u, v)/dt for u, v in zip(acceleration, acceleration[1:])]
    return dict(sampleHz=1./dt, swings=len(leads), slowSeconds=slow, lateralCm=lateral,
                meanVelocityChangeCmSec=statistics.mean(changes),
                p95TiltDegSec=statistics.quantiles(tilt, n=20)[-1],
                meanFrameJerkCmSec3=statistics.mean(frame_jerk),
                meanPreviewJerkCmSec3=statistics.mean(jerk),
                meanLandingWeight=statistics.mean(arrival), meanReleaseWeight=statistics.mean(release),
                meanReadySec=statistics.mean(leads), minReadySec=min(leads))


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
        first = next(s for s in group if s["cur"] > 0)
        motion["entryWaitSec"] = first["t"]-group[0]["t"]
        if motion["stationaryPct"] > 25. or motion["travelCm"] < 25. or motion["reverseXCm"] > .01:
            raise ValueError(f"Body motion during terrain swing: {motion}")
        crossings.append(motion)
    if not crossings:
        raise ValueError("No multi-step terrain crossing observed")
    return crossings


def stance_pitch(s):
    return math.degrees(math.atan2(-s["up"][0], s["up"][2]))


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
    on_face = []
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
        if count == 12:
            on_face.append(stance_pitch(s))
        recovered |= len(ground) == 12 and min(ground) > lip[0] and s["up"][2] > .99999
    if not (ascent and descent and all_on_face and recovered and owners == {0, 2, 4, 6}):
        raise ValueError("Incomplete ramp crossing")
    # Touchdown now includes compression toward alternating sockets. Test
    # the central pitch on the actual incline, not the most inclined frame.
    if not pitch-2. < statistics.median(on_face) < pitch+2.:
        raise ValueError("Body did not follow the incline")
    return dict(rampHeightCm=lip[2]-1310., peakPitchDeg=max(on_face), medianPitchDeg=statistics.median(on_face),
                minRampShellGapCm=min(map(cube_clearance, slope)))


def check_islands(rows, islands):
    """Check actual loaded tips against the individual finite support faces."""
    used, lengths, previous = set(), [], {}
    offsets, lean, stagger = [], [], []
    for s in rows:
        for slot, point, normal, _ in s["claws"]:
            if not 3420. < point[0] < 3770.:
                continue
            matches = [i for i, box in enumerate(islands)
                       if math.dist(normal, box[3]) < .001 and box_distance(point, box) < .01]
            if len(matches) != 1:
                raise ValueError(f"Unsupported tip in gap: {slot}, {point}")
            used.add(matches[0])
        if len(s["claws"]) != 12:
            continue
        for k, point in enumerate(s["contacts"]):
            old = previous.get(k)
            if old and math.dist(old, point) > .01 and 3420. < point[0] < 3770.:
                lengths.append(math.dist(point[:2], old[:2]))
                offsets.append(abs(abs(point[1]-180.)-105.))
            previous[k] = point
        if 3420. < s["pos"][0] < 3770.:
            lean.append(abs(s["up"][1]))
            stagger.append(abs(s["pos"][1]-180.))
    if (len(used) < 6 or len(lengths) < 8 or max(lengths)-min(lengths) < 10.
            or max(offsets) < 6. or max(lean) < .01 or max(stagger) < 3.
            or not all(p[0] > 3770. for p in rows[-1]["contacts"])):
        raise ValueError("Missing independent placements, load transfer or level exit")
    return dict(supportsUsed=len(used), strideRangeCm=[min(lengths), max(lengths)],
                maxPlacementOffsetCm=max(offsets), maxSideShiftCm=max(stagger),
                maxRollDeg=math.degrees(math.asin(max(lean))))


def check_joined_slopes(rows, plates):
    """Identify each loaded patch independently from its measured plane and bounds."""
    if len(plates) != 5:
        raise ValueError("Expected approach, ridge and valley")
    normals = [[v if x[2] > 0 else -v for v in x] for _, x, *_ in plates]
    full, mixed = set(), set()
    gap = math.inf
    on_face = []
    for s in rows:
        if ("sphere" not in s or s["pos"][0] < plates[0][0][0]-400 or
                s["pos"][0] > plates[-1][0][0]+50*plates[-1][4][1]+350):
            continue
        center, radius = s["sphere"]
        gap = min(gap, *(box_distance(center, box)-radius for box in plates))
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
        if patches == {0}:
            on_face.append(stance_pitch(s))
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
    if not (0. < gap < math.inf and 18. < statistics.median(on_face) < 22. and
            any(s["pos"][0] > plates[-1][0][0]+50*plates[-1][4][1]+100 and
                s["up"][2] > .99999 and len(s["claws"]) == 12 and
                all(abs(c[1][2]-1310.) < .01 for c in s["claws"]) for s in rows)):
        raise ValueError("Missing clearance, tilt or level recovery")
    return dict(minJoinedShellGapCm=gap, peakPitchDeg=max(on_face),
                medianPitchDeg=statistics.median(on_face), mixedTransfers=4)


def barrel_distance(point, beam):
    """Distance outside the ideal finite elliptical cylinder, before faceting."""
    origin, *basis, scale = beam
    offset = [a-b for a, b in zip(point, origin, strict=True)]
    x, y, z = [sum(a*b for a, b in zip(offset, axis)) for axis in basis]
    a, b, c = [50.*abs(s) for s in scale]
    # Nearest point on the ellipse has coordinates x*a²/(a²+t), ...
    lo, hi = 0., math.hypot(a*x, b*y)
    for _ in range(40):
        t = (lo+hi)*.5
        if math.hypot(x*a/(a*a+t), y*b/(b*b+t)) > 1.:
            lo = t
        else:
            hi = t
    return math.hypot(x*lo/(a*a+lo), y*lo/(b*b+lo), max(0., abs(z)-c))


def check_grade(rows, boxes, descent, contours=(), flat_beam=False, crowns=()):
    """Match loaded claw landmarks to the deck and each finite rail independently."""
    if len(boxes) != 4:
        raise ValueError("Expected an ascent, deck and two rails")
    gap = margin = math.inf
    full, mixed = set(), set()
    uphill, downhill = [], []
    deck_widths = []
    spans, angle_spreads = [], []
    used = set()
    # One observation at load acceptance per foot, irrespective of how
    # long the body stays on that support. Do not count a mixed seam as
    # a placement wholly on either surface.
    loaded = set()
    openings = {}
    if contours and len(contours) != 3:
        raise ValueError("Expected a single support and a pair")
    for s in rows:
        x = s["pos"][0]
        if x < boxes[0][0][0] - boxes[0][4][2]*50 - 140:
            continue
        center, radius = s["sphere"]
        gap = min(gap, *(box_distance(center, box)-radius for box in (*boxes, *contours)))
        for origin, *_, scale in crowns:
            gap = min(gap, math.dist(origin, center)-50.*max(scale)-radius)
        faces = []
        for slot, p, n, _ in s["claws"]:
            if abs(p[2]-1310.) < .01:
                faces.append(-1)
                continue
            matches = [i for i, box in enumerate(boxes)
                       if box_distance(p, box) < .01 and
                       any(abs(sum(a*b for a, b in zip(n, axis))) > .99999 for axis in box[1:4])]
            for j, beam in enumerate(contours):
                if flat_beam and j == 0:
                    if box_distance(p, beam) < .01 and n[2] > .99999:
                        matches.append(4)
                    continue
                # Finite elliptical barrel. Mesh facets are chords of the
                # ideal ellipse, so allow the sagitta but reject end caps.
                delta = [a-b for a, b in zip(p, beam[0])]
                u, v, w = [sum(a*b for a, b in zip(delta, axis))/(50.*scale)
                           for axis, scale in zip(beam[1:4], beam[4])]
                if abs(w) < 1. and .99 < math.hypot(u, v) < 1.0001 and n[2] >= .85:
                    matches.append(4+j)
            for j, (origin, *_, scale) in enumerate(crowns):
                # A triangulated sphere is an inscribed polyhedron. Test
                # both the radial distance and the measured face normal.
                r = 50.*scale[0]
                delta = [a-b for a, b in zip(p, origin)]
                if (.98*r < math.hypot(*delta) < r+.01 and
                        sum(a*b for a, b in zip(delta, n)) > .97*r):
                    matches.append(7+j)
                    used.add(j)
            if len(matches) != 1:
                raise ValueError(f"Unknown grade contact {slot} at {p}")
            i = matches[0]
            if i in (2, 3):
                margin = min(margin, 50.*boxes[i][4][0]-abs(p[1]-boxes[i][0][1]))
            if i >= 4:
                angles = s["angles"][slot//2]
                angle_spreads.append(max(angles)-min(angles))
            faces.append(i)
        now = set()
        for start in range(0, len(faces), 3):
            k = s["claws"][start][0] // 2
            now.add(k)
            i = faces[start]
            if k in loaded or i < 0 or faces[start:start+3] != [i]*3:
                continue
            group = ("spheres" if i >= 7 else "paired" if i >= 5 else
                     "single" if i == 4 else "rails" if i >= 2 else "deck" if i else "ramp")
            angles = s["angles"][k]
            if not all(1. <= a <= 90. for a in angles):
                raise ValueError("Invalid loaded claw opening")
            head = s["heads"][k]
            if i >= 7:
                origin, *_, scale = crowns[i-7]
                # Nominal sphere, not the exact faceted collision surface.
                distance = math.dist(head, origin)-50.*scale[0]
            elif i < 4:
                distance = box_distance(head, boxes[i])
            elif flat_beam and i == 4:
                distance = box_distance(head, contours[0])
            else:
                distance = barrel_distance(head, contours[i-4])
            a, b, c = [r[1] for r in s["claws"][start:start+3]]
            ab = [y-x for x, y in zip(a, b)]
            ac = [z-x for x, z in zip(a, c)]
            area = .5*math.hypot(*(ab[j-2]*ac[j-1]-ab[j-1]*ac[j-2] for j in range(3)))
            openings.setdefault(group, []).append((statistics.mean(angles), min(angles), distance, area, 2*k))
        loaded = now
        if len(faces) != 12:
            continue
        state = frozenset(faces)
        if state == {0}:
            uphill.append(stance_pitch(s))
        if state == {2, 3}:
            downhill.append(stance_pitch(s))
        mixed.add(state)
        if len(state) == 1 or all(faces.count(i) == 6 for i in state):
            full.add(state)
        if state == {1}:
            y = [c[1][1] for c in s["claws"]]
            deck_widths.append(max(y)-min(y))
        if state == {4}:
            y = [c[1][1] for c in s["claws"]]
            spans.append(max(y)-min(y))
    if not (0 < gap < math.inf and {0} in full and deck_widths and {0, 1} in mixed and
            max(deck_widths) < 240. and 18. < statistics.median(uphill) < 22.):
        raise ValueError("Missing uphill transfer, clearance, or compact deck stance")
    result = dict(gradeGapCm=gap, ascentDeg=statistics.median(uphill), deckWidthCm=max(deck_widths))
    result["headFit"] = {}
    for group, measurements in openings.items():
        angles, least, distances, areas, slots = zip(*measurements)
        stats = dict(landings=len(angles), meanAngleDeg=statistics.mean(angles),
                     meanLeastOpenDeg=statistics.mean(least))
        key = "meanPlaneDistanceCm"
        if group == "spheres":
            key = "meanNominalSphereDistanceCm"
        elif group == "paired" or (group == "single" and not flat_beam):
            key = "meanNominalCylinderDistanceCm"
        stats[key] = statistics.mean(distances)
        stats["meanTriangleAreaCm2"] = statistics.mean(areas)
        if group in ("single", "paired"):
            # An average across both pipes can hide a single folded foot.
            stats["bySlot"] = {}
            for slot in sorted(set(slots)):
                foot = [row for row in measurements if row[-1] == slot]
                stats["bySlot"][str(slot)] = dict(
                    landings=len(foot), meanAngleDeg=statistics.mean(row[0] for row in foot),
                    minAngleDeg=min(row[1] for row in foot),
                    meanCentreDistanceCm=statistics.mean(row[2] for row in foot))
        result["headFit"][group] = stats
    if descent:
        if contours:
            if crowns:
                if not (len(used) >= 4 and any(max(s) >= 7 and min(s) in (5, 6) for s in mixed)
                        and any(max(s) >= 7 and min(s) in (2, 3) for s in mixed)):
                    raise ValueError("Missing transfers onto or off the scattered supports")
                result["crownsUsed"] = len(used)
            if not (spans and {1, 4} in mixed and {4, 5, 6} in mixed and {5, 6} in full and
                    (crowns or {2, 3, 5, 6} in mixed) and max(angle_spreads) > .1):
                raise ValueError("Missing single, double or independent curved footholds")
            result.update(singleSpanCm=max(spans), digitSpreadDeg=max(angle_spreads))
        if not ({2, 3} in full and (contours or {1, 2, 3} in mixed) and {-1, 2, 3} in mixed and
                0. < margin < math.inf and -12. < statistics.median(downhill) < -8. and
                any(s["pos"][0] > boxes[-1][0][0]+50*boxes[-1][4][1]+120 and
                    s["up"][2] > .99999 and len(s["claws"]) == 12 and
                    all(abs(c[1][2]-1310.) < .01 for c in s["claws"]) for s in rows)):
            raise ValueError("Missing deck-to-rail or rail-to-road transition")
        result.update(railEdgeCm=margin, descentDeg=-statistics.median(downhill))
    return result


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


def claw_landmark(vertices, target):
    """Closest point on the measured tetrahedron, including edge regions."""
    def sub(a, b):
        return [x-y for x, y in zip(a, b, strict=True)]

    def dot(a, b):
        return sum(x*y for x, y in zip(a, b, strict=True))

    if len(vertices) != 4:
        raise ValueError("Expected four calibrated vertices")
    candidates = list(vertices)
    for a, b in itertools.combinations(vertices, 2):
        u = sub(b, a)
        t = min(1., max(0., dot(sub(target, a), u)/dot(u, u)))
        candidates.append([x+t*y for x, y in zip(a, u)])
    for a, b, c in itertools.combinations(vertices, 3):
        u, v, w = sub(b, a), sub(c, a), sub(target, a)
        uu, uv, vv = dot(u, u), dot(u, v), dot(v, v)
        det = uu*vv-uv*uv
        s = (vv*dot(w, u)-uv*dot(w, v))/det
        t = (uu*dot(w, v)-uv*dot(w, u))/det
        if min(s, t, 1.-s-t) >= 0.:
            candidates.append([x+s*y+t*z for x, y, z in zip(a, u, v)])
    return min(candidates, key=lambda p: math.dist(target, p))


def check_tripods(sample, planted, centroids=None):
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
        apices = sample["digits"][k]
        tips = list(apices)
        if "hulls" in sample and str(slot) in sample["hulls"]:
            hulls = sample["hulls"][str(slot)]
            if len(hulls) != 3:
                raise ValueError("Missing claw hull")
            for i, vertices in enumerate(hulls):
                if min(math.dist(tips[i], p) for p in vertices) > .001:
                    raise ValueError("Unexpected calibrated claw bone")
                if group[i][2][2] >= .85:
                    tips[i] = claw_landmark(vertices, group[i][1])
            if centroids is not None:
                centroids[k] = [sum(row)/3 for row in zip(*tips)]
        center = sample["heads"][k]
        if len(tips) != 3 or min(math.dist(tips[j], tips[j-1]) for j in range(3)) < 1.:
            raise ValueError("Collapsed tripod")
        landmarks = [*apices, *tips, center]
        if slot in planted and any(math.dist(a, b) > .01 for a, b in zip(planted[slot], landmarks, strict=True)):
            raise ValueError(f"Loaded tripod slid at {sample['t']}")
        planted[slot] = landmarks
        # A small block below one tip need not extend underneath the eye.
        # Only infer a plane gap from coplanar tripods; the independent
        # sphere overlap covers finite patches and nearby geometry.
        distances = []
        net = [0., 0., 0.]
        torque = [0., 0., 0.]
        for tip, (owner, point, normal, force) in zip(tips, group, strict=True):
            if owner != slot or not abs(math.hypot(*normal)-1.) < .0001:
                raise ValueError("Invalid claw patch")
            depth = 0. if normal[2] >= .85 else .8
            target = [p-depth*n for p, n in zip(point, sample["normals"][k])]
            error = max(error, math.dist(target, tip))
            distances.append(sum((h-p)*n for h, p, n in zip(center, point, normal))-6.75)
            arm = [x-y for x, y in zip(point, sample["contacts"][k], strict=True)]
            for j in range(3):
                net[j] += force[j]
                torque[j] += arm[j-2]*force[j-1] - arm[j-1]*force[j-2]
            if not depth:
                pressure = sum(f*n for f, n in zip(force, normal))
                shear = math.hypot(*(f-pressure*n for f, n in zip(force, normal)))
                if pressure < .035/3.-1.e-6 or shear > .65*pressure+1.e-6:
                    raise ValueError("Claw slipped")
        if not (math.dist(net, sample["forces"][k]) < 1.e-6 and math.hypot(*torque) < 1.e-5):
            raise ValueError("Tripod changed the resultant force or moment")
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
        centroids = list(sample["tips"])
        if "claws" in sample:
            error, gap = check_tripods(sample, planted, centroids)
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
                sample["contacts"], centroids, sample["normals"], sample["forces"], strict=True)):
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
        if "islands" in receipt:
            result.update(check_islands(receipt["samples"], receipt["islands"]))
        # The isolated post-tick observer samples every swing. A throttled
        # editor polled over RPC can miss a toe crossing the narrow box.
        if receipt.get("trial") in ("placed", "thin"):
            result["minHurdleTipGapCm"] = check_hurdle(receipt["samples"])
        trial = receipt.get("trial")
        if "grade" in receipt:
            result.update(check_grade(receipt["samples"], receipt["grade"], trial not in ("crest", "high"),
                                       receipt.get("contours", ()), trial == "flatbeam", receipt.get("crowns", ())))
        if "removed" in receipt:
            event = receipt["removed"]
            point = event["center"]
            crown, = (c for c in receipt["crowns"] if c[0] == point)
            radius = 50.*max(crown[4])
            held, = (s for s in receipt["samples"] if s["t"] == event["time"])
            after = [s for s in receipt["samples"] if s["t"] > event["time"]]
            if (not after or after[-1]["pos"][0] < point[0]+250 or event["slot"] < 0 or
                    held["slot"] != event["slot"] or held["pos"] != event["pos"] or
                    len(held["claws"]) != 9 or point[0] <= held["pos"][0]+200):
                raise ValueError("Missing in-flight replacement or exit")
            if any(math.dist(point, claw[1]) < radius+.01 for s in [held, *after] for claw in s["claws"]):
                raise ValueError("Loaded the removed support")
            result["removedAheadCm"] = point[0]-event["pos"][0]
        fixed_wall = trial in ("side", "mirror", "slowpass", "midpass", "runpass", "fastpass")
        if fixed_wall or trial == "change" or (trial in ("placed", "main")
                                               and receipt["samples"][-1]["pos"][0] >= 6850.):
            result.update(check_bypass(receipt["samples"], trial))
        if fixed_wall:
            result.update(bypass_motion(receipt["samples"]))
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
