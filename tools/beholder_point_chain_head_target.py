"""Geometry-only candidate for matching a head target on the point-chain stand."""
import math
from itertools import product

from beholder_point_chain import _number, _vector
from beholder_point_chain_blueprint_track import (
    MAX_CANDIDATE_POINTS, MAX_CANDIDATE_POSES, SOCKET_ORIGIN, _axis_between, _bend_angle,
)
from beholder_point_chain_extension_search import MODEL_MAX_JOINT_BEND_DEGREES
if __name__ == '<run_path>':
    # The editor keeps imported helper modules alive across PIE sessions.
    from pathlib import Path
    from runpy import run_path

    build_guide_track = run_path(str(Path(__file__).with_name('beholder_point_chain_guide_track.py')))[
        'build_guide_track']
else:
    from beholder_point_chain_guide_track import build_guide_track

DETOUR_KNOT_FRACTIONS = (.28, .64)
BOX_EDGES = tuple((i, i ^ bit) for i in range(8) for bit in (1, 2, 4) if not i & bit)
MAX_BOUNDS_PROFILE_KNOTS = 63  # two boxes × eight vertices × two padding faces, plus midpoints
BOX_SIDES = ((0, 0), (0, 1), (1, 0), (1, 1))  # Y-/Y+/Z-/Z+
MAX_SWITCHING_PROFILES = 3
MAX_ROTATED_PROFILES = 3


class HeadTargetDistanceError(ValueError):
    """The target center exceeds the sum of all maximum section lengths."""


def head_target_track_score(track):
    """Sort confirmed tracks; waypoint metrics alone do not admit a route."""
    n = track.point_count
    poses = tuple(track.points[i:i+n] for i in range(0, len(track.points), n))
    axes = tuple(tuple(_axis_between(a, b) for a, b in zip(pose, pose[1:])) for pose in poses)
    max_bend = 0.
    for frame in axes:
        active = tuple(axis for axis in frame if axis is not None)
        max_bend = max(max_bend, max((_bend_angle(a, b) for a, b in zip(active, active[1:])), default=0.))
    axis_change = math.fsum(_bend_angle(a, b) for first, second in zip(axes, axes[1:])
                           for a, b in zip(first, second) if a is not None and b is not None)
    head_distance = math.fsum(math.dist(a[-1], b[-1]) for a, b in zip(poses, poses[1:]))
    return head_distance, max_bend, axis_change, len(poses)-1


def _two_knot_offset(t, first, second):
    early, late = DETOUR_KNOT_FRACTIONS
    if t <= early:
        a, b, u = SOCKET_ORIGIN, first, t/early
    elif t <= late:
        a, b, u = first, second, (t-early)/(late-early)
    else:
        a, b, u = second, SOCKET_ORIGIN, (t-late)/(1.-late)
    weight = u*u*(3.-2.*u)
    return tuple((1.-weight)*x + weight*y for x, y in zip(a, b))


def _curve_controls(center, direction, axial, cap, approach):
    start = (axial, 0., 0.)
    finish = tuple(x-approach*d for x, d in zip(center, direction))
    width = finish[0]-axial
    if width <= 0. or axial < cap/4. or direction[0] <= 0.:
        return None
    return (start, (axial+width/3., 0., 0.),
            tuple(x-width/3.*d for x, d in zip(finish, direction)), finish)


def _curve_sample(controls, t):
    s = 1.-t
    return tuple(s**3*a + 3*s*s*t*b + 3*s*t*t*c + t**3*d for a,b,c,d in zip(*controls))


def _profile_offset(profile, t):
    for (lo, a), (hi, b) in zip(profile, profile[1:]):
        if t <= hi:
            u = (t-lo)/(hi-lo)
            weight = u*u*(3.-2.*u)
            return tuple((1.-weight)*x + weight*y for x,y in zip(a,b))
    return SOCKET_ORIGIN


def project_mesh_corners_to_leg(lower, upper, *, mesh_to_leg):
    """Transform corners in binary XYZ order so the original box edges are preserved."""
    lo = _vector(lower, 'mesh-local bounds minimum')
    hi = _vector(upper, 'mesh-local bounds maximum')
    if any(a > b for a, b in zip(lo, hi)):
        raise ValueError('Reversed mesh-local bounds')
    return tuple(_vector(mesh_to_leg(corner), 'projected mesh corner')
                 for corner in product(*zip(lo, hi)))


def _corner_bounds(corners):
    axes = tuple(zip(*corners))
    return tuple(map(min, axes)), tuple(map(max, axes))


def project_mesh_bounds_to_leg(lower, upper, *, mesh_to_leg):
    return _corner_bounds(project_mesh_corners_to_leg(lower, upper, mesh_to_leg=mesh_to_leg))


def _curve_fraction_at(controls, x):
    lo, hi = 0., 1.
    for _ in range(40):
        mid = (lo+hi)*.5
        if _curve_sample(controls, mid)[0] < x:
            lo = mid
        else:
            hi = mid
    return (lo+hi)*.5


def _section_bounds(corners, x, pad, xmin, xmax):
    """YZ extrema of the box clipped to [x-pad, x+pad], with lateral padding."""
    # Caller has admitted this X to the padded interval. Clamp against roundoff at its endpoints.
    left = min(xmax, max(xmin, x-pad))
    right = min(xmax, max(xmin, x+pad))
    points = [p[1:] for p in corners if left <= p[0] <= right]
    for i, j in BOX_EDGES:
        a, b = sorted((corners[i], corners[j]))
        for face in (left, right):
            if a[0] < face < b[0]:
                t = (face-a[0])/(b[0]-a[0])
                points.append(tuple(v+(w-v)*t for v, w in zip(a[1:], b[1:])))
    return (tuple(min(axis)-pad for axis in zip(*points)),
            tuple(max(axis)+pad for axis in zip(*points)))


def _shorten_station_path(points, limits):
    """Shorten a feasible polyline at fixed X and endpoints; no clearance certificate."""
    path = [list(p) for p in points]
    last = len(path)-1
    # Try long chords first. Replacing a run with a feasible chord never adds length.
    for span in sorted({last, *(s for s in (32, 16, 8, 4, 2) if s <= last)}, reverse=True):
        for i in range(last-span+1):
            j = i+span
            a, b = path[i], path[j]
            replacement = []
            for k in range(i+1, j):
                f = (path[k][0]-a[0])/(b[0]-a[0])
                yz = tuple(u+(v-u)*f for u, v in zip(a[1:], b[1:]))
                lower, upper = limits[k]
                if any(not lo <= v <= hi for lo, v, hi in zip(lower, yz, upper)):
                    break
                replacement.append([path[k][0], *yz])
            else:
                path[i+1:j] = replacement
    # Refine remaining corners. With the other axis fixed, each coordinate has
    # a closed-form minimum for the sum of the two incident Euclidean lengths.
    for _ in range(12):
        changed = False
        for order in (range(1, last), range(last-1, 0, -1)):
            for i in order:
                a, p, b = path[i-1:i+2]
                lower, upper = limits[i]
                for axis, other in ((1, 2), (2, 1)):
                    left = math.hypot(p[0]-a[0], p[other]-a[other])
                    right = math.hypot(b[0]-p[0], b[other]-p[other])
                    v = min(max(a[axis]+(b[axis]-a[axis])*left/(left+right),
                                lower[axis-1]), upper[axis-1])
                    old_length = math.hypot(left, p[axis]-a[axis])+math.hypot(right, p[axis]-b[axis])
                    new_length = math.hypot(left, v-a[axis])+math.hypot(right, v-b[axis])
                    if new_length < old_length:
                        p[axis] = v
                        changed = True
        if not changed:
            break
    return tuple(map(tuple, path))


def _station_nodes(base, sections):
    """Sample each side and each adjacent-side corner, intersected across boxes."""
    choices = ((0,), (1,), (2,), (3,), (0, 2), (0, 3), (1, 2), (1, 3))
    nodes = {}
    for sides in product(*(choices if section is not None else ((),) for section in sections)):
        lower, upper = [-math.inf]*2, [math.inf]*2
        for indices, section in zip(sides, sections):
            for index in indices:
                axis, sign = BOX_SIDES[index]
                if sign:
                    lower[axis] = max(lower[axis], section[1][axis])
                else:
                    upper[axis] = min(upper[axis], section[0][axis])
        if any(a > b for a, b in zip(lower, upper)):
            continue
        yz = tuple(min(max(v, lo), hi) for v, lo, hi in zip(base[1:], lower, upper))
        point = (base[0], *yz)
        if point in nodes:
            continue
        nodes[point] = tuple(0 if section is None else sum(
            1 << i for i, (axis, sign) in enumerate(BOX_SIDES)
            if (yz[axis] >= section[1][axis] if sign else yz[axis] <= section[0][axis])
        ) for section in sections)
    return tuple(nodes.items())


def _switching_station_paths(start, finish, layers):
    """Bounded layered search. Keep two labels per point: static-compatible and switched."""
    count = len(layers[0][0][1]) if layers and layers[0] else 0
    frontier = ((start, (0,)*count, (15,)*count, False, 0., (start,)),)
    for layer in layers:
        following = []
        for point, sides in layer:
            best = {}
            for old, old_sides, common, switched, cost, path in frontier:
                # If both ends are inside the axial span, the edge must retain
                # a common side. A corner node can serve both incoming and outgoing sides.
                if any(a and b and not a & b for a, b in zip(old_sides, sides)):
                    continue
                shared = tuple(a & b if b else a for a, b in zip(common, sides))
                changed = switched or not all(shared)
                length = cost + math.dist(old, point)
                if changed not in best or length < best[changed][0]:
                    best[changed] = length, shared, path
            following.extend((point, sides, shared, changed, length, (*path, point))
                             for changed, (length, shared, path) in best.items())
        if not following:
            return ()
        frontier = following
    paths = [(cost+math.dist(point, finish), (*path, finish))
             for point, _, _, switched, cost, path in frontier if switched]
    return tuple(sorted(paths, key=lambda row: row[0])[:MAX_SWITCHING_PROFILES])


def _oriented_profiles_in_frame(controls, boxes, pad):
    active = tuple((corners, min(p[0] for p in corners), max(p[0] for p in corners)) for corners in boxes)
    edges = sorted({p[0]+sign*pad for corners, _, _ in active for p in corners for sign in (-1., 1.)})
    xs = sorted(set(edges) | {a+(b-a)/2. for a, b in zip(edges, edges[1:])})
    stations = {}
    for x in xs:
        t = _curve_fraction_at(controls, x)
        sections = tuple(_section_bounds(corners, x, pad, lo, hi) if lo-pad <= x <= hi+pad else None
                         for corners, lo, hi in active)
        stations[t] = (_curve_sample(controls, t), sections)
    profiles = {}
    start, finish = controls[0], controls[-1]

    def offsets(path):
        return tuple((t, (0., y-base[1], z-base[2]))
                     for (t, (base, _)), (_, y, z) in zip(stations.items(), path[1:-1]))

    if len(stations) < 2:
        return ()
    xs = (start[0], *(base[0] for base, _ in stations.values()), finish[0])
    if any(a >= b for a, b in zip(xs, xs[1:])):
        return ()
    for sides in product(BOX_SIDES, repeat=len(boxes)):
        greedy, limits = [start], [None]
        for t, (base, sections) in stations.items():
            lower, upper = [-math.inf]*2, [math.inf]*2
            for (axis, sign), section in zip(sides, sections):
                if section is None:
                    continue
                if sign == 0:
                    upper[axis] = min(upper[axis], section[0][axis])
                else:
                    lower[axis] = max(lower[axis], section[1][axis])
            if any(lo > hi for lo, hi in zip(lower, upper)):
                break  # Opposite side requirements overlap at this station.
            greedy.append((base[0], *(min(max(v, lo), hi) for v, lo, hi in zip(base[1:], lower, upper))))
            limits.append((lower, upper))
        else:
            path = _shorten_station_path((*greedy, finish), (*limits, None))
            profiles[offsets(path)] = math.fsum(math.dist(a, b) for a, b in zip(path, path[1:]))
    best_fixed = min(profiles.values(), default=math.inf)
    layers = tuple(_station_nodes(base, sections) for base, sections in stations.values())
    switching = set()
    for length, path in _switching_station_paths(start, finish, layers):
        if length + 1e-9 < best_fixed:
            profile = offsets(path)
            if profile not in profiles:
                profiles[profile] = length
                switching.add(profile)
    ranked = tuple(sorted(profiles, key=profiles.__getitem__)[:16])
    return tuple((p, profiles[p], p in switching) for p in ranked)


def _lateral_frame_angles(boxes):
    """At most three new frames: diagonal and one projected mesh-edge axis per box."""
    period = math.pi/2.
    angles = [0., math.pi/4.]
    for box in boxes:
        vectors = tuple((box[i][1]-box[0][1], box[i][2]-box[0][2]) for i in (1, 2, 4))
        y, z = max(vectors, key=lambda v: math.hypot(*v))
        if math.hypot(y, z) <= 1e-9:
            continue
        angle = math.atan2(z, y) % period
        if all(min(abs(angle-a), period-abs(angle-a)) > 1e-9 for a in angles):
            angles.append(angle)
    return tuple(angles)


def _oriented_profiles(controls, boxes, pad):
    original = _oriented_profiles_in_frame(controls, boxes, pad)
    best_original = original[0][1] if original else math.inf
    used = {p for p, _, _ in original}
    rotated = []
    angles = _lateral_frame_angles(boxes)[1:]
    for angle in angles:
        c, s = math.cos(angle), math.sin(angle)

        def into_frame(p):
            x, y, z = p
            return x, c*y+s*z, -s*y+c*z

        rotated_controls = tuple(map(into_frame, controls))
        rotated_boxes = tuple(tuple(map(into_frame, box)) for box in boxes)
        for profile, length, switched in _oriented_profiles_in_frame(rotated_controls, rotated_boxes, pad):
            if length + 1e-9 >= best_original:
                break
            restored = tuple((t, (0., c*y-s*z, s*y+c*z)) for t, (_, y, z) in profile)
            if restored not in used:
                used.add(restored)
                rotated.append((restored, length, switched, angle))
    extra = sorted(rotated, key=lambda row: row[1])[:MAX_ROTATED_PROFILES]
    base = [(p, length, switched, 0.) for p, length, switched in original]
    ranked = sorted(base + extra, key=lambda row: row[1])[:16]
    return (tuple(row[0] for row in ranked),
            dict(switching_profile_count=sum(row[2] for row in ranked),
                 rotated_frame_profile_count=sum(row[3] != 0. for row in ranked),
                 rotated_frame_angles_degrees=tuple(math.degrees(a) for a in angles)))


def head_target_bounds_profiles(*, target_center_cm, target_forward, axial_prefix_cm,
                                max_section_length_cm, padding_cm, obstacle_bounds_cm=None, obstacle_corners_cm=None,
                                approach_length_cm=None, report=None):
    """Seed up to 16 detours from up to two boxes; never certify clearance."""
    center = _vector(target_center_cm, 'target head center')
    direction = _vector(target_forward, 'target head direction')
    axial = _number(axial_prefix_cm, 'axial prefix')
    cap = _number(max_section_length_cm, 'section length limit')
    pad = _number(padding_cm, 'bounds pad')
    if axial <= 0 or cap <= 0 or pad <= 0 or abs(math.hypot(*direction)-1.) > 1e-9:
        raise ValueError('Invalid bounds seed geometry')
    oriented = None
    if obstacle_corners_cm is not None:
        if (obstacle_bounds_cm is not None or not isinstance(obstacle_corners_cm, (list, tuple))
                or any(not isinstance(box, (list, tuple)) or len(box) != 8 for box in obstacle_corners_cm)
                or not 1 <= len(obstacle_corners_cm) <= 2):
            raise ValueError('Supply one or two ordered eight-corner boxes instead of AABBs')
        oriented = tuple(tuple(_vector(p, 'obstacle corner') for p in box) for box in obstacle_corners_cm)
        obstacle_bounds_cm = tuple(_corner_bounds(box) for box in oriented)
    if not isinstance(obstacle_bounds_cm, (tuple, list)) or not 1 <= len(obstacle_bounds_cm) <= 2:
        raise ValueError('Supply one or two obstacle bounds')
    approach = _approach_length(approach_length_cm, cap)
    controls = _curve_controls(center, direction, axial, cap, approach)
    window = (controls[0][0], controls[-1][0]) if controls is not None else None
    decisions = []

    def finish(reason, profiles=(), **extra):
        if report is not None:
            report(dict(reason=reason, window_x_cm=window, padding_cm=pad, approach_length_cm=approach,
                        obstacles=tuple(decisions), profile_count=len(profiles), **extra))
        return profiles

    slabs, active_boxes = [], []
    crosses_boundary = False
    for i, (lower, upper) in enumerate(obstacle_bounds_cm):
        lo, hi = _vector(lower, 'bounds minimum'), _vector(upper, 'bounds maximum')
        if any(x > y for x,y in zip(lo,hi)):
            raise ValueError('Reversed obstacle bounds')
        padded_lo, padded_hi = tuple(x-pad for x in lo), tuple(x+pad for x in hi)
        if window is None:
            decision = 'no_curve_window'
        elif padded_hi[0] <= window[0] or padded_lo[0] >= window[1]:
            decision = 'outside_curve_window'
        elif not window[0] < padded_lo[0] < padded_hi[0] < window[1]:
            decision = 'intersects_fixed_span_boundary'
            crosses_boundary = True
        else:
            decision = 'inside_curve_window'
            slabs.append((padded_lo, padded_hi))
            if oriented is not None:
                active_boxes.append(oriented[i])
        decisions.append(dict(bounds_cm=(lo, hi), padded_bounds_cm=(padded_lo, padded_hi), decision=decision))
    if window is None:
        return finish('no_curve_window')
    if crosses_boundary:
        return finish('intersects_fixed_span_boundary')
    if not slabs:
        return finish('no_obstacle_inside_curve_window')
    if oriented is not None:
        profiles, frame_report = _oriented_profiles(controls, active_boxes, pad)
        return finish('profiles_generated' if profiles else 'no_oriented_profiles', profiles, **frame_report)
    merged = []
    for lo, hi in sorted(slabs):
        if merged and lo[0] <= merged[-1][1][0]:
            a,b = merged.pop()
            lo,hi = tuple(map(min, zip(lo,a))), tuple(map(max, zip(hi,b)))
        merged.append((lo,hi))

    choices = []
    for lo,hi in merged:
        entry, exit = _curve_fraction_at(controls, lo[0]), _curve_fraction_at(controls, hi[0])
        if not 0. < entry < exit < 1.:
            return finish('invalid_knot_fractions')
        options = []
        for axis, face in ((1,lo[1]), (1,hi[1]), (2,lo[2]), (2,hi[2])):
            options.append(tuple((t, tuple(face-_curve_sample(controls, t)[j] if j == axis else 0.
                                          for j in range(3))) for t in (entry, exit)))
        choices.append(options)
    profiles = [tuple(knot for pair in combination for knot in pair) for combination in product(*choices)] if choices else []
    return finish('profiles_generated', tuple(sorted(profiles, key=lambda p: math.fsum(math.hypot(*v) for _,v in p))))


def _approach_length(value, cap):
    length = cap if value is None else _number(value, 'straight approach length')
    if not cap/4. <= length <= cap:
        raise ValueError('Straight approach length must be between one quarter and one section limit')
    return length


def head_target_bounds_detours(*, target_center_cm, target_forward, axial_prefix_cm,
                               max_section_length_cm, padding_cm, obstacle_bounds_cm=None,
                               obstacle_corners_cm=None, report=None):
    """Pair profiles with their approach; try at most one shorter approach, without clipping slabs."""
    geometry = dict(target_center_cm=target_center_cm, target_forward=target_forward,
                    axial_prefix_cm=axial_prefix_cm, max_section_length_cm=max_section_length_cm,
                    obstacle_bounds_cm=obstacle_bounds_cm, obstacle_corners_cm=obstacle_corners_cm,
                    padding_cm=padding_cm)
    reports = []

    def capture(data):
        reports.append(data)
        if report is not None:
            report(data)

    profiles = head_target_bounds_profiles(**geometry, report=capture)
    first = reports[0]
    cap = first['approach_length_cm']
    if first['reason'] != 'intersects_fixed_span_boundary':
        return tuple((cap, profile) for profile in profiles)
    start_x, finish_x = first['window_x_cm']
    boxes = tuple(row['padded_bounds_cm'] for row in first['obstacles'])
    if (not any(lo[0] < finish_x <= hi[0] for lo, hi in boxes)
            or any(lo[0] <= start_x < hi[0] for lo, hi in boxes)):
        return ()
    center_x = float(target_center_cm[0])
    direction_x = float(target_forward[0])
    min_length = cap/4.
    furthest_x = center_x-min_length*direction_x
    right = max(hi[0] for lo, hi in boxes if start_x < lo[0] < finish_x)
    # Keep advancing through overlapping slabs, but stop before the next disjoint one.
    for lo, hi in sorted(boxes):
        if lo[0] <= right:
            right = max(right, hi[0])
        else:
            furthest_x = min(furthest_x, lo[0])
            break
    if right >= furthest_x:
        return ()
    approach = (center_x-(right+(furthest_x-right)/2.))/direction_x
    if not min_length <= approach < cap:
        return ()
    profiles = head_target_bounds_profiles(**geometry, approach_length_cm=approach, report=capture)
    return tuple((approach, profile) for profile in profiles)


def propose_head_target_track(*, point_count, max_section_length_cm, target_center_cm,
                              target_forward, axial_prefix_cm,
                              lateral_offset_cm=(0., 0., 0.),
                              detour_peak_fraction=.5,
                              detour_offsets_cm=None,
                              detour_profile=None,
                              linear_detour_profile=False,
                              approach_length_cm=None,
                              max_joint_bend_degrees=MODEL_MAX_JOINT_BEND_DEGREES,
                              report_rejection=None):
    """Build one outward candidate from a seated leg, not a clearance result.

    All vectors are in LegRoot space. The last straight span makes the head
    point along the target axis through the chain, not via a separate rotation.
    Roll about that axis is unconstrained. None means this family did not fit;
    an out-of-reach center raises HeadTargetDistanceError before planning.
    """
    def reject(reason, **details):
        if report_rejection is not None:
            report_rejection(reason, details)
        return None

    n = point_count
    if type(n) is not int or not 2 <= n <= MAX_CANDIDATE_POSES:
        raise ValueError('Invalid point count')
    pose_count = 1 + 4*(n-1)
    if pose_count > MAX_CANDIDATE_POSES or pose_count*n > MAX_CANDIDATE_POINTS:
        raise ValueError('Target candidate exceeds the Blueprint track budget')
    cap = _number(max_section_length_cm, 'section length limit')
    axial = _number(axial_prefix_cm, 'axial prefix')
    limit = _number(max_joint_bend_degrees, 'joint bend limit')
    center = _vector(target_center_cm, 'target head center')
    direction = _vector(target_forward, 'target head direction')
    offset = _vector(lateral_offset_cm, 'target detour offset')
    peak = _number(detour_peak_fraction, 'detour peak fraction')
    if not .15 <= peak <= .85:
        raise ValueError('Detour peak fraction must be in [0.15, 0.85]')
    knots = None
    if detour_offsets_cm is not None:
        if (any(offset) or peak != .5 or not isinstance(detour_offsets_cm, (tuple, list))
                or len(detour_offsets_cm) != 2):
            raise ValueError('Two-knot detours require exactly two offsets and no single-peak settings')
        knots = tuple(_vector(v, 'detour knot offset') for v in detour_offsets_cm)
        if any(v[0] != 0. for v in knots):
            raise ValueError('Detour knot offsets must be lateral in LegRoot space')
    profile = None
    if type(linear_detour_profile) is not bool or (linear_detour_profile and detour_profile is None):
        raise ValueError('A linear detour must supply profile knots')
    if detour_profile is not None:
        if (knots is not None or any(offset) or peak != .5
                or not isinstance(detour_profile, (tuple, list))
                or not 2 <= len(detour_profile) <= MAX_BOUNDS_PROFILE_KNOTS):
            raise ValueError('Bounds profiles require 2–63 knots and no other detour settings')
        profile = ((0., SOCKET_ORIGIN), *tuple((_number(t, 'detour knot fraction'),
                    _vector(v, 'detour knot offset')) for t,v in detour_profile), (1., SOCKET_ORIGIN))
        if any(v[0] != 0. for _,v in profile) or any(a[0] >= b[0] for a,b in zip(profile, profile[1:])):
            raise ValueError('Expected ordered lateral bounds knots')
    norm = math.hypot(*direction)
    reach = (n-1)*cap
    if axial <= 0. or cap <= 0. or not math.isfinite(reach):
        raise ValueError('Expected positive finite section and axial limits')
    approach = _approach_length(approach_length_cm, cap)
    if not 0. <= limit <= MODEL_MAX_JOINT_BEND_DEGREES:
        raise ValueError('Target bend limit must be in [0, 178] degrees')
    if abs(norm-1.) > 1e-9:
        raise ValueError('Expected an explicit unit target direction')
    if math.hypot(*center) > reach:
        raise HeadTargetDistanceError('Target center exceeds the leg reach')
    if center[0] <= axial or direction[0] <= 0.:
        return reject('target_not_outward', target_x_cm=center[0], axial_cm=axial, forward_x=direction[0])
    controls = _curve_controls(center, direction, axial, cap, approach)
    if controls is None:
        return reject('no_curve_window', start_x_cm=axial, end_x_cm=center[0]-approach*direction[0],
                      minimum_axial_cm=cap/4.)
    start, _, _, finish = controls
    samples = []
    # The oriented optimizer measures the actual chords between stations.
    # Do not insert a smooth offset curve that changes that measured length.
    parameters = set() if linear_detour_profile else {i/32. for i in range(1, 32)}
    if any(offset):
        parameters.add(peak)
    if knots is not None:
        parameters.update(DETOUR_KNOT_FRACTIONS)
    linear_offsets = dict(profile[1:-1]) if linear_detour_profile else {}
    if profile is not None:
        parameters.update(t for t,_ in profile[1:-1])
    for t in sorted(parameters):
        base = _curve_sample(controls, t)
        if linear_detour_profile:
            samples.append(tuple(x+h for x, h in zip(base, linear_offsets[t])))
            continue
        # Both branches meet at unit height with zero slope. The departure
        # and final spans stay unchanged even when the bump peaks earlier.
        phase = t if peak == .5 else (.5*t/peak if t <= peak else .5 + .5*(t-peak)/(1.-peak))
        lateral = (_two_knot_offset(t, *knots) if knots is not None
                   else tuple(math.sin(math.pi*phase)**2 * h for h in offset))
        if profile is not None:
            lateral = _profile_offset(profile, t)
        samples.append(tuple(x+h for x,h in zip(base, lateral)))
    guide = (SOCKET_ORIGIN, start, *samples, finish, center)
    for i, (a, b) in enumerate(zip(guide, guide[1:])):
        if a[0] >= b[0]:
            return reject('guide_x_not_increasing', segment=i, x_cm=(a[0], b[0]))
    track = build_guide_track(guide, n, cap, limit, pin_final_span=approach < cap,
                              report_rejection=report_rejection)
    if track is None:
        return None
    tail = tuple(b-a for a,b in zip(track.points[n-2], track.points[n-1]))
    length = math.hypot(*tail)
    if track.points[n-1] != center:
        return reject('target_center_mismatch', expected_cm=center, actual_cm=track.points[n-1])
    if length == 0.:
        return reject('zero_final_section')
    axis_error = math.dist(tuple(v/length for v in tail), direction)
    if axis_error > 1e-9:
        return reject('target_axis_mismatch', unit_axis_delta=axis_error, max_delta=1e-9)
    return track
