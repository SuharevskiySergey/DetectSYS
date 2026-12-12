"""Build Z candidates with an explicit lift, overhead traverse, and descent."""
import math

from beholder_leg7_z_contour_candidate import NATIVE_Z_PREFLIGHT_POINTS, ZContourCandidates
from beholder_point_chain import _cross, _dot, _number, _vector
from beholder_point_chain_blueprint_track import BlueprintRetractionTrack, SOCKET_ORIGIN, require_track_bend_limit
from beholder_point_chain_extension_search import MODEL_MAX_JOINT_BEND_DEGREES
from beholder_point_chain_guide_track import build_guide_track


def _plus(a, b, factor=1.):
    return tuple(x + factor*y for x, y in zip(a, b))


def _join_live(track, live, handoff, cap, bend):
    """Use the high part of the guide without inserting its seated pose."""
    n, last = track.point_count, track.pose_count-1
    if not 0 < handoff < last:
        return None
    join = track.points[handoff*n:(handoff+1)*n]
    packed = list(track.points[:(handoff+1)*n])
    for k in range(handoff+1, last):
        f = (k-handoff)/(last-handoff)
        packed.extend(_plus(p, _plus(q, p, -1.), f) for p, q in zip(join, live))
    packed.extend(live)
    for i in range(0, len(packed), n):
        pose = packed[i:i+n]
        if (pose[-1] == pose[-2] and pose != [SOCKET_ORIGIN]*n
                or any(math.dist(a, b) > cap for a, b in zip(pose, pose[1:]))):
            return None
    result = BlueprintRetractionTrack(tuple(packed), n, track.pose_count)
    try:
        require_track_bend_limit(result, bend)
    except ValueError:
        return None
    return result


def build_z_overhead_candidates(*, current_points, point_count, section_limit_cm, target_center_cm,
                                target_forward, world_up_local, obstacle_corners_local,
                                clearance_cm, max_joint_bend_degrees):
    """Use a snapshot of at most 16 obstacle bounds, each given by eight corners.

    Everything is in LegRoot-local length units, including clearance. Up is
    world up expressed in that frame, not local Z. The clearance is a guide
    offset, not proof: every returned track needs full live reverse preflight.
    At most two corridor heights and three live joins per height are generated.
    """
    n = point_count
    if type(n) is not int or not 3 <= n <= 11 or n*(1+4*(n-1)) > NATIVE_Z_PREFLIGHT_POINTS:
        raise ValueError('Point count outside the Z route budget')
    cap = _number(section_limit_cm, 'section limit')
    pad = _number(clearance_cm, 'overhead clearance')
    bend = _number(max_joint_bend_degrees, 'joint bend limit')
    reach = (n-1)*cap
    if cap <= 0. or not math.isfinite(reach) or pad <= 0. or not 0. <= bend <= MODEL_MAX_JOINT_BEND_DEGREES:
        raise ValueError('Invalid overhead geometry limits')
    center = _vector(target_center_cm, 'contour center')
    if math.hypot(*center) > reach:
        return ZContourCandidates('distance_unreachable')
    live = tuple(_vector(p, 'live point') for p in current_points)
    if (len(live) != n or live[0] != SOCKET_ORIGIN
            or any(math.dist(a, b) > cap for a, b in zip(live, live[1:]))):
        raise ValueError('Invalid live pose')
    seated = live == (SOCKET_ORIGIN,)*n
    if not seated and live[-1] == live[-2]:
        raise ValueError('Last section is collapsed outside the socket')
    up = _vector(world_up_local, 'world up')
    axis = _vector(target_forward, 'contour direction')
    if any(abs(math.hypot(*v)-1.) > 1e-9 for v in (up, axis)):
        raise ValueError('Expected unit directions')
    if not isinstance(obstacle_corners_local, (tuple, list)) or len(obstacle_corners_local) > 16:
        raise ValueError('Expected a bounded obstacle snapshot')

    departure = (.75*cap, 0., 0.)
    entry = _plus(center, axis, -.5*cap)
    delta = _plus(entry, departure, -1.)
    flat = _plus(delta, up, -_dot(delta, up))
    span = math.hypot(*flat)
    if not math.isfinite(span) or span <= 2.*pad:
        return ZContourCandidates('no_overhead_window')
    along = tuple(v/span for v in flat)
    across = _cross(up, along)

    intervals = []
    for raw in obstacle_corners_local:
        if not isinstance(raw, (tuple, list)) or len(raw) != 8:
            raise ValueError('Expected eight corners per obstacle bound')
        relative = tuple(_plus(_vector(p, 'obstacle corner'), departure, -1.) for p in raw)
        s = tuple(_dot(p, along) for p in relative)
        t = tuple(_dot(p, across) for p in relative)
        if min(t) <= pad and max(t) >= -pad and min(s)-pad < span and max(s)+pad > 0.:
            intervals.append((min(s)-pad, max(s)+pad, max(_dot(p, up) for p in relative)))
    if not intervals:
        return ZContourCandidates('no_overhead_obstacle')
    first = min(window[0] for window in intervals)
    last = max(window[1] for window in intervals)
    if not 0. < first < last < span:
        return ZContourCandidates('no_overhead_window')
    top = max(0., _dot(delta, up), *(window[2] for window in intervals)) + pad

    candidates = []
    for extra in (0., .15*cap):
        lift = _plus(_plus(departure, along, first), up, top+extra)
        descend = _plus(_plus(departure, along, last), up, top+extra)
        guide = (SOCKET_ORIGIN, departure, lift, descend, entry, center)
        if sum(math.dist(a, b) for a, b in zip(guide[:-2], guide[1:-1])) > (n-2)*cap:
            continue  # The last section owns only the final span.
        track = build_guide_track(guide, n, cap, bend, pin_final_span=True, require_increasing_x=False)
        if track is None:
            continue
        if seated:
            candidates.append(track)
            continue
        heads = tuple(track.points[(i+1)*n-1] for i in range(track.pose_count))
        # Prefer three distinct high poses nearest the entrance, middle and
        # exit of the plateau, rather than reusing the guide from the socket.
        handoffs = set()
        middle = _plus(lift, _plus(descend, lift, -1.), .5)
        for aim in (lift, middle, descend):
            h = min(range(1, track.pose_count-1), key=lambda i: math.dist(heads[i], aim))
            if h not in handoffs:
                handoffs.add(h)
                joined = _join_live(track, live, h, cap, bend)
                if joined is not None:
                    candidates.append(joined)
    return ZContourCandidates('candidates_ready' if candidates else 'no_feasible_overhead_geometry',
                              tuple(candidates))
