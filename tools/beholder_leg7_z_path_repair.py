"""Bounded, obstacle-guided repair of goal-to-live Z tracks. Never moves actors."""
from dataclasses import dataclass
import heapq
import math

from beholder_point_chain import _number, _vector
from beholder_point_chain_blueprint_track import BlueprintRetractionTrack, SOCKET_ORIGIN


@dataclass(frozen=True)
class ZPreflight:
    passed: bool
    stage: int
    edge: int  # Reverse playback checks edge -> edge - 1.
    part: int | None = None  # -1 is head, 0..N-2 is section, None is unknown.


@dataclass(frozen=True)
class ZPathRepair:
    status: str
    track: BlueprintRetractionTrack | None
    trials: int
    preflights: int
    best_rejection: ZPreflight | None


def _fits(points, n, cap):
    for i in range(0, len(points), n):
        pose = points[i:i+n]
        if pose[0] != SOCKET_ORIGIN or not all(math.dist(a, b) <= cap for a, b in zip(pose, pose[1:])):
            return False
        if pose[-2] == pose[-1] and any(p != SOCKET_ORIGIN for p in pose):
            return False
    return True


def _checked_reply(reply, n, poses):
    if (not isinstance(reply, ZPreflight) or type(reply.passed) is not bool
            or type(reply.stage) is not int or type(reply.edge) is not int
            or not 0 <= reply.stage <= 6 or reply.passed != (reply.stage == 0)):
        raise ValueError('Invalid Z preflight reply')
    stage, edge, part = reply.stage, reply.edge, reply.part
    if ((edge != -1 and not 1 <= edge < poses)
            or (stage in (0, 1, 2) and edge != -1)
            or (stage in (5, 6) and edge == -1)
            or (part is not None and (stage not in (4, 6) or edge == -1
                                      or type(part) is not int or not -1 <= part < n-1))):
        raise ValueError('Invalid Z preflight edge or part')
    return reply


def _detour(track, reply, cap, axis, amplitude, width):
    n = track.point_count
    center = reply.edge - .5
    focus = n-1 if reply.part in (None, -1) else reply.part + .5
    result = list(track.points)
    for i in range(1, track.pose_count-1):
        x = max(0., 1.-abs(i-center)/width)
        if not x:
            continue
        edge_fade = min(1., i/3., (track.pose_count-1-i)/3.)
        strength = cap * amplitude * x*x*(3.-2.*x) * edge_fade
        offset = i*n
        # Move coincident neighbors together. Never reopen exact-zero sections.
        j = 0
        while j < n:
            k = j+1
            p = track.points[offset+j]
            while k < n and track.points[offset+k] == p:
                k += 1
            if j:
                mid = (j+k-1)*.5
                weight = (mid/(n-1)) / (1.+abs(mid-focus)/max(1., (n-1)*.35))
                delta = strength*weight
                q = tuple(value + component*delta for value, component in zip(p, axis))
                result[offset+j:offset+k] = [q]*(k-j)
            j = k
    return BlueprintRetractionTrack(tuple(result), n, track.pose_count)


_AXES = ((0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1), (1, 0, 0), (-1, 0, 0))
_PROFILES = tuple((axis, amplitude, width)
                  for amplitude, width in ((.25, 6.), (.5, 9.), (.75, 13.)) for axis in _AXES)


def repair_z_path(seed, *, current_points, section_limit_cm, preflight, max_trials=48):
    """Run once per explicit request, against an unchanged live scene.

    ``preflight(track, start_index, True)`` must be read-only and check the
    actual live start, bends and whole-chain sweeps. It alone admits a route.
    Target reach is checked from the fixed root before trying any route.
    No contact filtering, map naming, pose application or automatic retry.
    ``max_trials`` counts the seed and every proposed deformation, even one
    rejected before collision queries. Failure is not a no-path proof.
    """
    if type(max_trials) is not int or not 1 <= max_trials <= 128 or not callable(preflight):
        raise ValueError('Expected an explicit preflight and finite search budget')
    cap = _number(section_limit_cm, 'section limit')
    if not isinstance(seed, BlueprintRetractionTrack):
        raise ValueError('Expected a packed reverse track')
    n, poses = seed.point_count, seed.pose_count
    if (type(n) is not int or type(poses) is not int or not 2 <= n <= 256 or not 2 <= poses <= 129
            or len(seed.points) != n*poses or n*poses > 512 or cap <= 0.):
        raise ValueError('Track or geometry outside the native preflight limits')
    reach = (n-1)*cap
    if not math.isfinite(reach):
        raise ValueError('Total reach must be finite')
    center = _vector(seed.points[n-1], 'goal center')
    if math.dist(SOCKET_ORIGIN, center) > reach:
        return ZPathRepair('distance_unreachable', None, 0, 0, None)

    points = tuple(_vector(p, 'path point') for p in seed.points)
    live = tuple(_vector(p, 'live point') for p in current_points)
    if points[-n:] != live or not _fits(points, n, cap):
        raise ValueError('Seed must obey section limits and start at the exact live pose')

    trial_count = preflight_count = serial = 0
    queue = []
    seen = set()
    best = None

    def enqueue(track, reply, variant, depth):
        nonlocal serial
        # Smaller reverse edge index means more of the route was confirmed.
        # At the same edge, balance new directions against accumulated edits.
        serial += 1
        heapq.heappush(queue, (reply.edge, variant+depth, serial, variant, depth, track, reply))

    def query(track, depth):
        nonlocal preflight_count, best
        seen.add(track.points)
        preflight_count += 1
        reply = _checked_reply(preflight(track, poses-1, True), n, poses)
        has_progress = reply.stage in (4, 6) and reply.edge != -1
        if not reply.passed and (best is None or (has_progress
                and (best.stage not in (4, 6) or best.edge == -1 or reply.edge < best.edge))):
            best = reply
        if has_progress:
            enqueue(track, reply, 0, depth)
        return reply

    seed = BlueprintRetractionTrack(points, n, poses)
    trial_count += 1
    reply = query(seed, 0)
    if reply.passed:
        return ZPathRepair('confirmed', seed, trial_count, preflight_count, None)
    # These codes mean the live request or its identity is invalid, not that
    # moving around an obstacle is called for.
    if reply.stage in (1, 2):
        return ZPathRepair('preflight_refused', None, trial_count, preflight_count, reply)

    while queue and trial_count < max_trials:
        _, _, _, variant, depth, parent, failure = heapq.heappop(queue)
        if variant+1 < len(_PROFILES):
            enqueue(parent, failure, variant+1, depth)
        track = _detour(parent, failure, cap, *_PROFILES[variant])
        trial_count += 1
        if track.points in seen:
            continue
        if not _fits(track.points, n, cap):
            seen.add(track.points)
            continue
        reply = query(track, depth+1)
        if reply.passed:
            return ZPathRepair('confirmed', track, trial_count, preflight_count, best)
        if reply.stage in (1, 2):
            return ZPathRepair('preflight_refused', None, trial_count, preflight_count, reply)

    return ZPathRepair('budget_exhausted' if queue else 'unconfirmed', None,
                       trial_count, preflight_count, best)
