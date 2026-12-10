"""Bounded, read-only candidate search for extension from a seated socket.

Not a complete 3D planner. The current search varies lateral offset and plane
for a radial target; the caller supplies a live, read-only Blueprint preflight.
Selection is not permission to apply a pose.
"""
from bisect import bisect_right
from dataclasses import dataclass
import math

from beholder_point_chain import _number, _vector
from beholder_point_chain_blueprint_track import (
    BlueprintRetractionTrack, MAX_CANDIDATE_POINTS, MAX_CANDIDATE_POSES,
    SOCKET_ORIGIN, require_track_bend_limit,
)

# Angle between co-directed section axes: straight is 0 degrees.
MODEL_MAX_JOINT_BEND_DEGREES = 178.0


@dataclass(frozen=True)
class ExtensionSearchResult:
    status: str
    track: BlueprintRetractionTrack | None
    attempts: tuple[tuple[tuple[float, float], tuple[bool, int, int] | None], ...]


def prepare_extension_return(track, *, last_verified_pose_index, current_points):
    """Slice the traversed portion from the actual pose back to the socket.

    Index provenance stays with the executor: pass its last accepted and
    verified cursor, not the attempted cursor. The result is a candidate for
    fresh forward preflight at index 0; this function never checks clearance
    or moves the leg. None means the leg is already seated.
    """
    if not isinstance(track, BlueprintRetractionTrack):
        raise ValueError('Expected the original extension track')
    n, count = track.point_count, track.pose_count
    index = last_verified_pose_index
    if (type(n) is not int or not 2 <= n <= MAX_CANDIDATE_POINTS
            or type(count) is not int or not 2 <= count <= MAX_CANDIDATE_POSES
            or not isinstance(track.points, tuple) or len(track.points) != n * count
            or len(track.points) > MAX_CANDIDATE_POINTS
            or type(index) is not int or not 0 <= index < count):
        raise ValueError('Invalid extension track or verified cursor')
    if not isinstance(current_points, (tuple, list)) or len(current_points) != n:
        raise ValueError('Expected the complete published leg pose')
    live = tuple(_vector(p, 'published leg point') for p in current_points)
    points = tuple(_vector(p, 'return track point') for p in track.points[index*n:])
    if live != points[:n]:
        raise ValueError('Published leg points do not match the verified cursor')
    if points[-n:] != (SOCKET_ORIGIN,)*n or any(p != SOCKET_ORIGIN for p in points[::n]):
        raise ValueError('Return track must end seated and keep its root fixed')
    if index == count-1:
        return None
    return BlueprintRetractionTrack(points, n, count-index)


def _guide(goal, axial, dy, dz):
    endpoint = (goal, 0., 0.)
    if dy == dz == 0.:
        return SOCKET_ORIGIN, endpoint
    # The first span leaves the socket axially. Both ends of the bump have
    # zero analytical slope; this polyline only approximates that smooth guide.
    tail = []
    for k in range(1, 20):
        t = k / 20.
        bump = math.sin(math.pi * t)**2
        tail.append((axial + (goal - axial) * t, dy * bump, dz * bump))
    return (SOCKET_ORIGIN, (axial, 0., 0.), *tail, endpoint)


def _track(guide, n, length_cap, bend_limit):
    arc = [0.]
    for a, b in zip(guide, guide[1:]):
        arc.append(arc[-1] + math.dist(a, b))
    total = arc[-1]
    divisions = 4 * (n-1)
    if total > (n-1) * length_cap or not all(a < b for a, b in zip(arc, arc[1:])):
        return None

    def sample(tick):
        if tick == 0:
            return SOCKET_ORIGIN
        if tick == divisions:
            return guide[-1]
        distance = (total / divisions) * tick
        i = bisect_right(arc, distance) - 1
        if not 0 <= i < len(guide)-1:
            raise ValueError('Guide samples cannot be resolved at this scale')
        f = (distance - arc[i]) / (arc[i+1] - arc[i])
        return tuple(a + (b-a)*f for a, b in zip(guide[i], guide[i+1]))

    samples = tuple(sample(t) for t in range(divisions+1))
    if not all(a[0] < b[0] for a, b in zip(samples, samples[1:])):
        return None
    if samples[1][1:] != (0., 0.):
        return None  # First nonzero pose must face radially outward.
    poses = tuple(tuple(samples[max(0, 4*i-k)] for i in range(n)) for k in range(divisions+1))
    if any(math.dist(a, b) > length_cap for layout in poses for a, b in zip(layout, layout[1:])):
        return None
    track = BlueprintRetractionTrack(tuple(p for layout in poses for p in layout), n, len(poses))
    try:
        require_track_bend_limit(track, bend_limit)
    except ValueError:
        return None
    return track


def search_extension(*, point_count, max_section_length_cm, goal_x_cm, axial_prefix_cm,
                     lateral_offsets_cm, max_preflights, preflight,
                     max_joint_bend_degrees=MODEL_MAX_JOINT_BEND_DEGREES):
    """Try straight, then small-to-large offsets on ±Y/±Z after confirmed overlap.

    ``preflight(track)`` must check the entire reverse route in the same seated
    world snapshot and return ``(Passed, FailureStage, UnconfirmedFromIndex)``.
    Attempts log ``None`` for geometry rejections (no query). Exhaustion means
    no route was found in this family/budget, never that no route exists.
    """
    n = point_count
    if type(n) is not int or not 2 <= n <= MAX_CANDIDATE_POINTS:
        raise ValueError('Expected an integer point count within the preflight budget')
    waypoint_count = 1 + 4*(n-1)
    if waypoint_count > MAX_CANDIDATE_POSES or waypoint_count*n > MAX_CANDIDATE_POINTS:
        raise ValueError('Point count exceeds the full-track preflight budget')
    cap = _number(max_section_length_cm, 'section length limit')
    goal = _number(goal_x_cm, 'radial target')
    axial = _number(axial_prefix_cm, 'axial prefix')
    bend = _number(max_joint_bend_degrees, 'joint bend limit')
    reach = (n-1)*cap
    if not math.isfinite(reach) or cap <= 0. or not 0. < axial < goal:
        raise ValueError('Invalid radial target, axial prefix, or geometry limits')
    if not 0. <= bend <= MODEL_MAX_JOINT_BEND_DEGREES:
        raise ValueError('Joint bend limit must be in [0, 178] degrees for the model')
    if not isinstance(lateral_offsets_cm, (tuple, list)) or len(lateral_offsets_cm) > 8:
        raise ValueError('Supply up to eight offset magnitudes')
    offsets = tuple(_number(d, 'lateral offset') for d in lateral_offsets_cm)
    if any(not 0. < d <= goal for d in offsets) or any(a >= b for a, b in zip(offsets, offsets[1:])):
        raise ValueError('Offsets must be positive, strictly increasing, and no larger than the target distance')
    if type(max_preflights) is not int or not 1 <= max_preflights <= 33 or not callable(preflight):
        raise ValueError('Expected a bounded preflight budget and callable')
    if goal > reach:
        return ExtensionSearchResult('distance_unreachable', None, ())

    variants = [(0., 0.)]
    for d in offsets:
        variants.extend(((d, 0.), (-d, 0.), (0., d), (0., -d)))
    attempts = []
    queried = 0
    for offset in variants:
        if queried == max_preflights:
            return ExtensionSearchResult('budget_exhausted', None, tuple(attempts))
        track = _track(_guide(goal, axial, *offset), n, cap, bend)
        if track is None:
            attempts.append((offset, None))
            if offset == (0., 0.):
                return ExtensionSearchResult('straight_geometry_unconfirmed', None, tuple(attempts))
            continue
        result = preflight(track)
        queried += 1
        if (not isinstance(result, tuple) or len(result) != 3 or type(result[0]) is not bool
                or type(result[1]) is not int or type(result[2]) is not int):
            raise ValueError('Ambiguous preflight result')
        attempts.append((offset, result))
        if result == (True, 0, -1):
            return ExtensionSearchResult('selected', track, tuple(attempts))
        if not (result[0] is False and result[1] == 6 and 1 <= result[2] < track.pose_count):
            return ExtensionSearchResult('preflight_unconfirmed', None, tuple(attempts))
    return ExtensionSearchResult('candidates_exhausted', None, tuple(attempts))
