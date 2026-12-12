"""Geometry reference for porting the small native Z search to Blueprint."""
from dataclasses import dataclass
import math

from beholder_point_chain import _number, _vector
from beholder_point_chain_blueprint_track import (
    BlueprintRetractionTrack, MAX_CANDIDATE_POINTS, MAX_CANDIDATE_POSES, SOCKET_ORIGIN,
    require_track_bend_limit,
)
from beholder_point_chain_extension_search import MODEL_MAX_JOINT_BEND_DEGREES
from beholder_point_chain_guide_track import build_guide_track


NATIVE_Z_PREFLIGHT_POINTS = 512


@dataclass(frozen=True)
class ZContourCandidates:
    status: str
    tracks: tuple[BlueprintRetractionTrack, ...] = ()


def build_z_contour_candidates(*, point_count, section_limit_cm, target_center_cm, target_forward,
                               max_joint_bend_degrees):
    """Build at most nine tracks from the socket, in deterministic order.

    Inputs and outputs are LegRoot-local. No obstacles are queried here;
    the caller still needs live reverse preflight and the per-step gate.
    """
    n = point_count
    if type(n) is not int or not 3 <= n <= MAX_CANDIDATE_POINTS:
        raise ValueError('Expected a point count of at least three within the track budget')
    poses = 1 + 4*(n-1)
    if poses > MAX_CANDIDATE_POSES or n*poses > MAX_CANDIDATE_POINTS:
        raise ValueError('Native Z candidate exceeds the track budget')
    cap = _number(section_limit_cm, 'section limit')
    bend = _number(max_joint_bend_degrees, 'joint bend limit')
    center = _vector(target_center_cm, 'contour center')
    forward = _vector(target_forward, 'contour forward')
    reach = (n-1)*cap
    if cap <= 0. or not math.isfinite(reach) or not 0. <= bend <= MODEL_MAX_JOINT_BEND_DEGREES:
        raise ValueError('Invalid native Z geometry limits')
    if abs(math.hypot(*forward)-1.) > 1e-9:
        raise ValueError('Expected an explicit unit direction')
    if math.hypot(*center) > reach:
        return ZContourCandidates('distance_unreachable')

    start = (cap, 0., 0.)
    finish = tuple(x-cap*d for x, d in zip(center, forward))
    if forward[0] <= 0. or finish[0] <= start[0]:
        return ZContourCandidates('no_outward_guide_window')
    middle = tuple(a+(b-a)*.5 for a, b in zip(start, finish))
    # Four straight guide spans; at most two offset magnitudes on ±Y/±Z.
    offsets = ((0., 0., 0.), *((0., d*dy, d*dz) for d in (cap*.6, cap*1.2)
                               for dy, dz in ((1., 0.), (-1., 0.), (0., 1.), (0., -1.))))
    tracks = []
    for offset in offsets:
        waypoint = tuple(x+d for x, d in zip(middle, offset))
        track = build_guide_track((SOCKET_ORIGIN, start, waypoint, finish, center), n, cap, bend)
        if track is None:
            continue
        tail = tuple(b-a for a, b in zip(track.points[n-2], track.points[n-1]))
        length = math.hypot(*tail)
        if (track.points[n-1] == center and length > 0.
                and math.dist(tuple(x/length for x in tail), forward) <= 1e-9):
            tracks.append(track)
    return ZContourCandidates('candidates_ready' if tracks else 'no_feasible_geometry', tuple(tracks))


def build_z_retarget_candidates(*, current_points, point_count, section_limit_cm,
                                target_center_cm, target_forward, max_joint_bend_degrees):
    """Join the live pose to possible goal poses without visiting the socket.

    The existing generator supplies goal poses only. Returned tracks run from
    goal to live pose in storage order, so reverse preflight starts at the last
    index. No clearance is queried and no pose is applied here.
    """
    n = point_count
    if type(n) is not int or not 3 <= n <= 11 or n*(1+4*(n-1)) > NATIVE_Z_PREFLIGHT_POINTS:
        raise ValueError('Unsupported point count for the native Z preflight budget')
    if not isinstance(current_points, (tuple, list)) or len(current_points) != n:
        raise ValueError('Expected all published leg points')
    live = tuple(_vector(p, 'published leg point') for p in current_points)
    cap = _number(section_limit_cm, 'section limit')
    bend = _number(max_joint_bend_degrees, 'joint bend limit')
    center = _vector(target_center_cm, 'contour center')
    forward = _vector(target_forward, 'contour forward')
    if cap <= 0. or not math.isfinite((n-1)*cap) or not 0. <= bend <= MODEL_MAX_JOINT_BEND_DEGREES:
        raise ValueError('Invalid native Z geometry limits')
    if abs(math.hypot(*forward)-1.) > 1e-9:
        raise ValueError('Expected an explicit unit direction')
    if math.hypot(*center) > (n-1)*cap:
        return ZContourCandidates('distance_unreachable')
    if live[0] != SOCKET_ORIGIN or any(math.dist(a, b) > cap for a, b in zip(live, live[1:])):
        raise ValueError('Published pose does not satisfy the fixed root and section limits')
    seated = live == (SOCKET_ORIGIN,)*n
    if not seated and live[-2] == live[-1]:
        raise ValueError('Last section is collapsed outside the socket')
    if not seated and live[-1] == center:
        tail = tuple(b-a for a, b in zip(live[-2], live[-1]))
        if math.dist(tuple(v/math.hypot(*tail) for v in tail), forward) <= 1e-9:
            return ZContourCandidates('already_at_target')

    goals = build_z_contour_candidates(point_count=n, section_limit_cm=cap, target_center_cm=center,
                                       target_forward=forward, max_joint_bend_degrees=bend)
    if seated or not goals.tracks:
        return goals

    steps = 4*(n-1)
    tracks = []
    seen = set()
    for goal_track in goals.tracks:
        goal = goal_track.points[:n]
        if goal in seen:
            continue
        seen.add(goal)
        frames = [goal]
        for k in range(1, steps):
            alpha = k/steps
            frames.append(tuple(tuple(a+(b-a)*alpha for a, b in zip(p, q))
                                for p, q in zip(goal, live)))
        frames.append(live)
        if any(pose[-2] == pose[-1] or any(math.dist(a, b) > cap for a, b in zip(pose, pose[1:]))
               for pose in frames):
            continue
        # The norm of a linearly interpolated section is bounded by the
        # larger endpoint length. The bend guard also checks axis changes
        # between packed poses, including reversals that hide collapse.
        track = BlueprintRetractionTrack(tuple(p for pose in frames for p in pose), n, len(frames))
        try:
            require_track_bend_limit(track, bend)
        except ValueError:
            continue
        tracks.append(track)
    return ZContourCandidates('candidates_ready' if tracks else 'no_feasible_transition', tuple(tracks))
