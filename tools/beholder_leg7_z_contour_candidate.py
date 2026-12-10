"""Geometry reference for porting the small native Z search to Blueprint."""
from dataclasses import dataclass
import math

from beholder_point_chain import _number, _vector
from beholder_point_chain_blueprint_track import (
    BlueprintRetractionTrack, MAX_CANDIDATE_POINTS, MAX_CANDIDATE_POSES, SOCKET_ORIGIN,
)
from beholder_point_chain_extension_search import MODEL_MAX_JOINT_BEND_DEGREES
from beholder_point_chain_guide_track import build_guide_track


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
