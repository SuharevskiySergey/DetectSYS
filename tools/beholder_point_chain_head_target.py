"""Geometry-only candidate for matching a head target on the point-chain stand."""
import math

from beholder_point_chain import _number, _vector
from beholder_point_chain_blueprint_track import MAX_CANDIDATE_POINTS, MAX_CANDIDATE_POSES, SOCKET_ORIGIN
from beholder_point_chain_extension_search import MODEL_MAX_JOINT_BEND_DEGREES, _track


class HeadTargetDistanceError(ValueError):
    """The target center exceeds the sum of all maximum section lengths."""


def propose_head_target_track(*, point_count, max_section_length_cm, target_center_cm,
                              target_forward, axial_prefix_cm,
                              lateral_offset_cm=(0., 0., 0.),
                              max_joint_bend_degrees=MODEL_MAX_JOINT_BEND_DEGREES):
    """Build one outward candidate from a seated leg, not a clearance result.

    All vectors are in LegRoot space. The last straight span makes the head
    point along the target axis through the chain, not via a separate rotation.
    Roll about that axis is unconstrained. None means this family did not fit;
    an out-of-reach center raises HeadTargetDistanceError before planning.
    """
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
    norm = math.hypot(*direction)
    reach = (n-1)*cap
    if axial <= 0. or cap <= 0. or not math.isfinite(reach):
        raise ValueError('Expected positive finite section and axial limits')
    if not 0. <= limit <= MODEL_MAX_JOINT_BEND_DEGREES:
        raise ValueError('Target bend limit must be in [0, 178] degrees')
    if abs(norm-1.) > 1e-9:
        raise ValueError('Expected an explicit unit target direction')
    if math.hypot(*center) > reach:
        raise HeadTargetDistanceError('Target center exceeds the leg reach')
    if center[0] <= axial or direction[0] <= 0.:
        return None
    start = (axial, 0., 0.)
    finish = tuple(x-cap*d for x, d in zip(center, direction))
    width = finish[0]-start[0]
    if width <= 0. or axial < cap/4.:
        return None
    # Cubic Bezier between straight departure and straight final guide spans.
    control1 = (start[0]+width/3., 0., 0.)
    control2 = tuple(x-width/3.*d for x, d in zip(finish, direction))
    samples = []
    for i in range(1, 32):
        t = i/32.
        s = 1.-t
        bump = math.sin(math.pi*t)**2
        samples.append(tuple(s**3*a + 3*s*s*t*b + 3*s*t*t*c + t**3*d + bump*h
                             for a,b,c,d,h in zip(start, control1, control2, finish, offset)))
    guide = (SOCKET_ORIGIN, start, *samples, finish, center)
    if any(a[0] >= b[0] for a,b in zip(guide, guide[1:])):
        return None
    track = _track(guide, n, cap, limit)
    if track is None:
        return None
    tail = tuple(b-a for a,b in zip(track.points[n-2], track.points[n-1]))
    length = math.hypot(*tail)
    if (track.points[n-1] != center or length == 0.
            or math.dist(tuple(v/length for v in tail), direction) > 1e-9):
        return None
    return track
