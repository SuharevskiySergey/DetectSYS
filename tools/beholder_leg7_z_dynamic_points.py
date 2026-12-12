"""Generate alternative goal configurations around an obstructed physical section."""
import math

from beholder_point_chain import _number, _vector
from beholder_point_chain_blueprint_track import BlueprintRetractionTrack, SOCKET_ORIGIN, require_waypoint_bend_limit


def dynamic_goal_poses(goal, blocked_section, *, section_limit_cm, max_bend_degrees=178.):
    """Yield geometry candidates for ZCriticalPoseSearch; collision admission belongs to the caller.

    The goal is a complete, already target-aligned LegRoot-local pose. Only a
    neighborhood of the obstructed segment moves. Preserve coincidence groups
    and pin the root and both endpoints of the final section exactly.
    """
    pose = tuple(_vector(p, 'goal point') for p in goal)
    n = len(pose)
    cap = _number(section_limit_cm, 'section limit')
    bend = _number(max_bend_degrees, 'bend limit')
    if (not 2 <= n <= 256 or type(blocked_section) is not int or not 0 <= blocked_section < n-1
            or cap <= 0. or not 0. <= bend <= 178. or pose[0] != SOCKET_ORIGIN
            or not all(math.dist(a, b) <= cap for a, b in zip(pose, pose[1:]))):
        raise ValueError('Invalid fixed-root geometry or blocked section')
    if pose[-1] == pose[-2]:
        return
    # The obstructed pair is displaced together, with two asymmetric profiles
    # to allow its upstream or downstream neighbor to give way first.
    seen = {pose}
    for radius in (.4, .2, .65):
        for axis in ((0,0,-1), (0,0,1), (0,1,0), (0,-1,0), (1,0,0), (-1,0,0)):
            for left, right in ((.6, 1.), (1., .6)):
                points = list(pose)
                j = 0
                while j < n:
                    k = j+1
                    while k < n and pose[k] == pose[j]:
                        k += 1
                    if j > 0 and k <= n-2:
                        weight = max((left if i == blocked_section else right if i == blocked_section+1 else 0.)
                                     for i in range(j, k))
                        if weight:
                            p = tuple(x + cap*radius*weight*d for x,d in zip(pose[j], axis))
                            points[j:k] = [p]*(k-j)
                    j = k
                candidate = tuple(points)
                if candidate in seen:
                    continue
                seen.add(candidate)
                if not all(math.dist(a,b) <= cap for a,b in zip(candidate,candidate[1:])):
                    continue
                try:
                    require_waypoint_bend_limit(BlueprintRetractionTrack(candidate, n, 1), bend)
                except ValueError:
                    continue
                yield candidate
