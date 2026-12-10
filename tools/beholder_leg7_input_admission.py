"""Reference contract for admitting a supplied Leg7 route without movement."""
from dataclasses import dataclass

from beholder_point_chain import _number
from beholder_point_chain_blueprint_track import BlueprintRetractionTrack, require_track_bend_limit
from beholder_point_chain_extension_search import MODEL_MAX_JOINT_BEND_DEGREES, prepare_extension_return


@dataclass(frozen=True)
class AdmittedLeg7InputRoute:
    track: BlueprintRetractionTrack
    seated_index: int
    max_joint_bend_degrees: float


def admit_leg7_input_route(track, *, current_points, runtime_point_count,
                           max_joint_bend_degrees, preflight):
    """Ask once for a read-only reverse preflight; never dispatch a movement step.

    The caller must bind preflight to the live Leg7, recheck its snapshot after
    the query, and provide the scene collision settings. The result is not
    authorization to bypass the per-step Blueprint gate.
    """
    if (not isinstance(track, BlueprintRetractionTrack) or type(runtime_point_count) is not int
            or track.point_count != runtime_point_count or type(track.pose_count) is not int):
        raise ValueError('Track does not match the live Leg7 point count')
    if not callable(preflight):
        raise ValueError('Expected a read-only preflight callback')
    bend_limit = _number(max_joint_bend_degrees, 'joint bend limit')
    if not 0. <= bend_limit <= MODEL_MAX_JOINT_BEND_DEGREES:
        raise ValueError('Joint bend limit must be in [0, 178] degrees')
    seated_index = track.pose_count - 1
    # Index zero with the already supplied first pose validates the whole flat
    # track and normalizes all coordinates; the live start is checked separately.
    n = runtime_point_count
    if not isinstance(track.points, tuple):
        raise ValueError('Expected an immutable track')
    candidate = prepare_extension_return(track, last_verified_pose_index=0, current_points=track.points[:n])
    prepare_extension_return(candidate, last_verified_pose_index=seated_index, current_points=current_points)
    require_track_bend_limit(candidate, bend_limit)
    reply = preflight(candidate, seated_index, True, bend_limit)
    if (not isinstance(reply, tuple) or len(reply) != 3 or type(reply[0]) is not bool
            or type(reply[1]) is not int or type(reply[2]) is not int or reply != (True, 0, -1)):
        return None
    return AdmittedLeg7InputRoute(candidate, seated_index, bend_limit)
