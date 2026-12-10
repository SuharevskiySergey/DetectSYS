"""Offline comparison for the recorded Leg7 candidate; no Unreal calls."""
import json
import math

from beholder_point_chain_blueprint_track import (
    MAX_CANDIDATE_POINTS, _interpolate_pose, _joint_bends_fit,
)
from beholder_point_chain_extension_search import _guide, _track


def main():
    limit = 10.
    candidate = _track(_guide(950., 100., 60., 0.), 11, 100., limit)
    if candidate is None or candidate.pose_count != 41:
        raise RuntimeError('Recorded candidate did not reproduce')
    n = candidate.point_count
    poses = [candidate.points[i:i+n] for i in range(0, len(candidate.points), n)]
    rad = math.radians(limit)

    def edges(a, b, pieces):
        points = [a] + [_interpolate_pose(a, b, i/pieces) for i in range(1, pieces)] + [b]
        return zip(points, points[1:])

    def intervals(a, b, splits):
        return [_joint_bends_fit(left, right, rad) for left, right in edges(a, b, splits)]

    refused = [i for i in range(40, 0, -1)
               if not all(intervals(poses[i], poses[i-1], 2))]
    needed = {}
    for i in refused:
        needed[i] = next((count for count in (2, 4, 8) if all(
            all(intervals(left, right, 2))
            for left, right in edges(poses[i], poses[i-1], count))), None)
    print(json.dumps(dict(edge=[16, 15], degrees=limit,
                          whole=intervals(poses[16], poses[15], 1),
                          halves=intervals(poses[16], poses[15], 2),
                          quarters=intervals(poses[16], poses[15], 4),
                          refused_with_one_split=refused,
                          proposed_piece_counts=needed,
                          point_budget=MAX_CANDIDATE_POINTS,
                          proposed_points=(len(poses)+sum(k-1 for k in needed.values()))*n
                          if None not in needed.values() else None,
                          unreal_called=False)))


if __name__ == '__main__':
    main()
