"""Prepare one bounded fixture track, without dispatching a pose."""

from dataclasses import dataclass
import math

from beholder_point_chain_blueprint_track import BlueprintRetractionTrack


_START = tuple((100.0 * i, 0.0, 0.0) for i in range(11))
_PIVOT = 3
_GRID = 1 << 20  # Exact binary lattice in cm; translating the suffix preserves its lengths.
_ANGLE_GUARD_DEG = 1e-5


@dataclass(frozen=True)
class ClearFixtureTrack:
    track: BlueprintRetractionTrack
    actual_angles_deg: tuple[float, ...]
    bridge_lengths_cm: tuple[float, ...]


def prepare_clear_fixture_track(*, initial_points):
    """Build a chordal 4-edge specimen for the existing Blueprint preflight.

    The bridge is rounded inward on a fixed lattice so it is representable
    below the strict 100 cm cap. This is not the analytic constant-length arc
    and must receive its own clearance check, not a reused scene receipt.
    """
    if initial_points != _START:
        raise ValueError('Expected the exact straight 11-point fixture')
    poses = [_START]
    angles, lengths = [0.0], [100.0]
    for nominal in (2.5, 5.0, 7.5, 10.0):
        theta = math.radians(nominal - _ANGLE_GUARD_DEG)
        x = math.floor(100 * math.cos(theta) * _GRID)
        y = math.floor(100 * math.sin(theta) * _GRID)
        cap = 100 * _GRID
        if not 0 < x*x + y*y < cap*cap:
            raise ValueError('Encoded bridge is not strictly inside the fixture length cap')
        actual = math.degrees(math.atan2(y, x))
        length = math.hypot(x, y) / _GRID
        if not angles[-1] < actual < nominal or not 99.99999 < length < 100:
            raise ValueError('Encoded fixture waypoint exceeds its numerical budget')
        dx, dy = (x - cap) / _GRID, y / _GRID
        pose = _START[:_PIVOT + 1] + tuple((px + dx, dy, pz) for px, _, pz in _START[_PIVOT + 1:])
        if any(pose[i + 1][0] - pose[i][0] != 100 or pose[i + 1][1:] != pose[i][1:]
               for i in range(_PIVOT + 1, len(pose) - 1)):
            raise ValueError('Encoded suffix no longer translates rigidly')
        poses.append(pose)
        angles.append(actual)
        lengths.append(length)
    return ClearFixtureTrack(BlueprintRetractionTrack(sum(poses, ()), len(_START), len(poses)),
                             tuple(angles), tuple(lengths))
