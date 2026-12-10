"""Unexecuted CPU reference of ONLY the draft's commanded-closed endpoint.

Not a shader interpreter/GPU parity test, host adapter or transition solver.
Invalid geometry raises rather than reproducing the shader's unsafe rest fallback.
Inputs are sphere-centered local positions and generator packed UVs.
"""

from dataclasses import dataclass
import math


REST_APERTURE = 0.05
POLE_SNAP_RADIANS = 1e-6


@dataclass(frozen=True)
class ClosedVertex:
    position: tuple
    normal: tuple
    surface: int


def _vector(value, size):
    if not isinstance(value, (tuple, list)) or len(value) != size:
        raise ValueError("Wrong vector shape")
    if any(isinstance(v, bool) or not isinstance(v, (int, float))
           or not math.isfinite(v) for v in value):
        raise ValueError("Finite numeric vector required")
    return tuple(float(v) for v in value)


def closed_vertex(local_position, uv):
    """Evaluate an explicitly commanded closed endpoint; no plane inputs.

    Finite rim normal is a placeholder on collapsed faces, not a valid wall.
    Does not certify coverage, welding, manifold topology, collision or contact.
    """
    position = _vector(local_position, 3)
    packed_uv = _vector(uv, 2)
    radius = math.hypot(*position)
    if not math.isfinite(radius) or radius < 0.0001:
        raise ValueError("Finite nonzero shell radius required")
    surface = math.floor(packed_uv[0] / 2.0 + 0.00001)
    if surface not in (0, 1, 2):
        raise ValueError("Unsupported packed surface")
    phi = math.atan2(position[1], position[0])
    rest_theta = math.acos(max(-1.0, min(1.0, position[2] / radius)))
    t = max(0.0, min(1.0, (rest_theta - REST_APERTURE)
                     / (math.pi - REST_APERTURE)))
    if surface == 2 or rest_theta <= REST_APERTURE + POLE_SNAP_RADIANS:
        t = 0.0
    theta = math.pi * t
    radial = (math.sin(theta) * math.cos(phi),
              math.sin(theta) * math.sin(phi), math.cos(theta))
    if t <= 0.0:
        radial = (0.0, 0.0, 1.0)
    elif t >= 1.0:
        radial = (0.0, 0.0, -1.0)
    normal = radial if surface == 0 else tuple(-v for v in radial)
    if surface == 2:
        normal = (0.0, 0.0, -1.0)
    return ClosedVertex(tuple(radius * v for v in radial), normal, surface)
