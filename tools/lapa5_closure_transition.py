"""Unexecuted geometry reference for the proposed tapered rim transition.

Not a production host, plane solver, shader or claw controller. The caller must
derive the oriented plane from admitted outer-sphere contacts. Evaluating the
endpoint here requires an explicitly supplied frame, never coincident contacts.
"""

from dataclasses import dataclass
import math
from typing import Optional


@dataclass(frozen=True)
class TransitionSection:
    inner: tuple
    outer: tuple
    wall: tuple
    inner_circle_radius: float
    outer_circle_radius: float
    mode: str
    wall_normal: Optional[tuple]


def _number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError("Finite numeric input required")
    return float(value)


def _vector(value):
    if not isinstance(value, (tuple, list)) or len(value) != 3:
        raise ValueError("Three-vector required")
    return tuple(_number(v) for v in value)


def transition_section(center, normal, tangent, plane_distance, phi, wall_fraction,
                       inner_radius=26.0, outer_radius=27.0):
    """Evaluate one wall section, including proposed cone mode explicitly.

    normal/tangent must already be unit and orthogonal; no silent frame repair.
    Closing-side d is restricted to [0, outer_radius]. Phi is measured in the
    supplied frame. wall_fraction=0 selects inner and 1 outer. Analytic wall
    normal is absent (None) at a collapsed wall/pole, not an invented fallback.
    No smooth-velocity, minimum-thickness, GPU-normal or topology guarantee.
    """
    origin, n, u = _vector(center), _vector(normal), _vector(tangent)
    d, angle, s = map(_number, (plane_distance, phi, wall_fraction))
    ri, ro = map(_number, (inner_radius, outer_radius))
    if not 0 < ri < ro or not 0 <= d <= ro or not 0 <= s <= 1:
        raise ValueError("Unsupported radii, closing distance or wall fraction")
    if (abs(math.hypot(*n) - 1) > 1e-10 or abs(math.hypot(*u) - 1) > 1e-10
            or abs(sum(a*b for a, b in zip(n, u))) > 1e-10):
        raise ValueError("Explicit orthonormal frame required")
    v = (n[1]*u[2] - n[2]*u[1], n[2]*u[0] - n[0]*u[2], n[0]*u[1] - n[1]*u[0])
    radial = tuple(math.cos(angle)*a + math.sin(angle)*b for a, b in zip(u, v))
    # Factored/scaled circle radius avoids squared-radius overflow. sqrt at
    # tangency is not differentiable: finite speed is deliberately not claimed.
    def circle_radius(radius, height):
        ratio = height / radius
        return radius * math.sqrt(max(0.0, (1-ratio)*(1+ratio)))
    outer_circle = circle_radius(ro, d)
    inner_height = d if d < ri else ri
    inner_circle = circle_radius(ri, inner_height)
    inner = tuple(c + inner_height*a + inner_circle*b for c, a, b in zip(origin, n, radial))
    outer = tuple(c + d*a + outer_circle*b for c, a, b in zip(origin, n, radial))
    wall = tuple((1-s)*a + s*b for a, b in zip(inner, outer))
    # W_phi cross W_s = rho * (delta_height * radial - delta_radius * n).
    # Chosen side is -n for the planar annulus, as in the open shader draft.
    delta_height = d - inner_height
    delta_radius = outer_circle - inner_circle
    section_length = math.hypot(delta_height, delta_radius)
    wall_circle = (1-s)*inner_circle + s*outer_circle
    wall_normal = None
    if wall_circle > 0.0 and section_length > 0.0:
        wall_normal = tuple((delta_height / section_length)*b
                            - (delta_radius / section_length)*a
                            for a, b in zip(n, radial))
        if not all(math.isfinite(x) for x in wall_normal):
            raise ValueError("Nonfinite normal arithmetic")
    if not all(math.isfinite(x) for x in (*inner, *outer, *wall)):
        raise ValueError("Nonfinite output arithmetic")
    mode = "closed_endpoint" if d == ro else ("planar" if d < ri else "tapered")
    return TransitionSection(inner, outer, wall, inner_circle, outer_circle, mode, wall_normal)
