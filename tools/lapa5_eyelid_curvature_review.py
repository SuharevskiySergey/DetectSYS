"""Unexecuted source-only curvature diagnostic; no Unreal or file I/O.

Local orthographic XY projection only, NOT screenshot-contour certification.
At anchors request both sides explicitly; cubic profile is generally not C2.
"""

from dataclasses import dataclass
import math

from lapa5_eyelid_aperture import _finite, sample_aperture


@dataclass(frozen=True)
class ProjectedCurvatureSample:
    angle_radians: float
    first_derivative: float
    second_derivative: float
    projected_radius_unit: float
    curvature_numerator_unit: float
    regular: bool
    segment: int
    segment_fraction: float


def sample_segment_curvature(openings, segment, fraction, max_aperture=1.0):
    """Evaluate one explicit sector, including its one-sided endpoint limits.

    Segment i/fraction1 and segment(i+1)%3/fraction0 share position/tangent,
    not necessarily second derivative. No epsilon snapping or side averaging.
    Phase rotates the XY curve rigidly, so is absent from this local criterion.
    Unit sphere: actual positive uniform radius scales numerator by radius².
    Negative numerator indicates local concavity for a regular projected curve;
    isolated positive samples do NOT prove global convexity or a numerical bound.
    """
    if isinstance(segment, bool) or not isinstance(segment, int) or segment not in (0, 1, 2):
        raise ValueError("segment must be an integer0..2")
    u = _finite(fraction, "fraction")
    if not 0.0 <= u <= 1.0:
        raise ValueError("fraction must be in0..1")
    # Reuse existing control admission, clamping and maximum semantics.
    sample_aperture(0.0, openings, max_aperture)
    values = tuple(min(1.0, max(0.0, _finite(v, "opening"))) for v in openings)
    maximum = min(1.4, max(0.01, _finite(max_aperture, "max_aperture")))
    width = math.tau / 3.0
    a, b = values[segment], values[(segment + 1) % 3]
    delta = maximum * (b - a)
    angle = maximum * a + delta * u * u * (3.0 - 2.0 * u)
    first = delta * 6.0 * u * (1.0 - u) / width
    second = delta * 6.0 * (1.0 - 2.0 * u) / (width * width)
    radius = math.sin(angle)
    radial_first = math.cos(angle) * first
    radial_second = math.cos(angle) * second - radius * first * first
    numerator = radius * radius + 2.0 * radial_first * radial_first - radius * radial_second
    regular = math.hypot(radius, radial_first) > 0.0
    return ProjectedCurvatureSample(angle, first, second, radius, numerator,
                                    regular, segment, u)
