"""Source-only three-anchor eyelid aperture model; no Unreal or asset I/O.

Technical proposal, not a replacement of the installed symmetric material.
Inputs are independent eyelid targets, NOT automatically the claw positions.
This samples a spherical polar boundary, not an organic tissue/collision model.
"""

from dataclasses import dataclass
import math
from numbers import Real


@dataclass(frozen=True)
class ApertureSample:
    angle_radians: float
    derivative_per_radian: float
    segment: int


def _finite(value, name):
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError(f"{name} must be a finite real number")
    try:
        result = float(value)
    except (OverflowError, ValueError) as exc:
        raise ValueError(f"{name} must be a finite real number") from exc
    if not math.isfinite(result):
        raise ValueError(f"{name} must be a finite real number")
    return result


def sample_aperture(phi, openings, max_aperture=1.0, phase=0.0):
    """Sample three 120-degree anchors with bounded C1 periodic interpolation.

    Finite controls clamp to0..1 and max_aperture to0.01..1.4, matching the
    symmetric shader's ranges. Invalid/nonfinite values refuse, never repair.
    phase is explicit and UNCALIBRATED against actual claw contact azimuths.
    Equal controls reproduce a circular symmetric aperture mathematically.
    """
    phi = _finite(phi, "phi")
    phase = _finite(phase, "phase")
    maximum = min(1.4, max(0.01, _finite(max_aperture, "max_aperture")))
    if not isinstance(openings, (tuple, list)) or len(openings) != 3:
        raise ValueError("exactly three opening controls required")
    values = tuple(min(1.0, max(0.0, _finite(v, "opening"))) for v in openings)
    # Reduce BEFORE subtracting so opposing finite extreme angles do not overflow.
    relative = ((phi % math.tau) - (phase % math.tau)) % math.tau
    width = math.tau / 3.0
    segment = min(2, int(relative / width))
    u = min(1.0, max(0.0, (relative - segment * width) / width))
    a, b = values[segment], values[(segment + 1) % 3]
    weight = u * u * (3.0 - 2.0 * u)
    angle = maximum * (a + (b - a) * weight)
    derivative = maximum * (b - a) * 6.0 * u * (1.0 - u) / width
    return ApertureSample(angle, derivative, segment)


def rim_normal(phi, sample):
    """Candidate outward aperture-wall unit normal in local eye coordinates.

    Variable aperture needs the azimuth derivative; symmetric -e_theta alone
    is incorrect. At the collapsed closed rim use deterministic -e_theta as a
    display fallback, NOT evidence of valid closed topology or collision.
    """
    phi = _finite(phi, "phi") % math.tau
    if not isinstance(sample, ApertureSample):
        raise ValueError("ApertureSample required")
    angle = _finite(sample.angle_radians, "angle")
    derivative = _finite(sample.derivative_per_radian, "derivative")
    if not 0.0 <= angle <= 1.4:
        raise ValueError("sample angle outside proposed aperture range")
    cp, sp = math.cos(phi), math.sin(phi)
    ct, st = math.cos(angle), math.sin(angle)
    # cross(radial, boundary tangent) = derivative*e_phi - sin(angle)*e_theta.
    # Scale before normalization to avoid squaring an extreme finite derivative.
    scale = max(abs(st), abs(derivative))
    if scale == 0.0:
        return (-ct * cp, -ct * sp, st)
    radial_weight, azimuth_weight = -st / scale, derivative / scale
    norm = math.hypot(radial_weight, azimuth_weight)
    return ((radial_weight * ct * cp - azimuth_weight * sp) / norm,
            (radial_weight * ct * sp + azimuth_weight * cp) / norm,
            -radial_weight * st / norm)
