"""Unexecuted source-only boundary discretization diagnostic, no Unreal/file I/O.

Sampled distances, NOT a certified maximum error or screen-space/visual verdict.
Models the analytic aperture edge only; not triangles, WPO, shading or collisions.
"""

from dataclasses import dataclass
import math
from numbers import Real

from lapa5_eyelid_aperture import sample_aperture


@dataclass(frozen=True)
class BoundaryDeviation:
    longitudes: int
    samples_per_edge: int
    evaluated_points: int
    radius_cm: float
    max_sampled_distance_cm: float
    rms_sampled_distance_cm: float
    worst_phi_radians: float
    collapsed_sample_count: int


def _count(value, name, minimum, maximum):
    if isinstance(value, bool) or not isinstance(value, int) or not minimum <= value <= maximum:
        raise ValueError(f"{name} must be an integer in {minimum}..{maximum}")
    return value


def _radius(value):
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError("radius_cm must be a positive finite real")
    try:
        result = float(value)
    except (ValueError, OverflowError) as exc:
        raise ValueError("radius_cm must be a positive finite real") from exc
    # Technical diagnostic bound, not a new accepted mesh scale or gameplay range.
    if not math.isfinite(result) or not 0.0001 <= result <= 1000000.0:
        raise ValueError("radius_cm outside diagnostic range0.0001..1000000")
    return result


def _unit_boundary(phi, openings, maximum, phase):
    sample = sample_aperture(phi, openings, maximum, phase)
    angle = sample.angle_radians
    return ((math.sin(angle) * math.cos(phi), math.sin(angle) * math.sin(phi),
             math.cos(angle)), angle)


def _point_to_chord(point, start, end):
    delta = tuple(b - a for a, b in zip(start, end))
    length_squared = sum(d * d for d in delta)
    if length_squared == 0.0:
        return math.dist(point, start)
    amount = sum((p - a) * d for p, a, d in zip(point, start, delta)) / length_squared
    amount = min(1.0, max(0.0, amount))
    nearest = tuple(a + amount * d for a, d in zip(start, delta))
    return math.dist(point, nearest)


def review_boundary(openings, longitudes=64, samples_per_edge=8,
                    radius_cm=27.0, max_aperture=1.0, phase=0.0):
    """Compare analytic edge with chords on the generator's uniform azimuth grid.

    Each edge samples its interior only; vertex coincidence is not counted as a
    zero-error sample. Sampled maximum is a lower estimate of true maximum, not
    a guaranteed bound. radius_cm is LOCAL space; component/world scale is extra.
    Fully collapsed aperture returns zero positional discrepancy but still has
    degenerate topology, counted separately rather than called valid geometry.
    """
    longitudes = _count(longitudes, "longitudes", 3, 4096)
    samples_per_edge = _count(samples_per_edge, "samples_per_edge", 1, 64)
    radius_cm = _radius(radius_cm)
    # Validate the profile before allocating the at-most4097 boundary vertices.
    sample_aperture(0.0, openings, max_aperture, phase)
    vertices = [_unit_boundary(index * math.tau / longitudes, openings,
                               max_aperture, phase)[0] for index in range(longitudes + 1)]
    maximum_distance = 0.0
    sum_squared = 0.0
    worst_phi = 0.0
    collapsed = 0
    for index in range(longitudes):
        for substep in range(1, samples_per_edge + 1):
            phi = (index + substep / (samples_per_edge + 1)) * math.tau / longitudes
            point, aperture = _unit_boundary(phi, openings, max_aperture, phase)
            if aperture == 0.0:
                collapsed += 1
            distance = radius_cm * _point_to_chord(point, vertices[index], vertices[index + 1])
            sum_squared += distance * distance
            if distance > maximum_distance:
                maximum_distance, worst_phi = distance, phi
    count = longitudes * samples_per_edge
    return BoundaryDeviation(longitudes, samples_per_edge, count, radius_cm,
                             maximum_distance, math.sqrt(sum_squared / count),
                             worst_phi, collapsed)


def compare_boundary_resolutions(openings, resolutions=(64, 128, 256),
                                 samples_per_edge=8, radius_cm=27.0,
                                 max_aperture=1.0, phase=0.0):
    """Prepared offline comparison; no automatic mesh generation or acceptance."""
    if not isinstance(resolutions, (tuple, list)) or not 1 <= len(resolutions) <= 8:
        raise ValueError("one to eight explicit longitude resolutions required")
    # Pre-admit all counts before doing any numerical work.
    counts = tuple(_count(value, "resolution", 3, 4096) for value in resolutions)
    return tuple(review_boundary(openings, count, samples_per_edge, radius_cm,
                                 max_aperture, phase) for count in counts)
