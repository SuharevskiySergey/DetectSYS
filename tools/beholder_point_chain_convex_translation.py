"""Exact arithmetic models of a convex body sliding past a box."""

from dataclasses import dataclass
from fractions import Fraction

from beholder_point_chain import _number, _vector


@dataclass(frozen=True)
class ConvexTranslationReview:
    initial_area_slope_cm: Fraction
    final_y_gap_cm: Fraction
    cross_section_vertices: int


@dataclass(frozen=True)
class ConvexTranslationExit:
    contact_exit_y_cm: Fraction
    final_y_gap_cm: Fraction


@dataclass(frozen=True)
class PlanarPenetrationCertificate:
    initial_min_translation_cm: Fraction
    checked_planes: int


def certify_nonincreasing_planar_penetration(*, planes):
    """Conditional minimum-translation-depth proof for an exact convex obstacle.

    Planes (nx, ny, nz, offset) must give a complete half-space description
    of the configuration obstacle B − A, in translation coordinates with the
    initial translation at zero. The caller must establish completeness and
    that the path has nonincreasing X, nondecreasing Y, Z=0, and -X <= Y.
    This checks neither plane provenance nor live Chaos MTD or overlap volume.
    """
    if not isinstance(planes, (tuple, list)) or not 4 <= len(planes) <= 512:
        raise ValueError("Expected a bounded configuration-obstacle plane list")
    rows = []
    for p in planes:
        if not isinstance(p, (tuple, list)) or len(p) != 4:
            raise ValueError("Expected a plane normal and offset")
        x, y, z, d = (Fraction(v) if type(v) in (int, Fraction)
                      else Fraction(_number(v, "configuration plane coefficient")) for v in p)
        norm_squared = x*x + y*y + z*z
        if not norm_squared or d <= 0:
            raise ValueError("Degenerate plane or initial translation not strictly interior")
        rows.append((x, y, z, d, norm_squared))
    y_planes = [d / y for x, y, z, d, _ in rows if x == z == 0 and y > 0]
    if not y_planes:
        raise ValueError("Missing +Y separation plane")
    depth = min(y_planes)
    for x, y, _, d, norm_squared in rows:
        # Compare normalized offsets exactly without taking a square root.
        # For planes with n_x <= 0 and n_y >= 0 the slack cannot increase.
        # For all other planes, slack minus +Y slack cannot decrease below
        # its initial value: n_x >= 0 helps; when n_x and n_y are negative,
        # -X <= Y and |n_x| <= 1 bound the adverse term after normalization.
        if d*d < depth*depth*norm_squared:
            raise ValueError("The +Y plane is not an initial minimum-depth witness")
    return PlanarPenetrationCertificate(depth, len(rows))


def _full_dimensional(points):
    origin = points[0]
    directions = [tuple(x - y for x, y in zip(p, origin)) for p in points[1:]]
    axis = next((v for v in directions if any(v)), None)
    if axis is None:
        return False
    for v in directions:
        normal = tuple(axis[(i + 1) % 3] * v[(i + 2) % 3] - axis[(i + 2) % 3] * v[(i + 1) % 3]
                       for i in range(3))
        if any(normal):
            return any(sum(a * b for a, b in zip(normal, w)) != 0 for w in directions)
    return False


def certify_convex_y_exit(*, vertices, box_min, box_max, final_x_cm, final_y_cm, model_guard_cm):
    """Certify a single contact exit for the exact input convex hull, not its overlap volume.

    The path must translate the unchanged hull without rotation, with X offset
    in [final_x_cm, 0] and Y increasing continuously from 0 to final_y_cm.
    Z does not change. No identical-end-hull assumption or Chaos margin model.
    """
    if not isinstance(vertices, (list, tuple)) or not 4 <= len(vertices) <= 256:
        raise ValueError("Expected a bounded convex vertex list")
    raw = tuple(tuple(map(Fraction, _vector(p, "convex vertex"))) for p in vertices)
    lo = tuple(map(Fraction, _vector(box_min, "box min")))
    hi = tuple(map(Fraction, _vector(box_max, "box max")))
    dx = Fraction(_number(final_x_cm, "final axial shift"))
    dy = Fraction(_number(final_y_cm, "final transverse shift"))
    guard = Fraction(_number(model_guard_cm, "model guard"))
    if dx > 0 or min(dy, guard) <= 0 or any(a >= b for a, b in zip(lo, hi)):
        raise ValueError("Invalid translation, guard or box extents")
    if not _full_dimensional(raw):
        raise ValueError("Expected a full-dimensional convex hull")

    def mean(rows):
        return tuple(sum(p[i] for p in rows) / len(rows) for i in range(3))

    y_min = min(p[1] for p in raw)
    support = mean(tuple(p for p in raw if p[1] == y_min))
    inside = mean(raw)
    if not lo[1] < inside[1] < hi[1]:
        raise ValueError("Initial interior witness is outside the box's transverse interval")
    for x, _, z in (support, inside):
        if min(x + dx - lo[0], hi[0] - x, z - lo[2], hi[2] - z) <= guard:
            raise ValueError("Witness leaves the box X/Z interior over the translation")
    # Both witnesses stay strictly inside the box's X/Z slab. Below the
    # exit, a point on their segment lies strictly inside both solid bodies.
    # At equality the support witness touches; afterwards the Y projections
    # separate, regardless of X. No statement about penetration or volume.
    exit_y = hi[1] - y_min
    gap = dy - exit_y
    if gap <= guard:
        raise ValueError("Final projected separation does not exceed the model guard")
    return ConvexTranslationExit(exit_y, gap)


def _cross(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _hull(points):
    ordered = sorted(set(points))

    def half(seq):
        result = []
        for p in seq:
            while len(result) >= 2 and _cross(result[-2], result[-1], p) <= 0:
                result.pop()
            result.append(p)
        return result[:-1]

    return half(ordered) + half(reversed(ordered))


def review_convex_y_translation(*, vertices, box_min, box_max, final_x_cm, final_y_cm, model_guard_cm):
    """Certify nonincreasing overlap volume for an ideal monotone planar translation.

    Vertices are in the same world-aligned frame as the box, with no margins.
    Requires identical end hulls, a positive initial overlap witness, and a
    strictly separated finish. The path is assumed monotone along +Y and
    towards the supplied nonpositive X shift, without rotation or scale change.
    This does not authenticate live shapes or reproduce Chaos query behavior.
    """
    if not isinstance(vertices, (list, tuple)) or not 6 <= len(vertices) <= 256:
        raise ValueError("Expected a bounded extrusion vertex list")
    raw = tuple(tuple(map(Fraction, _vector(p, "extrusion vertex"))) for p in vertices)
    lo = tuple(map(Fraction, _vector(box_min, "box min")))
    hi = tuple(map(Fraction, _vector(box_max, "box max")))
    shift_x = Fraction(_number(final_x_cm, "final axial translation"))
    shift = Fraction(_number(final_y_cm, "final translation"))
    guard = Fraction(_number(model_guard_cm, "model guard"))
    if shift_x > 0 or min(shift, guard) <= 0 or any(a >= b for a, b in zip(lo, hi)):
        raise ValueError("Expected positive translation, guard and box extents")
    xs = sorted({x for x, _, _ in raw})
    if len(xs) != 2 or min(lo[0] - xs[0], xs[1] + shift_x - hi[0]) <= guard:
        raise ValueError("Box must lie strictly within the two axial end planes")
    ends = [_hull((y, z) for x, y, z in raw if x == end) for end in xs]
    polygon = ends[0]
    if len(polygon) < 3 or polygon != ends[1]:
        raise ValueError("Expected identical nondegenerate end hulls")
    # The mean of all extreme vertices is strictly interior to the polygon.
    witness = tuple(sum(p[i] for p in polygon) / len(polygon) for i in range(2))
    if not all(a < v < b for a, b, v in zip(lo[1:], hi[1:], witness)):
        raise ValueError("Initial positive overlap was not established")

    def width_from_left(y):
        # lim[s→y−] section width clipped to the box's Z interval. Edges
        # ending at y participate; edges starting at y and vertical edges do not.
        values = []
        for (u, v), (s, t) in zip(polygon, polygon[1:] + polygon[:1]):
            if min(u, s) < y <= max(u, s):
                values.append(v + (t - v) * (y - u) / (s - u))
        return max(Fraction(0), min(max(values), hi[2]) - max(min(values), lo[2])) if values else Fraction(0)

    # Area A(d) integrates clipped width from lo_y−d to hi_y−d. By
    # Brunn–Minkowski sqrt(A) is concave where overlap is positive. A'(0+)≤0
    # then rules out any increase for d≥0, including after separation.
    slope = width_from_left(lo[1]) - width_from_left(hi[1])
    if slope > 0:
        raise ValueError("Convex overlap area initially increases")
    gap = min(y for y, _ in polygon) + shift - hi[1]
    if gap <= guard:
        raise ValueError("Final projected separation does not exceed the model guard")
    return ConvexTranslationReview(slope, gap, len(polygon))
