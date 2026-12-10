"""Exact bounded half-space construction for an axis-aligned box minus a convex hull."""

from collections import Counter
from fractions import Fraction
from itertools import combinations, product
import math

from beholder_point_chain_convex_translation import _full_dimensional, _hull


_AXES = ((1, 0, 0), (0, 1, 0), (0, 0, 1))


def _exact(value):
    if type(value) not in (int, float, Fraction) or (type(value) is float and not math.isfinite(value)):
        raise ValueError("Expected finite exact geometry coordinates")
    result = Fraction(value)
    if max(result.numerator.bit_length(), result.denominator.bit_length()) > 256:
        raise ValueError("Geometry precision exceeds the exact arithmetic budget")
    return result


def _tuple(values, size):
    if not isinstance(values, (tuple, list)) or len(values) != size:
        raise ValueError("Unexpected geometry coordinate count")
    return tuple(map(_exact, values))


def _sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def _cross(a, b):
    x, y, z = a
    u, v, w = b
    return (y*w - z*v, z*u - x*w, x*v - y*u)


def _dot(a, b):
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]


def _primitive(normal):
    divisor = math.gcd(*normal)
    return tuple(x // divisor for x in normal) if divisor else None


def _inputs(vertices, box_min, box_max):
    if not isinstance(vertices, (tuple, list)) or not 4 <= len(vertices) <= 64:
        raise ValueError("Expected four to 64 convex-hull points")
    raw = tuple(_tuple(p, 3) for p in vertices)
    lo, hi = _tuple(box_min, 3), _tuple(box_max, 3)
    if any(a >= b for a, b in zip(lo, hi)):
        raise ValueError("Expected positive box extents")
    scale = 1
    for p in (*raw, lo, hi):
        for v in p:
            scale = math.lcm(scale, v.denominator)
            if scale.bit_length() > 256:
                raise ValueError("Common coordinate grid exceeds the arithmetic budget")

    def integer(p):
        row = tuple(v.numerator * (scale // v.denominator) for v in p)
        if any(v.bit_length() > 256 for v in row):
            raise ValueError("Scaled coordinates exceed the arithmetic budget")
        return row

    source = tuple(sorted({integer(p) for p in raw}))
    if not _full_dimensional(source):
        raise ValueError("Expected a full-dimensional source hull")
    corners = tuple(product(*zip(integer(lo), integer(hi))))
    return scale, source, corners


def _verify(scale, points, planes):
    """Check supporting facets and closed ridge coverage independently of enumeration."""
    if not isinstance(planes, (tuple, list)) or not 4 <= len(planes) <= 512:
        raise ValueError("Expected a bounded facet list")
    seen, edges = set(), Counter()
    for plane in planes:
        if not isinstance(plane, (tuple, list)) or len(plane) != 4:
            raise ValueError("Unexpected plane coordinate count")
        n, d = tuple(plane[:3]), plane[3]
        if (any(type(x) is not int or x.bit_length() > 520 for x in n)
                or _primitive(n) != n or type(d) not in (Fraction, int)
                or max(d.numerator.bit_length(), d.denominator.bit_length()) > 800):
            raise ValueError("Expected a primitive integer normal and bounded exact offset")
        if n in seen:
            raise ValueError("Duplicate facet normal")
        seen.add(n)
        dots = [_dot(n, p) for p in points]
        support = max(dots)
        if support != d * scale:
            raise ValueError("Plane does not support the exact configuration obstacle")
        drop = max(range(3), key=lambda i: abs(n[i]))
        projected = {tuple(v for i, v in enumerate(p) if i != drop): p
                     for p, value in zip(points, dots) if value == support}
        ring = _hull(projected)
        if len(ring) < 3:
            raise ValueError("Support plane is not a facet")
        for a, b in zip(ring, ring[1:] + ring[:1]):
            edges[tuple(sorted((projected[a], projected[b])))] += 1
    # On the convex boundary each ridge has two incident facets, and the
    # facet adjacency graph is connected. A nonempty ridge-closed subset
    # of distinct valid facets therefore contains every facet.
    if any(count != 2 for count in edges.values()):
        raise ValueError("Missing or nonmanifold facet at a configuration-obstacle ridge")


def verify_box_configuration_planes(*, vertices, box_min, box_max, planes):
    """Refuse anything other than a closed list of exact facets of B − A."""
    scale, source, corners = _inputs(vertices, box_min, box_max)
    _verify(scale, tuple({_sub(b, a) for b in corners for a in source}), planes)


def build_box_configuration_planes(*, vertices, box_min, box_max):
    """Return verified (nx, ny, nz, offset) planes in translation coordinates."""
    scale, source, corners = _inputs(vertices, box_min, box_max)
    normals = set(_AXES)
    for axis in _AXES:
        normals.add(tuple(-x for x in axis))

    # A Minkowski facet arises from a summand facet or from two nonparallel
    # summand edges. All source vertex pairs cover all possible source edges.
    for a, b in combinations(source, 2):
        edge = _sub(b, a)
        for axis in _AXES:
            n = _primitive(_cross(edge, axis))
            if n is not None:
                normals.update((n, tuple(-x for x in n)))
    for a, b, c in combinations(source, 3):
        n = _primitive(_cross(_sub(b, a), _sub(c, a)))
        if n is None:
            continue
        plane = _dot(n, a)
        above = below = False
        for p in source:
            value = _dot(n, p)
            above |= value > plane
            below |= value < plane
            if above and below:
                break
        if above != below:
            # The source is negated in B − A.
            normals.add(n if above else tuple(-x for x in n))

    planes = []
    for n in sorted(normals):
        da = [_dot(n, p) for p in source]
        db = [_dot(n, p) for p in corners]
        a_min, b_max = min(da), max(db)
        support = {_sub(b, a) for b, v in zip(corners, db) if v == b_max
                   for a, u in zip(source, da) if u == a_min}
        drop = max(range(3), key=lambda i: abs(n[i]))
        if len(_hull(tuple(v for i, v in enumerate(p) if i != drop) for p in support)) >= 3:
            planes.append((*n, Fraction(b_max - a_min, scale)))
    result = tuple(planes)
    _verify(scale, tuple({_sub(b, a) for b in corners for a in source}), result)
    return result
