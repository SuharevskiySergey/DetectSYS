"""Geometry candidate for an open socket rim, not a full body collider.

Each returned vertex set must be imported as a separate convex element.
Taking one convex hull over all elements would close the opening.
"""

from dataclasses import dataclass
import math

from beholder_point_chain import SectionFrame, _dot, _number, _vector
from beholder_point_chain_eye_mount import EyeMountCalibration, calibrate_eye_mount


@dataclass(frozen=True)
class SocketRim:
    center: tuple
    frame: SectionFrame
    opening_inradius_cm: float
    eye_radius_cm: float
    required_clearance_cm: float
    hull_vertices: tuple


def make_socket_rim(*, center, frame, eye_radius_cm, clearance_cm,
                    opening_vertex_radius_cm, outer_vertex_radius_cm,
                    depth_cm, sides):
    """Build a polygonal annulus behind the equator, in leg-local cm.

    Frame +X points outward. Depth is measured inward from the equator.
    The minimum radius of the opening is across flats, not across vertices.
    All dimensions are explicit; the legacy telescope sizes are not reused.
    """
    center = _vector(center, "socket center")
    if type(frame) is not SectionFrame:
        raise ValueError("Explicit outward socket frame required")
    if type(sides) is not int or not 3 <= sides <= 128:
        raise ValueError("Socket rim needs 3 to 128 convex pieces")
    eye, clearance, inside, outside, depth = (
        _number(value, label) for value, label in (
            (eye_radius_cm, "eye radius"), (clearance_cm, "clearance"),
            (opening_vertex_radius_cm, "opening radius"),
            (outer_vertex_radius_cm, "outer rim radius"), (depth_cm, "rim depth"),
        )
    )
    if not (eye > 0 and clearance >= 0 and 0 < inside < outside and depth > 0):
        raise ValueError("Invalid socket dimensions")
    inradius = inside * math.cos(math.pi / sides)
    if not eye + clearance < inradius:
        raise ValueError("Eye plus required clearance must fit across the opening flats")

    x, y, z = frame.axis, frame.transverse, frame.binormal

    def ring_vertex(index, radius, axial):
        angle = math.tau * index / sides
        u, v = radius * math.cos(angle), radius * math.sin(angle)
        point = tuple(c + axial * a + u * b + v * d for c, a, b, d in zip(center, x, y, z))
        if not all(math.isfinite(p) for p in point):
            raise ValueError("Nonfinite rim vertex")
        return point

    # Reuse ring vertices so neighbouring convex pieces share exact edges.
    rings = tuple(tuple(ring_vertex(i, radius, axial) for i in range(sides))
                  for axial in (-depth, 0.0) for radius in (inside, outside))
    hulls = []
    for i in range(sides):
        j = (i + 1) % sides
        hull = tuple(vertex for inner, outer in ((rings[0], rings[1]), (rings[2], rings[3]))
                     for vertex in (inner[i], inner[j], outer[j], outer[i]))
        if len(set(hull)) != 8:
            raise ValueError("Rim piece collapsed at available coordinate precision")
        hulls.append(hull)
    return SocketRim(center, frame, inradius, eye, clearance, tuple(hulls))


def eye_path_fits_bore(rim, start, end):
    """Sufficient lateral fit for a straight sweep of the eye through the rim.

    Conservative even when part of the sweep lies outside the axial slab.
    Does not certify body cavity depth, approach, other geometry or UE collision.
    """
    if type(rim) is not SocketRim:
        raise ValueError("Socket rim required")

    def lateral_distance(point):
        offset = tuple(p - c for p, c in zip(_vector(point, "eye center"), rim.center))
        return math.hypot(_dot(offset, rim.frame.transverse), _dot(offset, rim.frame.binormal))

    lateral = max(lateral_distance(start), lateral_distance(end))
    return lateral + rim.eye_radius_cm + rim.required_clearance_cm < rim.opening_inradius_cm


def make_socket_rim_for_eye_mount(*, eye_mount, center, frame, clearance_cm,
                                  opening_margin_cm, rim_width_cm, depth_cm, sides):
    """Size the opening from the same calibrated sphere used for movement.

    HeadMount must have unit scale relative to the chain; no additional head
    scaling here. Margin is additional radial space across flats, not width
    of the rim. Rim width is measured along a vertex ray.
    """
    if type(eye_mount) is not EyeMountCalibration:
        raise ValueError("Explicit eye mount calibration required")
    if type(sides) is not int or not 3 <= sides <= 128:
        raise ValueError("Socket rim needs 3 to 128 convex pieces")
    eye = _number(eye_mount.collider_radius_in_mount_cm, "calibrated mount eye radius")
    clearance = _number(clearance_cm, "clearance")
    margin = _number(opening_margin_cm, "opening margin")
    width = _number(rim_width_cm, "rim width")
    if not (eye > 0 and clearance >= 0 and margin > 0 and width > 0):
        raise ValueError("Invalid calibrated radius, clearance, opening margin or rim width")
    opening_radius = (eye + clearance + margin) / math.cos(math.pi / sides)
    return make_socket_rim(
        center=center, frame=frame, eye_radius_cm=eye, clearance_cm=clearance,
        opening_vertex_radius_cm=opening_radius, outer_vertex_radius_cm=opening_radius + width,
        depth_cm=depth_cm, sides=sides,
    )


def prepare_trial_eye_and_rim(*, eye_center_in_head_cm, eye_radius_in_head_cm,
                              twist_about_forward_degrees, socket_center,
                              socket_frame, rim_width_cm=4.0, depth_cm=6.0, sides=16):
    """Unapplied trial preset: attachment scale 1, radial allowance 0.75 + 0.25 cm.

    Eye inputs must already include the head mesh's internal transform;
    the archived model-space measurements are not assigned here. The caller
    still specifies the socket frame. Rim dimensions are prototype defaults.
    Returns (eye mount, rim) using one shared sphere radius.
    """
    mount = calibrate_eye_mount(
        eye_center_in_head_cm=eye_center_in_head_cm,
        eye_radius_in_head_cm=eye_radius_in_head_cm,
        head_relative_scale=1.0,
        twist_about_forward_degrees=twist_about_forward_degrees,
    )
    rim = make_socket_rim_for_eye_mount(
        eye_mount=mount, center=socket_center, frame=socket_frame,
        clearance_cm=0.75, opening_margin_cm=0.25,
        rim_width_cm=rim_width_cm, depth_cm=depth_cm, sides=sides,
    )
    return mount, rim
