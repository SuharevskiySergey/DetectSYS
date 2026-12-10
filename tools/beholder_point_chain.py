"""Source-only point-chain layout candidate; NOT run or installed in Unreal.

No sleeve/spline dependencies, I/O, motion solver or rendering. Positions are
supplied in ONE leg-local frame, in cm. Optional full frames use a candidate
shortest-arc transport; Unreal quaternion/mesh/head mount adapters are absent.
"""

from dataclasses import dataclass
import math


def _number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(name + " must be numeric")
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(name + " must be finite")
    return value


def _vector(value, name):
    if not isinstance(value, (tuple, list)) or len(value) != 3:
        raise ValueError(name + " must contain three coordinates")
    return tuple(_number(v, name) for v in value)


@dataclass(frozen=True)
class ChainDimensions:
    """Creation-time dimensions; no second independent section-count field."""

    max_length_cm: float
    diameters_cm: tuple
    point_count: int = 11

    def __post_init__(self):
        if type(self.point_count) is not int or self.point_count < 2:
            raise ValueError("Creation-time point_count must be an integer >=2")
        maximum = _number(self.max_length_cm, "max_length_cm")
        if maximum <= 0.0:
            raise ValueError("Positive common maximum length required")
        if not isinstance(self.diameters_cm, (tuple, list)):
            raise ValueError("Explicit section diameters required")
        if len(self.diameters_cm) != self.point_count - 1:
            raise ValueError("Exactly point_count-1 diameters required")
        diameters = tuple(_number(v, "diameter_cm") for v in self.diameters_cm)
        if any(v <= 0.0 for v in diameters):
            raise ValueError("Positive diameters required")
        object.__setattr__(self, "max_length_cm", maximum)
        object.__setattr__(self, "diameters_cm", diameters)


@dataclass(frozen=True)
class CylinderLayout:
    start: tuple
    end: tuple
    center: tuple
    length_cm: float
    diameter_cm: float
    axis: tuple
    visible: bool
    axis_retained: bool


@dataclass(frozen=True)
class PointChainLayout:
    dimensions: ChainDimensions
    points: tuple
    sections: tuple
    chain_length_cm: float

    @property
    def head_position(self):
        return self.points[-1]


def _layout(dimensions, points, previous_axes):
    if type(dimensions) is not ChainDimensions:
        raise ValueError("Typed creation dimensions required")
    if not isinstance(points, (tuple, list)) or len(points) != dimensions.point_count:
        raise ValueError("Point count must equal immutable creation-time count")
    points = tuple(_vector(p, "point") for p in points)
    if not isinstance(previous_axes, (tuple, list)) or len(previous_axes) != dimensions.point_count - 1:
        raise ValueError("One explicit fallback axis per section required")
    axes = tuple(_vector(a, "previous_axis") for a in previous_axes)
    if any(abs(math.hypot(*a) - 1.0) > 1e-12 for a in axes):
        raise ValueError("Unit fallback axes required; no implicit normalization")
    sections = []
    for index, (start, end) in enumerate(zip(points, points[1:])):
        delta = tuple(b - a for a, b in zip(start, end))
        if not all(math.isfinite(v) for v in delta):
            raise ValueError("Nonfinite section displacement")
        length = math.hypot(*delta)
        if not math.isfinite(length) or length > dimensions.max_length_cm:
            raise ValueError("Section length exceeds its common maximum")
        # No epsilon/minimum length: every positive length remains positive.
        visible = length > 0.0
        axis = tuple(v / length for v in delta) if visible else axes[index]
        center = tuple(a * 0.5 + b * 0.5 for a, b in zip(start, end))
        sections.append(CylinderLayout(
            start, end, center, length, dimensions.diameters_cm[index],
            axis, visible, not visible,
        ))
    try:
        total = math.fsum(s.length_cm for s in sections)
    except OverflowError as error:
        raise ValueError("Nonfinite total chain length") from error
    if not math.isfinite(total):
        raise ValueError("Nonfinite total chain length")
    return PointChainLayout(dimensions, points, tuple(sections), total)


def create_layout(dimensions, points, *, initial_axes):
    """Create a supplied layout with explicit axes for initially zero sections.

    Initial axes are chosen by the caller, not inferred from zero endpoints.
    They do NOT resolve the unselected initial full-orientation/roll policy.
    """
    return _layout(dimensions, points, initial_axes)


def propose_layout(previous, points):
    """Return a whole replacement layout, or refuse without changing previous.

    Same frozen dimensions and diameter array are retained. No target solver,
    clamping, point projection or temporal interpolation is performed. The old
    snapshot is not a native pose receipt or an authenticated runtime instance.
    """
    if type(previous) is not PointChainLayout:
        raise ValueError("Previous point-chain layout required")
    return _layout(previous.dimensions, points, tuple(s.axis for s in previous.sections))


def _dot(a, b):
    return math.fsum(x * y for x, y in zip(a, b))


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


@dataclass(frozen=True)
class SectionFrame:
    """Right-handed frame: local +X along section, +Y transverse, +Z=X cross Y.

    Explicit inputs must already be orthonormal; no input-axis repair. This is
    a math convention, NOT an assumption about an Unreal cylinder asset axis.
    """

    axis: tuple
    transverse: tuple

    def __post_init__(self):
        axis = _vector(self.axis, "frame axis")
        transverse = _vector(self.transverse, "frame transverse")
        if (abs(math.hypot(*axis) - 1.0) > 1e-12
                or abs(math.hypot(*transverse) - 1.0) > 1e-12
                or abs(_dot(axis, transverse)) > 1e-12):
            raise ValueError("Explicit orthonormal section frame required")
        object.__setattr__(self, "axis", axis)
        object.__setattr__(self, "transverse", transverse)

    @property
    def binormal(self):
        return _cross(self.axis, self.transverse)


@dataclass(frozen=True)
class OrientedPointChain:
    layout: PointChainLayout
    frames: tuple

    @property
    def head_position(self):
        return self.layout.head_position

    @property
    def head_mount_frame(self):
        # Inherits the last section even when that section is zero/hidden.
        # Actual head asset rotation/translation offset is NOT supplied here.
        return self.frames[-1]


def _transport_frame(previous, target_axis):
    if target_axis == previous.axis:
        return previous
    cosine = _dot(previous.axis, target_axis)
    denominator = 1.0 + cosine
    # A 180-degree swing has no unique minimal-rotation axis. Near that
    # singularity refuse this proposal, never choose an arbitrary world up.
    if denominator <= 1e-8:
        raise ValueError("Antiparallel/near-antiparallel section jump requires an explicit path")
    swing = _cross(previous.axis, target_axis)
    first = _cross(swing, previous.transverse)
    second = _cross(swing, first)
    rotated = tuple(r + f + s / denominator
                    for r, f, s in zip(previous.transverse, first, second))
    # Reconstruct the COMPUTED transverse vector perpendicular to target_axis
    # to remove arithmetic drift. Does not project points or repair input frames.
    axial_residual = _dot(rotated, target_axis)
    transverse = tuple(v - axial_residual * n for v, n in zip(rotated, target_axis))
    norm = math.hypot(*transverse)
    if not math.isfinite(norm) or norm <= 1e-12:
        raise ValueError("Degenerate transported transverse direction")
    return SectionFrame(target_axis, tuple(v / norm for v in transverse))


def _orient_layout(layout, previous_frames):
    frames = []
    for section, previous in zip(layout.sections, previous_frames):
        if section.axis_retained:
            if section.axis != previous.axis:
                raise ValueError("Zero section fallback differs from retained full frame")
            frames.append(previous)  # Exact full frame retention, including roll.
        else:
            frames.append(_transport_frame(previous, section.axis))
    return OrientedPointChain(layout, tuple(frames))


def create_oriented_chain(dimensions, points, *, initial_frames):
    """Propose initial layout from explicit frames, including initially zero legs.

    Shortest-arc transport is a candidate policy, not an approved runtime twist
    controller. Initial frame values/roll must be chosen by the caller. Nothing
    guesses a full orientation from coincident points or neighbouring sections.
    """
    if type(dimensions) is not ChainDimensions:
        raise ValueError("Typed creation dimensions required")
    if (not isinstance(initial_frames, (tuple, list))
            or len(initial_frames) != dimensions.point_count - 1
            or any(type(f) is not SectionFrame for f in initial_frames)):
        raise ValueError("One explicit full initial frame per section required")
    layout = create_layout(dimensions, points, initial_axes=tuple(f.axis for f in initial_frames))
    return _orient_layout(layout, initial_frames)


def propose_oriented_chain(previous, points):
    """All-or-refuse new layout+frames with the SAME creation dimensions.

    No per-section changes are applied if any section fails. A frame follows
    its OWN previous frame, not the adjacent section's roll. No head aim joint,
    speed limit, continuous-path or collision guarantee is implemented.
    """
    if type(previous) is not OrientedPointChain:
        raise ValueError("Previous oriented chain required")
    if (len(previous.frames) != previous.layout.dimensions.point_count - 1
            or any(type(f) is not SectionFrame for f in previous.frames)):
        raise ValueError("Previous frame count/type differs from chain")
    layout = create_layout(previous.layout.dimensions, points,
                           initial_axes=tuple(f.axis for f in previous.frames))
    return _orient_layout(layout, previous.frames)
