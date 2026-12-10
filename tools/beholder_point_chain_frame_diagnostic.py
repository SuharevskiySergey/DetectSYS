"""Read and compare local section orientations without applying a pose."""

from dataclasses import dataclass
import math

from beholder_point_chain_unreal_track import (
    _owned_sections, _read_points, _require_leg_world, _section_frame_from_readback, _xyz,
)


@dataclass(frozen=True)
class SectionOrientationSnapshot:
    leg: object
    world: object
    sections: tuple
    points: tuple
    frames: tuple


def read_section_orientations(leg, expected_world):
    """Read the actual section mount frames, not frames reconstructed from point pairs."""
    import unreal

    editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    _require_leg_world(unreal, editor, leg, expected_world)
    published = _read_points(leg)
    ready, count, points = published
    sections = _owned_sections(leg, expected_world)
    if (ready is not True or type(count) is not int or count < 2
            or len(points) != count or len(sections) != count - 1):
        raise ValueError("Expected a published ready point-chain leg")

    frames = []
    for i, section in enumerate(sections):
        end, rotation = section.call_method("GetEndMount", ())
        if _xyz(end) != points[i + 1]:
            raise RuntimeError(f"Section {i} mount disagrees with its published endpoint")
        frames.append(_section_frame_from_readback(
            i, _xyz(unreal.MathLibrary.get_up_vector(rotation)),
            _xyz(unreal.MathLibrary.get_forward_vector(rotation)),
        ))

    _require_leg_world(unreal, editor, leg, expected_world)
    if _read_points(leg) != published or _owned_sections(leg, expected_world) != sections:
        raise RuntimeError("Point-chain state changed during orientation readback")
    return SectionOrientationSnapshot(leg, expected_world, sections, points, tuple(frames))


def compare_returned_section_orientations(before, after):
    """Report the full frame angle in degrees per section, without a pass tolerance."""
    if (before.leg != after.leg or before.world != after.world
            or before.sections != after.sections or before.points != after.points
            or len(before.frames) != len(after.frames) or len(before.frames) != len(before.sections)):
        raise ValueError("Orientation comparison requires the same leg, sections and published pose")

    angles = []
    for a, b in zip(before.frames, after.frames):
        # For two proper rotation matrices, their Frobenius distance is
        # sqrt(8) * sin(theta/2). This retains precision for small differences.
        distance = math.hypot(
            math.dist(a.axis, b.axis), math.dist(a.transverse, b.transverse),
            math.dist(a.binormal, b.binormal),
        )
        angles.append(math.degrees(2.0 * math.asin(min(1.0, distance / math.sqrt(8.0)))))
    return tuple(angles)
