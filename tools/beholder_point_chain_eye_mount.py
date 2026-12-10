"""Calculate a fixed head mount and a separate eye-only sphere, without Unreal.

Inputs describe the eyeball in head-actor local centimeters, AFTER internal
mesh/component transforms and BEFORE the new head attachment scale. Do not
use the whole skeletal mesh bounds or the imported bone scale as a radius.
"""

from dataclasses import dataclass
import math

from beholder_point_chain import _number, _vector


@dataclass(frozen=True)
class EyeMountCalibration:
    head_relative_translation_cm: tuple[float, float, float]
    head_local_x_in_mount: tuple[float, float, float]
    head_local_y_in_mount: tuple[float, float, float]
    head_local_z_in_mount: tuple[float, float, float]
    head_relative_scale: float
    collider_radius_in_mount_cm: float

    @property
    def collider_center_in_mount_cm(self):
        return (0.0, 0.0, 0.0)


def calibrate_eye_mount(*, eye_center_in_head_cm, eye_radius_in_head_cm,
                        head_relative_scale, twist_about_forward_degrees):
    """Align head +Z with HeadMount +Z; cancel the rotated eye-center offset.

    This is for the Blueprint cylinder convention (+Z), not the math model's
    SectionFrame (+X). The caller must establish the source head's +Z forward
    and choose a fixed twist. No Euler/Rotator convention is assumed here.
    """
    x, y, z = _vector(eye_center_in_head_cm, "head-local eye center")
    radius = _number(eye_radius_in_head_cm, "head-local eye radius")
    scale = _number(head_relative_scale, "relative head scale")
    twist = _number(twist_about_forward_degrees, "fixed forward twist")
    if radius <= 0.0 or scale <= 0.0:
        raise ValueError("Positive eye radius and positive uniform scale required")

    angle = math.radians(math.remainder(twist, 360.0))
    c, s = math.cos(angle), math.sin(angle)
    translation = (-scale * (c * x - s * y), -scale * (s * x + c * y), -scale * z)
    mount_radius = radius * scale
    if not all(math.isfinite(v) for v in (*translation, mount_radius)) or mount_radius <= 0.0:
        raise ValueError("Invalid mount geometry at the supplied scale")
    return EyeMountCalibration(
        translation, (c, s, 0.0), (-s, c, 0.0), (0.0, 0.0, 1.0), scale, mount_radius,
    )
