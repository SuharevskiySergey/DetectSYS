"""UNEXECUTED affine-to-TRS admission, no Unreal import or setter.

Input uses row-major matrices acting on column vectors. Quaternion encoding is
a pure mathematical xyzw candidate, NOT a verified Unreal pin/space binding.
Only positive scales and proper rotations are supported; no reflection repair.
"""

from dataclasses import dataclass
import math

from lapa5_eyelid_attachment_plane import _finite, _vector


@dataclass(frozen=True)
class TransformComponentsCandidate:
    translation: tuple
    rotation_matrix: tuple
    positive_scale: tuple
    normalized_column_dot_products: tuple
    rotation_determinant: float
    max_relative_reconstruction_residual: float
    admitted_tolerance: float


@dataclass(frozen=True)
class QuaternionTransformCandidate:
    translation: tuple
    quaternion_xyzw: tuple
    positive_scale: tuple
    max_rotation_reconstruction_residual: float
    admitted_tolerance: float


def encode_quaternion_trs(components):
    """Encode admitted rotation, then reconstruct to check matrix convention.

    Column-vector rotation convention, quaternion order xyzw. Does not encode
    rig-global/parent-local space or authenticate a module/bone identity. No UE
    object is created. Matrix round-trip is not engine/GPU parity verification.
    """
    if not isinstance(components, TransformComponentsCandidate):
        raise ValueError("Admitted positive-TRS components required")
    # Re-admit the supplied fields: dataclass construction is not authentication.
    if not isinstance(components.rotation_matrix, (tuple, list)) or len(components.rotation_matrix) != 3:
        raise ValueError("Three rotation rows required")
    rows = tuple(_vector(row, "rotation_row") for row in components.rotation_matrix)
    scales = _vector(components.positive_scale, "positive_scale")
    if any(v <= 0.0 for v in scales):
        raise ValueError("Positive scale required")
    linear = tuple(tuple(rows[r][c]*scales[c] for c in range(3)) for r in range(3))
    checked = decompose_positive_trs(linear, components.translation,
                                     tolerance=components.admitted_tolerance)
    # Do not require bit-identical repeated decomposition; use the re-admitted
    # numeric fields and recomputed diagnostics, not caller-supplied residuals.
    m = checked.rotation_matrix
    trace = m[0][0]+m[1][1]+m[2][2]
    if trace > 0.0:
        s = 2.0*math.sqrt(1.0+trace)
        q = ((m[2][1]-m[1][2])/s, (m[0][2]-m[2][0])/s,
             (m[1][0]-m[0][1])/s, s/4.0)
    else:
        # Stable largest-diagonal branch, including rotations near 180 degrees.
        i = max(range(3), key=lambda k: m[k][k])
        j, k = (i+1) % 3, (i+2) % 3
        radicand = 1.0+m[i][i]-m[j][j]-m[k][k]
        if radicand <= 0.0:
            raise ValueError("Invalid rotation-to-quaternion radicand")
        s = 2.0*math.sqrt(radicand)
        values = [0.0]*4
        values[i] = s/4.0
        values[j] = (m[j][i]+m[i][j])/s
        values[k] = (m[k][i]+m[i][k])/s
        values[3] = (m[k][j]-m[j][k])/s
        q = tuple(values)
    length = math.hypot(*q)
    if not math.isfinite(length) or length == 0.0:
        raise ValueError("Finite nonzero quaternion required")
    # Quaternion unit normalization is explicit encoding arithmetic, NOT repair
    # of an unadmitted sheared matrix. Round-trip below must still match input.
    q = tuple(v/length for v in q)
    x, y, z, w = q
    reconstructed = ((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
                     (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
                     (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)))
    residual = max(abs(reconstructed[r][c]-m[r][c]) for r in range(3) for c in range(3))
    if not math.isfinite(residual) or residual > checked.admitted_tolerance:
        raise ValueError("Quaternion rotation round-trip exceeds admission tolerance")
    return QuaternionTransformCandidate(checked.translation, q, checked.positive_scale,
                                         residual, checked.admitted_tolerance)


def decompose_positive_trs(linear_map, translation, *, tolerance=1e-10):
    """Refuse shear/reflection/singular maps instead of silently using FTransform.

    For A=R*diag(scale), column lengths give positive scales. Normalized columns
    must be orthogonal within an explicit admission tolerance. No Gram-Schmidt,
    polar decomposition, axis projection or handedness/sign correction occurs.
    Near-orthogonal matrices remain approximate: admission is NOT exact GPU/UE
    equivalence. Output is not an Unreal FTransform and cannot be sent to pins.
    """
    if not isinstance(linear_map, (tuple, list)) or len(linear_map) != 3:
        raise ValueError("Row-major 3x3 linear map required")
    a = tuple(_vector(row, "linear_map_row") for row in linear_map)
    origin = _vector(translation, "translation")
    admitted = _finite(tolerance, "tolerance")
    if not 0.0 <= admitted <= 1e-5:
        raise ValueError("Explicit TRS tolerance must lie in 0..0.00001")
    columns = tuple(tuple(a[r][c] for r in range(3)) for c in range(3))
    scales = tuple(math.hypot(*column) for column in columns)
    if any(not math.isfinite(s) or s <= 0.0 for s in scales):
        raise ValueError("Finite positive nonsingular scales required")
    basis = tuple(tuple(v/s for v in column) for column, s in zip(columns, scales))
    dots = tuple(math.fsum(x*y for x, y in zip(basis[i], basis[j]))
                 for i, j in ((0, 1), (0, 2), (1, 2)))
    if any(not math.isfinite(d) or abs(d) > admitted for d in dots):
        raise ValueError("Shear/nonorthogonal basis exceeds admission tolerance")
    x, y, z = basis
    cross = (x[1]*y[2]-x[2]*y[1], x[2]*y[0]-x[0]*y[2], x[0]*y[1]-x[1]*y[0])
    determinant = math.fsum(v*w for v, w in zip(cross, z))
    if not math.isfinite(determinant) or determinant <= 0.0 or abs(determinant-1.0) > admitted:
        raise ValueError("Proper rotation required; no reflection/sign repair")
    rotation = tuple(tuple(basis[c][r] for c in range(3)) for r in range(3))
    reconstructed = tuple(tuple(rotation[r][c]*scales[c] for c in range(3)) for r in range(3))
    denominator = max(abs(v) for row in a for v in row)
    residual = max(abs(reconstructed[r][c]/denominator-a[r][c]/denominator)
                   for r in range(3) for c in range(3))
    if not math.isfinite(residual) or residual > admitted:
        raise ValueError("TRS reconstruction exceeds tolerance")
    return TransformComponentsCandidate(origin, rotation, scales, dots,
                                         determinant, residual, admitted)
