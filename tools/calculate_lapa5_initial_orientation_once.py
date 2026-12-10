"""One explicitly authorized static orientation calculation; no Unreal or tests.

Historical fixture + saved initial quaternions; rotation-only approximation,
not a full affine/skin export. Refuses overwriting its one-run receipt.
"""

import hashlib
import json
import math
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "Saved/Lapa5InitialOrientation_20261205.json"


def main():
    if OUTPUT.exists():
        raise RuntimeError("Receipt exists; one calculation only")
    fixture_path = ROOT / "tools/fixtures/lapa5_claw_vertices.json"
    reference_path = ROOT / "Saved/Lapa5Twist_fe544039a91043d7bc9e62969c6745ec/Receipt.json"
    fixture = json.loads(fixture_path.read_text(encoding="utf-8"))["bones"]
    reference = json.loads(reference_path.read_text(encoding="utf-8"))["initial"]

    def dot(a, b):
        return math.fsum(x * y for x, y in zip(a, b))

    def unit(v):
        length = math.hypot(*v)
        if not math.isfinite(length) or length <= 1e-12:
            raise ValueError("Undefined direction")
        return tuple(x / length for x in v)

    def subtract(a, b):
        return tuple(x - y for x, y in zip(a, b))

    def cross(a, b):
        return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])

    def rotate(q, v):
        q = unit(q)
        # Normalized quaternion vector rotation: v + 2*w*(qv x v) + 2*(qv x (qv x v)).
        uv = cross(q[:3], v)
        uuv = cross(q[:3], uv)
        return tuple(v[i] + 2*q[3]*uv[i] + 2*uuv[i] for i in range(3))

    rows = []
    for saved, (contact, tip, edge0, edge1) in zip(reference, ((2, 1, 0, 3), (0, 2, 1, 3), (3, 1, 0, 2))):
        vertices = fixture[saved["bone"]]
        axis = unit(saved["axis"])
        longitudinal = unit(rotate(saved["q"], subtract(vertices[tip], vertices[contact])))
        edge = unit(rotate(saved["q"], subtract(vertices[edge1], vertices[edge0])))
        # The source closed radial is explicitly +Z; no attack-ring normal used.
        radial = (0.0, 0.0, 1.0)
        tangent_axis = unit(subtract(axis, tuple(dot(axis, radial)*x for x in radial)))
        edge_projected = unit(subtract(edge, tuple(dot(edge, radial)*x for x in radial)))
        roll = math.degrees(math.atan2(dot(radial, cross(tangent_axis, edge_projected)),
                                       dot(tangent_axis, edge_projected)))
        # A transverse edge has no preferred endpoint order: report modulo180.
        roll = (roll + 90) % 180 - 90
        tangential_longitudinal = subtract(longitudinal, tuple(dot(longitudinal, radial)*x for x in radial))
        rows.append(dict(
            bone=saved["bone"], contact_index=contact, tip_index=tip, transverse_edge_indices=[edge0, edge1],
            longitudinal_rig_unit=longitudinal, transverse_edge_rig_unit=edge,
            longitudinal_out_of_radial_plane_degrees=math.degrees(math.asin(max(-1, min(1, dot(longitudinal, axis))))),
            transverse_edge_to_orbit_axis_acute_degrees=math.degrees(math.atan2(math.hypot(*cross(edge, axis)), abs(dot(edge, axis)))),
            transverse_edge_roll_about_closed_radial_mod180_degrees=roll,
            longitudinal_tangential_fraction=math.hypot(*tangential_longitudinal),
        ))
    report = dict(
        scope="ONE authorized static initial-orientation calculation; no tests/PIE/asset application",
        sources={str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
                 for p in (fixture_path, reference_path)},
        method="Historical fixture vertex differences rotated by saved normalized initial bone quaternion; +Z closed radial; transverse edge compared to saved orbit axis, roll modulo180",
        rows=rows,
        limitations=[
            "Rotation-only: original imported scale approximately100 treated as uniform; tiny per-axis scale differences not represented",
            "No fresh mesh export/skin weights/current rig readback/render or collision test",
            "Orbit axes were originally calibrated FROM transverse edges: agreement is not independent artistic validation",
            "Near-radial contact-to-tip direction cannot stably identify azimuthal roll; transverse edge is the roll landmark",
            "Vertex-role indices are historical calibration choices, not newly accepted whole-base landmarks",
            "No pass/fail artistic tolerance was selected; report measurements only",
        ],
        assets_changed=False,
    )
    with OUTPUT.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, indent=2)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
