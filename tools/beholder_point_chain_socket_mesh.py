"""Mesh data for a trial socket FBX; no Blender/Unreal dependencies or file I/O."""

from dataclasses import dataclass
import re

from beholder_point_chain_socket import SocketRim


@dataclass(frozen=True)
class MeshPart:
    name: str
    vertices_cm: tuple
    faces: tuple


# Vertex order from make_socket_rim: back and front, each inner[i],
# inner[j], outer[j], outer[i]. The two radial walls are hull-only.
_EXTERIOR_FACES = ((0, 1, 2, 3), (7, 6, 5, 4), (1, 0, 4, 5), (3, 2, 6, 7))
_HULL_FACES = _EXTERIOR_FACES + ((2, 1, 5, 6), (0, 3, 7, 4))


def socket_mesh_parts(rim, *, mesh_name="SM_BeholderPointSocketTrial"):
    """Return one welded visual rim and separate closed UCX mesh parts.

    Keep the shared frame and convert centimeters exactly once when exporting.
    Importer recognition and the cooked collision are not verified here.
    """
    if type(rim) is not SocketRim or not 3 <= len(rim.hull_vertices) <= 128:
        raise ValueError("Generated socket rim required")
    if not isinstance(mesh_name, str) or not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", mesh_name):
        raise ValueError("Use an FBX-safe render mesh name")

    indices = {}
    render_faces = []
    hulls = []
    for i, vertices in enumerate(rim.hull_vertices):
        if len(vertices) != 8 or len(set(vertices)) != 8:
            raise ValueError("Expected eight distinct vertices per convex piece")
        remap = tuple(indices.setdefault(vertex, len(indices)) for vertex in vertices)
        render_faces.extend(tuple(remap[j] for j in face) for face in _EXTERIOR_FACES)
        hulls.append(MeshPart(f"UCX_{mesh_name}_{i:02d}", vertices, _HULL_FACES))

    return MeshPart(mesh_name, tuple(indices), tuple(render_faces)), tuple(hulls)
