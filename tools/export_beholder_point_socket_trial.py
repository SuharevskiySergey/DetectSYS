"""Create-only ASCII FBX export of the isolated point-chain trial rim."""

from pathlib import Path

from beholder_point_chain import SectionFrame
from beholder_point_chain_socket import prepare_trial_eye_and_rim
from beholder_point_chain_socket_mesh import socket_mesh_parts


NAME = "SM_BeholderPointSocketTrial"
OUTPUT = Path(__file__).resolve().parents[1] / "Saved/Generated/PointChain/FbxStructured" / (NAME + ".fbx")


def _array(key, values):
    values = tuple(values)
    return f'{key}: *{len(values)} {{\n   a: ' + ','.join(map(str, values)) + '\n  }'


def encode_fbx(parts):
    objects, connections = [], []
    for i, part in enumerate(parts):
        geo, model = 100000 + i * 2, 100001 + i * 2
        # Match the archived UE FBX axis convention: reflect Y and reverse winding.
        xyz = (format(v, '.17g') for x, y, z in part.vertices_cm for v in (x, -y, z))
        faces = (tuple(reversed(face)) for face in part.faces)
        polygon_indices = (v for face in faces for v in (*face[:-1], -face[-1]-1))
        objects.append(f''' Geometry: {geo}, "Geometry::{part.name}", "Mesh" {{
  GeometryVersion: 124
  {_array('Vertices', xyz)}
  {_array('PolygonVertexIndex', polygon_indices)}
  LayerElementSmoothing: 0 {{
   Version: 102
   Name: ""
   MappingInformationType: "ByPolygon"
   ReferenceInformationType: "Direct"
   {_array('Smoothing', (0 for _ in part.faces))}
  }}
  Layer: 0 {{
   Version: 100
   LayerElement: {{
    Type: "LayerElementSmoothing"
    TypedIndex: 0
   }}
  }}
 }}
 Model: {model}, "Model::{part.name}", "Mesh" {{
  Version: 232
  Shading: T
  Culling: "CullingOff"
 }}''')
        connections.extend((f' C: "OO",{geo},{model}', f' C: "OO",{model},0'))
    return '''; FBX 7.4.0 project file
FBXHeaderExtension: {
 FBXHeaderVersion: 1003
 FBXVersion: 7400
}
GlobalSettings: {
 Version: 1000
 Properties70: {
  P: "UpAxis", "int", "Integer", "",2
  P: "UpAxisSign", "int", "Integer", "",1
  P: "FrontAxis", "int", "Integer", "",1
  P: "FrontAxisSign", "int", "Integer", "",-1
  P: "CoordAxis", "int", "Integer", "",0
  P: "CoordAxisSign", "int", "Integer", "",1
  P: "UnitScaleFactor", "double", "Number", "",1
  P: "OriginalUnitScaleFactor", "double", "Number", "",1
 }
}
Documents: {
 Count: 1
 Document: 99999, "", "Scene" {
  Properties70: {
   P: "SourceObject", "object", "", ""
   P: "ActiveAnimStackName", "KString", "", "", ""
  }
  RootNode: 0
 }
}
References: {
}
''' + f'''Definitions: {{
 Version: 100
 Count: {2 * len(parts) + 1}
 ObjectType: "GlobalSettings" {{
  Count: 1
 }}
 ObjectType: "Geometry" {{
  Count: {len(parts)}
 }}
 ObjectType: "Model" {{
  Count: {len(parts)}
 }}
}}
Objects: {{
''' + '\n'.join(objects) + '\n}\nConnections: {\n' + '\n'.join(connections) + '\n}\n'


def main():
    # Isolated fixture, not a read of the live head. Round the historical
    # maximum radius at mesh scale 0.25 upward to a prototype 25.001 cm.
    _, rim = prepare_trial_eye_and_rim(
        eye_center_in_head_cm=(0, 0, 0), eye_radius_in_head_cm=25.001,
        twist_about_forward_degrees=0, socket_center=(0, 0, 0),
        socket_frame=SectionFrame((1, 0, 0), (0, 1, 0)),
    )
    visual, hulls = socket_mesh_parts(rim, mesh_name=NAME)
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    with OUTPUT.open('x', encoding='ascii', newline='\n') as stream:
        stream.write(encode_fbx((visual, *hulls)))
    print(f'{OUTPUT}: {len(hulls)} separate UCX parts; opening {2 * rim.opening_inradius_cm:.3f} cm across flats')


if __name__ == '__main__':
    main()
