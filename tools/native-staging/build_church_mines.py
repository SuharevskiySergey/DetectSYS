"""Create the Church Mines map in a fresh UE 5.9 staging project with Geometry Scripting.

Axes in centimetres: +X down the nave, +Y right, church floor at zero.
Only ordinary static meshes, a material and the level are needed at runtime.
"""
from math import cos, sin, pi, radians, ceil
from pathlib import Path
from random import Random
import unreal as u


ROOT = '/Game/ChurchMines'
MAP = ROOT + '/Lvl_ChurchMines'
rng = Random(375)
rand = rng.uniform
V = u.Vector
actors = u.get_editor_subsystem(u.EditorActorSubsystem)
levels = u.get_editor_subsystem(u.LevelEditorSubsystem)
editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
assets = u.EditorAssetLibrary


def spawn(cls, name, xyz, folder, yaw=0, pitch=0):
    a = actors.spawn_actor_from_class(cls, V(*xyz), u.Rotator(roll=0, pitch=pitch, yaw=yaw))
    a.set_actor_label(name)
    a.set_folder_path(folder)
    return a


def paint():
    mat = u.AssetToolsHelpers.get_asset_tools().create_asset(
        'M_Parish', ROOT, u.Material, u.MaterialFactoryNew())
    lib = u.MaterialEditingLibrary
    expr = lib.create_material_expression
    color = expr(mat, u.MaterialExpressionVertexColor, -850, -140)
    uv = expr(mat, u.MaterialExpressionTextureCoordinate, -850, 180)
    shader = expr(mat, u.MaterialExpressionCustom, -460, 0)
    pins = []
    for label in ('Pigment', 'LightLevel', 'SurfaceUV'):
        pin = u.CustomInput()
        pin.set_editor_property('input_name', label)
        pins.append(pin)
    shader.set_editor_property('inputs', pins)
    out = u.CustomOutput()
    out.set_editor_property('output_name', 'Glow')
    out.set_editor_property('output_type', u.CustomMaterialOutputType.CMOT_FLOAT3)
    shader.set_editor_property('additional_outputs', [out])
    shader.set_editor_property('output_type', u.CustomMaterialOutputType.CMOT_FLOAT3)
    shader.set_editor_property('code', """
        struct ParishGrain {
            float noise(float2 p) {
                float2 i = floor(p), f = smoothstep(0., 1., frac(p));
                float4 h = frac((dot(i,float2(1.,57.)) + float4(0.,1.,57.,58.))*.1031);
                h *= h + 33.33;
                h = frac(h * (h + h));
                return lerp(lerp(h.x,h.y,f.x),lerp(h.z,h.w,f.x),f.y);
            }
        } grain;
        float2 p = SurfaceUV;
        float n = .49*grain.noise(p*1.6) + .31*grain.noise(p*8.) + .20*grain.noise(p*49.);
        if (LightLevel < .001 && Pigment.r > Pigment.g*1.8 && Pigment.g > Pigment.b*1.35) {
            n += .23*(grain.noise(float2(p.x*2.,p.y*68.+n*4.))-.5);
        }
        if (LightLevel < .001 && Pigment.r > .06 && Pigment.r < Pigment.g*1.42 &&
            Pigment.r > Pigment.g && Pigment.g > Pigment.b && p.x>140.) {
            float2 bricks = p/float2(1.04,.43);
            bricks.x += floor(bricks.y)*.5;
            float2 edge = abs(frac(bricks)-.5);
            n -= .29*smoothstep(.454,.492,max(edge.x,edge.y));
        }
        Glow = Pigment * LightLevel * 12.;
        return Pigment * (.54 + .87*n);
    """)
    assert lib.connect_material_expressions(color, '', shader, 'Pigment')
    assert lib.connect_material_expressions(color, 'A', shader, 'LightLevel')
    assert lib.connect_material_expressions(uv, '', shader, 'SurfaceUV')
    assert lib.connect_material_property(shader, '', u.MaterialProperty.MP_BASE_COLOR)
    assert lib.connect_material_property(shader, 'Glow', u.MaterialProperty.MP_EMISSIVE_COLOR)
    rough = expr(mat, u.MaterialExpressionConstant, -280, 340)
    rough.set_editor_property('r', .84)
    assert lib.connect_material_property(rough, '', u.MaterialProperty.MP_ROUGHNESS)
    lib.recompile_material(mat)
    assert assets.save_loaded_asset(mat, False)
    return mat


def unit(d):
    return d / d.length()


def frame(d):
    z = unit(d)
    x = unit((V(0, 0, 1) if abs(z.z) < .98 else V(0, 1, 0)).cross(z))
    return x, z.cross(x), z


stone, trim, dark = '847b6d', 'c9b994', '47434a'
wood, oak, iron, gold = '5a3829', '875432', '29272a', 'cc9040'
slate, red, grass, rock = '394354', '842534', '62723c', '544f4d'
fire, blue, wine, amber = 'ffac49', '3570bb', 'be2645', 'f7bf53'

# The transverse flight fits between the two broken edges of the nave.
STEPS, RISE, TREAD = 6, 300, 100
MINE_Z = -STEPS * RISE
LANDING = 200 + STEPS * TREAD
TRACK_X, TRACK_MID, TRACK_LENGTH = 2750, LANDING+250, 3*4680


class Part:
    """One movable editor piece with flat-shaded faces and a local pivot."""
    def __init__(self):
        self.verts, self.norms, self.tris, self.colors, self.uv = [], [], [], [], []

    def face(self, points, tint, light=0, shade=1):
        first = len(self.verts)
        a, b, c = points[:3]
        normal = unit((b-a).cross(c-a))
        rgb = [(v/255)**2.2 * shade for v in bytes.fromhex(tint)]
        col = u.LinearColor(*rgb, light)
        axis, across, _ = frame(normal)
        for p in points:
            self.verts.append(p)
            self.norms.append(normal)
            self.colors.append(col)
            # Offset upright faces into the masonry band of the procedural UVs.
            self.uv.append(u.Vector2D(p.dot(axis)/100 + (256 if abs(normal.z)<.08 else 0),
                                      p.dot(across)/100))
        for i in range(2, len(points)):
            self.tris.append(u.IntVector(first, first+i, first+i-1))

    def prism(self, bottom, delta, tint, light=0):
        top = [p+delta for p in bottom]
        shade = rand(.82, 1.12)
        self.face(bottom[::-1], tint, light, shade)
        self.face(top, tint, light, shade)
        for i in range(len(bottom)):
            self.face([bottom[i-1], bottom[i], top[i], top[i-1]], tint, light, shade)

    def box(self, x, y, z, dx, dy, dz, tint, yaw=0, light=0):
        t = radians(yaw)
        a, b = V(cos(t), sin(t), 0)*(.5*dx), V(-sin(t), cos(t), 0)*(.5*dy)
        p = V(x, y, z-dz*.5)
        self.prism([p-a-b, p+a-b, p+a+b, p-a+b], V(0, 0, dz), tint, light)

    def beam(self, start, end, w, h, tint, sides=4, light=0):
        p, d = V(*start), V(*end)-V(*start)
        a, b, _ = frame(d)
        if sides == 4:
            a, b = a*(w*.5), b*(h*.5)
            base = [p-a-b, p+a-b, p+a+b, p-a+b]
        else:
            base = [p+a*(w*.5*cos(2*pi*i/sides))+b*(h*.5*sin(2*pi*i/sides))
                    for i in range(sides)]
        self.prism(base, d, tint, light)

    def lump(self, x, y, z, rx, ry, rz, tint, sides=7):
        # Two irregular courses with a broken crown and undercut base.
        rings = []
        for k in (-1, 1):
            ring = []
            for i in range(sides):
                t = (i+k*.19)*2*pi/sides
                scale = rand(.68, 1.16)
                ring.append(V(x+rx*scale*cos(t), y+ry*scale*sin(t), z+k*rz*rand(.28, .68)))
            rings.append(ring)
        lo, hi = rings
        for i in range(sides):
            for tri in ([lo[i], lo[i-1], V(x,y,z-rz)], [hi[i-1], hi[i], V(x,y,z+rz)],
                        [lo[i-1], lo[i], hi[i]], [lo[i-1], hi[i], hi[i-1]]):
                self.face(tri, tint, shade=rand(.76, 1.15))

    def save(self, name, pivot=(0,0,0)):
        data = u.GeometryScriptSimpleMeshBuffers()
        data.vertices = [p-V(*pivot) for p in self.verts]
        data.triangles, data.normals = self.tris, self.norms
        data.vertex_colors, data.uv0 = self.colors, self.uv
        dm = u.DynamicMesh()
        u.GeometryScript_MeshEdits.append_buffers_to_mesh(dm, data, 0, False)
        opts = u.GeometryScriptCreateNewStaticMeshAssetOptions()
        opts.enable_collision = True
        opts.collision_mode = u.CollisionTraceFlag.CTF_USE_COMPLEX_AS_SIMPLE
        opts.enable_recompute_normals = False
        opts.enable_recompute_tangents = True
        mesh, result = u.GeometryScript_NewAssetUtils.create_new_static_mesh_asset_from_mesh(
            dm, ROOT+'/Meshes/SM_'+name, opts)
        assert mesh, result
        mesh.set_material(0, material)
        assert assets.save_loaded_asset(mesh, False)
        u.log('CHURCH %s: %d triangles' % (name, len(self.tris)))
        return mesh

    def place(self, name, folder, pivot=(0,0,0)):
        return place(self.save(name, pivot), name, folder, pivot)


def place(mesh, name, folder, pos, yaw=0, pitch=0, roll=0):
    a = spawn(u.StaticMeshActor, name, pos, folder, yaw, pitch)
    a.static_mesh_component.set_static_mesh(mesh)
    if roll:
        a.set_actor_rotation(u.Rotator(roll=roll, pitch=pitch, yaw=yaw), False)
    return a


def lamp(name, pos, intensity=2800, radius=950, tint=(255,172,91)):
    a = spawn(u.PointLight, name, pos, 'Lights')
    c = a.get_component_by_class(u.PointLightComponent)
    c.set_mobility(u.ComponentMobility.MOVABLE)
    c.set_editor_property('cast_shadows', False)
    c.set_editor_property('intensity_units', u.LightUnits.LUMENS)
    c.set_editor_property('intensity', intensity*.42)
    c.set_editor_property('attenuation_radius', radius)
    c.set_editor_property('light_color', u.Color(*tint, 255))
    c.set_editor_property('source_radius', 24)


def create():
    global material
    project = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_dir()))
    assert (project/'StrideParity.uproject').exists() and not (project/'Content/ChurchMines').exists()
    assert not levels.is_in_play_in_editor() and not assets.does_asset_exist(MAP)
    assert levels.new_level(MAP, False)
    world = editor.get_editor_world()
    mode = assets.load_blueprint_class('/Game/BeholderPrototype/BP_BeholderPreviewGameMode')
    assert mode
    world.get_world_settings().set_editor_property('default_game_mode', mode)
    material = paint()
    spawn(u.PlayerStart, 'Arrival', (-3650,0,223), 'Arrival')
    build_scene()
    actors.set_selected_level_actors([])
    editor.set_level_viewport_camera_info(V(-3090, -360, 260), u.Rotator(roll=0,pitch=6,yaw=6))
    assert levels.save_current_level()
    u.log('CHURCH saved '+MAP)


def ring(m, center, radius, depth, tint, axis='x', count=32):
    x,y,z = center
    points = []
    for i in range(count):
        s = radius*cos(2*pi*i/count)
        points.append((x+(s if axis=='y' else 0), y+(s if axis=='x' else 0),
                       z+radius*sin(2*pi*i/count)))
    for i,p in enumerate(points):
        m.beam(points[i-1], p, depth, depth, tint)


def rose(m, x, z, radius):
    # Twelve alternating lancets, lead cames and a gilt central boss.
    for i in range(24):
        t = i*pi/12
        def spoke(angle, r):
            return V(x, r*cos(angle), z+r*sin(angle))
        a,b = spoke(t,radius),spoke(t+pi/12,radius)
        m.prism([V(x,0,z), a,b], V(6,0,0), [blue,wine,blue,amber][i%4], .24)
        m.beam((x+8,0,z), (x+8,a.y,a.z), 6, 6, iron)
    for r,w,col in ((radius+15,30,trim),(radius,9,gold),(.4*radius,8,iron)):
        ring(m,(x+5,0,z),r,w,col)
    for i in range(12):
        t = (i+.5)*pi/6
        ring(m,(x+9,.69*radius*cos(t),z+.69*radius*sin(t)),.17*radius,5,iron,count=12)
    m.beam((x-4,0,z),(x+18,0,z),radius*.38,radius*.38,amber,12,.5)


def church():
    m = Part()
    # Thick stone shell, open portal, actual reveals in the side elevations.
    for s in (-1,1):
        m.box(0,s*606,510,80,876,1020,stone)
        for x in range(0,4001,500):
            m.box(x,s*1090,474,90,150,948,stone)
            m.box(x,s*1130,148,132,226,296,dark)
            m.box(x,s*1130,300,146,234,24,trim)
            m.box(x,s*1090,950,116,170,42,trim)
            m.beam((x,s*940,0),(x,s*940,740),82,82,trim,10)
            for z,r,h in ((35,122,70),(89,100,38),(728,118,42),(766,142,34)):
                m.box(x,s*940,z, r,r,h,stone)
        for x in range(250,4000,500):
            y = 1000*s
            for side in (-1,1):
                m.box(x+side*170,y,510,160,72,1020,stone)
            m.box(x,y,155,180,72,310,stone)
            m.box(x,y,934,180,72,172,stone)
            m.box(x,y,310,223,117,24,trim)
            for dz in (0,170,340):
                for i in (-1,0,1):
                    m.box(x+i*56,y,395+dz,56,12,172,blue if i else (wine if dz!=170 else amber),light=.21)
                m.box(x,y,310+dz,180,24,10,iron)
            for i in (-1,1):
                m.box(x+i*28,y,565,7,25,510,iron)
                m.box(x+i*94,y,565,17,103,530,trim)
                m.beam((x+i*95,y,807),(x,y,963),112,18,trim)
            m.box(x,y,834,180,16,28,blue,light=.3)
            for i in (-1,1):
                # Pointed heads placed over the lintel on both faces.
                dy = 40*i
                m.prism([V(x-76,y+dy,848), V(x,y+dy,957), V(x+76,y+dy,848)],
                        V(0,4,0),blue,.19)
        for z in (85,985):
            m.box(2000,1000*s,z,4120,117,47,trim)
        m.beam((2000,0,1640),(2000,1140*s,976),4250,78,slate)
        m.beam((2000,0,1589),(2000,1040*s,982),4100,26,wood)
        for x in range(0,4001,500):
            prev = (x,s*940,770)
            for j in range(1,11):
                t = j*pi/20
                node = (x,s*940*cos(t),770+690*sin(t))
                m.beam(prev,node,45,41,trim)
                prev = node
            m.beam((x,s*940,780),(x,0,1550),39,36,wood)
        for x in (-54,4050):
            m.beam((x,0,1640),(x,1100*s,998),80,66,trim)
        m.box(-51,s*172,226,62,56,452,trim)
        m.beam((-53,s*172,440),(-53,0,650),66,52,trim)
        # Open paired oak doors and wrought strap hinges.
        for i in range(8):
            m.box(11+19*i,s*155,207,18,17,414,wood)
        for z in (44,204,370):
            m.box(78,155*s,z,161,22,14,iron)
    m.box(0,0,722,80,336,596,stone)
    m.box(4000,0,510,80,2072,1020,stone)
    for x in (-40,3960):
        m.prism([V(x,-1026,1020),V(x,1026,1020),V(x,0,1622)],V(80,0,0),stone)
    m.box(2000,0,1650,4300,65,57,dark)
    m.box(-44,0,1785,32,36,310,gold)
    m.box(-44,0,1830,32,184,32,gold)
    rose(m,-65,1000,249)
    rose(m,3934,986,298)
    m.place('SaintsNave','Church',(2000,0,0))

    m = Part()
    # Hand-laid flagstones stop at the irregular right-hand breach.
    for i in range(40):
        for j in range(-10,10):
            if 10<=i<=21 and (2 if i in (10,11,19,21) else 1)<=j<(8 if i in (10,17,21) else 9):
                continue
            m.box(i*100+50,j*100+50,-21,99,99,42,rng.choice([stone,'938977','998f80']))
    # Close all joints below the tiles, keeping the stairwell clear.
    for x,y,w,h in ((500,0,1000,2000),(3100,0,1800,2000),(1600,-450,1200,1100),(1600,950,1200,100)):
        m.box(x,y,-49,w,h,36,dark)
    for i in range(4):
        m.box(3610+i*46,0,8+16*i,720-i*92,1600-100*i,16,trim)
    m.box(3620,0,130,118,475,132,stone)
    m.box(3620,0,203,150,506,24,trim)
    m.box(3542,0,148,6,202,155,red)
    for x,y,z,w,h in ((3537,0,154,11,88),(3537,0,169,57,10),(3810,0,458,39,659),(3810,0,573,344,37)):
        m.box(x,y,z,25,w,h,gold)
    m.box(1650,0,2,3200,198,4,red)
    for s in (-1,1):
        m.box(1650,s*94,4,3200,4,2,gold)
        for j in range(4):
            y = s*(129+j*28)
            m.box(3620,y,249,10,10,68,trim)
            m.lump(3620,y,288,5,5,13,fire)
            m.box(3620,y,285,6,6,14,amber,light=1)
    m.place('ChancelAndFlags','Church',(2000,0,0))
    lamp('Votive', (3430,0,410),5800,1140)
    for x in (680,1840,2930):
        lamp('Clerestory',(x,0,590),5400,1370,(180,202,255))
        ch = Part()
        ch.box(x,0,1120,7,7,580,iron)
        for i in range(10):
            t = i*pi/5
            p = (x+141*cos(t),141*sin(t),804)
            ch.beam(p,(x+141*cos(t+pi/5),141*sin(t+pi/5),804),14,18,gold)
            ch.box(p[0],p[1],836,10,10,58,trim)
            ch.box(p[0],p[1],875,9,9,22,fire,light=1)
            if i%2==0:
                ch.beam(p,(x,0,1010),6,6,iron)
        ch.place('Crown'+str(x),'Church',(x,0,804))


def pew(length):
    m = Part()
    m.box(0,0,47,53,length,9,oak)
    m.box(-23,0,76,8,length,51,wood)
    m.box(-23,0,105,12,length+8,11,oak)
    m.box(0,0,24,8,length,11,wood)
    for s in (-1,1):
        y = s*(length/2-7)
        m.box(0,y,40,52,12,80,wood)
        m.box(0,y,81,57,16,8,oak)
        m.box(0,y,6,62,18,12,oak)
        m.box(-19,y,92,17,16,48,oak)
        m.box(-19,y,121,14,14,8,gold)
    return m.save('OakPew'+str(length))


def breach():
    benches, half = pew(592), pew(266)
    for i in range(14):
        x = 410+i*204
        place(benches,'WestPew%02d'%i,'Church/Pews',(x,-503,0))
        if x<1000 or x>2250:
            place(benches,'EastPew%02d'%i,'Church/Pews',(x,503,0))
    # Fallen benches on the edges, then lengthwise on individual treads.
    for i,(model,pos,yaw,pitch,roll) in enumerate([
            (half,(1060,766,-18),-8,-12,-4),(benches,(2184,510,-9),-9,6,3),
            (half,(1310,200,-54),18,-18,35),(half,(1820,817,-27),-14,12,-29),
            (half,(1490,255,-300),90,0,0),(half,(1710,455,-900),86,0,0),
            (half,(1407,1120,MINE_Z+34),0,-86,0)]):
        place(model,'FallenPew%02d'%i,'Church/Breach',pos,yaw,pitch,roll)
    m = Part()
    # +Y down, then +X through the side opening. Solid risers close the shaft.
    for i in range(STEPS):
        y = 200+i*TREAD
        top = -(i+1)*RISE
        m.box(1600,y+TREAD/2,top-(RISE+48)/2,500,TREAD,RISE+48,stone)
        m.box(1600,y+TREAD-7,top-8,500,14,16,trim)
        for x in (1374,1826):
            for j in range(5):
                m.lump(x+rand(-11,11),y+rand(14,83),top,rand(10,22),rand(10,17),rand(7,19),rock)
    m.box(1600,170,-RISE/2,500,60,RISE,stone)
    m.box(1600,150,-24,500,100,48,stone)
    m.box(1600,850,-665,500,100,1290,rock)
    m.box(1600,850,-42,500,100,50,stone)
    for s in (-1,1):
        x = 1600+s*425
        m.box(x,500,-128,350,800,206,rock)
        m.box(1600+s*286,500,MINE_Z/2-30,72,600,-MINE_Z,rock)
        for j in range(10):
            m.lump(x,146+78*j,-65,rand(147,195),rand(70,106),rand(61,89),stone)
        for j in range(6):
            m.box(1600+s*249,500,-180-j*300,22,600,29,dark)
    for i in range(95):
        x = rand(968,2240)
        y = rng.choice([rand(116,213),rand(895,961)])
        m.lump(x,y,-4,rand(7,36),rand(7,29),rand(9,33),rng.choice([stone,trim,dark]))
    # The landing is open toward the bottom step and the track, not straight ahead.
    m.box(1900,TRACK_MID,MINE_Z-30,1100,500,60,stone)
    m.box(1900,TRACK_MID,MINE_Z+539,1100,500,78,rock)
    m.box(1310,TRACK_MID,MINE_Z+250,80,500,500,rock)
    m.box(1900,LANDING+540,MINE_Z+250,1100,80,500,rock)
    m.box(2150,LANDING-40,MINE_Z+250,600,80,500,rock)
    m.place('TransverseDescent','Church/Breach',(1600,200,0))
    lamp('BreachGlow',(1610,532,-233),1750,722)
    lamp('ShaftGlow',(1600,663,-891),1620,745)
    lamp('FootOfStairs',(1680,TRACK_MID,MINE_Z+285),1550,725)


def coach():
    m = Part()
    m.box(0,0,84,214,377,26,wood)
    m.box(0,0,103,225,333,12,gold)
    m.box(0,0,112,210,325,9,wood)
    m.box(0,0,327,241,376,19,iron)
    m.box(0,0,339,219,349,11,wood)
    m.box(0,0,315,232,361,8,gold)
    m.box(-103,0,218,11,327,206,red)
    for s in (-1,1):
        y = 156*s
        m.box(0,y,218,210,12,206,wood)
        m.box(0,140*s,216,188,24,116,red)
        m.box(0,112*s,154,191,59,20,red)
        m.box(0,112*s,133,191,59,21,wood)
        m.box(103,113*s,160,12,103,105,red)
        m.box(103,113*s,216,15,103,7,gold)
        m.box(103,113*s,299,14,103,36,wood)
        for end in (-1,1):
            m.box(103,s*110+end*47,218,16,12,210,wood)
        m.beam((-156,y,53),(156,y,53),18,18,iron,10)
        for x in (-128,128):
            ring(m,(x,y,53),72,10,iron,count=24)
            ring(m,(x,y,53),65,8,oak,count=24)
            m.beam((x-15,y,53),(x+15,y,53),27,27,gold,12)
            for i in range(12):
                t = pi*i/6
                m.beam((x,y,53),(x,y+65*cos(t),53+65*sin(t)),6,6,oak)
        m.box(116,s*163,253,22,22,36,fire,light=.9)
        for z in (232,274):
            m.box(116,s*163,z,29,29,7,iron)
        m.beam((s*70,175,91),(s*70,480,54),10,10,wood)
    m.box(0,215,152,180,83,20,wood)
    m.box(0,183,184,180,12,64,wood)
    m.box(141,0,69,69,126,13,wood)
    m.box(192,0,24,44,126,12,oak)
    m.box(172,-73,166,138,9,111,red,-10)
    for x in (110,233):
        m.box(x,-73-(x-172)*.176,215,10,10,203,oak)
    m.box(172,-73,310,138,10,10,gold,-10)
    place(m.save('Coach'),'OpenCoach','Arrival',(-3650,0,0))


def tree(index):
    m = Part()
    top = rand(520,730)
    m.beam((0,0,-45),(0,0,top*.75),72,72,wood,9)
    for i in range(8):
        t = pi*i/4
        dx,dy = cos(t),sin(t)
        m.beam((dx*112,dy*112,-25),(0,0,73),34,44,wood,6)
        x,y,h = dx*rand(137,273),dy*rand(137,273),rand(.62,.96)*top
        m.beam((0,0,h*.55),(x,y,h),26,31,wood,7)
        for j in range(4):
            m.lump(x+rand(-92,92),y+rand(-92,92),h+rand(-38,105),rand(115,180),
                   rand(104,176),rand(124,192),rng.choice(['48562c','676b2a','797730','9e672f']))
    m.lump(0,0,top+40,235,243,226,'878135')
    return m.save('CopperBeech%d'%index)


def grounds():
    lawn = Part()
    # Four strips leave the entire church footprint hollow.
    for x,y,w,h in ((-2200,0,4400,10000),(5800,0,3600,10000),(2000,-3000,4000,4000),
                    (2000,3000,4000,4000)):
        lawn.box(x,y,-61,w,h,80,grass)
    for i in range(44):
        for j in range(-3,3):
            lawn.box(-100*i-50,j*90+45,-17,99,89,rand(17,22),rng.choice([stone,'a38e73','917e65']))
    for y in (-281,281):
        lawn.box(-2200,y,-14,4400,19,29,dark)
    for i in range(60):
        x,y = rand(-4110,7290),rand(-4600,4600)
        if abs(y)>1660 or (x<-880 and abs(y)>810):
            lawn.lump(x,y,-73,rand(145,403),rand(133,403),rand(76,145),'6c783d')
    lawn.place('Churchyard','Grounds')
    trees = [tree(i) for i in range(3)]
    for i,(x,y) in enumerate([(-2700,-1070),(-2040,1450),(-815,-1870),(-690,2550),
                               (2300,-2620),(3530,2110),(5670,30)]):
        place(trees[i%3],'Beech%02d'%i,'Grounds/Trees',(x,y,-21),rand(-180,180))
    fence = Part()
    for s in (-1,1):
        fence.box(1600,5000*s,140,12000,65,340,stone)
        fence.box(1600,5000*s,318,12000,91,17,trim)
        fence.box(-4400,s*2650,140,65,4700,340,stone)
        fence.box(-4400,s*2650,318,91,4700,17,trim)
        fence.box(-4400,s*300,188,128,122,420,stone)
        fence.box(-4400,s*300,400,145,139,21,trim)
        for x in range(-4400,7601,500):
            fence.box(x,5000*s,161,94,103,369,dark)
        for y in range(500,5000,500):
            for x in (-4400,7600):
                fence.box(x,y*s,161,103,94,369,dark)
    fence.box(7600,0,140,65,10000,340,stone)
    fence.box(7600,0,318,91,10000,17,trim)
    for y in range(-260,261,20):
        h = 358-.32*abs(y)
        fence.box(-4400,y,h/2-10,13,9,h+20,iron)
        fence.box(-4400,y,h,14,14,17,gold,45)
    for z in (35,201,259):
        fence.box(-4400,0,z,21,554,14,iron)
    fence.place('Enclosure','Grounds')
    # Continuous high blockers also contain a flying spectator above the wall.
    cube = assets.load_asset('/Engine/BasicShapes/Cube')
    bounds = [(-4430,0,2400,1,102,50),(7630,0,2400,1,102,50),(1600,5030,2400,122,1,50),
              (1600,-5030,2400,122,1,50),(1600,0,4850,122,102,1)]
    for i,(x,y,z,w,h,d) in enumerate(bounds):
        a = place(cube,'Boundary%d'%i,'Grounds/Bounds',(x,y,z))
        a.set_actor_scale3d(V(w,h,d))
        a.set_actor_hidden_in_game(True)
        a.static_mesh_component.set_visibility(False)
        a.static_mesh_component.set_cast_shadow(False)


def pit_room(name, rect, doors, high, masonry=False):
    # Door intervals are world coordinates: a shared wall is open on both sides.
    x0,y0,x1,y1 = rect
    cx,cy = (x0+x1)/2,(y0+y1)/2
    z = -1100
    m = Part()
    m.box(cx,cy,z-34,x1-x0,y1-y0,68,stone if masonry else '655447')
    m.box(cx,cy,z+high+36,x1-x0+80,y1-y0+80,72,rock)
    for side,axis,fixed,lo,hi,sign in [('W',0,x0,y0,y1,-1),('E',0,x1,y0,y1,1),
                                        ('S',1,y0,x0,x1,-1),('N',1,y1,x0,x1,1)]:
        def wall(a,b,bottom,top):
            if b<=a or top<=bottom:
                return
            t = (a+b)*.5
            v = fixed+sign*26
            col = stone if masonry else rock
            m.box(t if axis else v,v if axis else t,z+(bottom+top)*.5,
                  b-a if axis else 52,52 if axis else b-a,top-bottom,col)
            if bottom>0:
                return
            n = ceil((b-a)/164)
            for i in range(n):
                t = a+(i+.5)*(b-a)/n
                x,y = (t,fixed) if axis else (fixed,t)
                if masonry:
                    m.box(x,y,z+high/2,46,46,high,dark)
                else:
                    for j in range(3):
                        m.lump(x,y,z+(j+.5)*high/3,rand(64,125),rand(70,129),
                               high*.32,rng.choice([rock,'686059','403d42']))
        if side in doors:
            a,b = doors[side]
            wall(lo,a,0,high)
            wall(b,hi,0,high)
            wall(a,b,475,high)
        else:
            wall(lo,hi,0,high)
    if not masonry:
        for i in range(ceil((x1-x0)*(y1-y0)/65000)):
            m.lump(rand(x0,x1),rand(y0,y1),z+high+59,rand(142,327),rand(145,282),
                   rand(90,149),'484342')
    m.place(name,'Depths/Passages' if high==475 else 'Depths/Halls',(cx,cy,z))
    if high>475:
        lamp(name+'Fill',(cx,cy,z+high*.64),5200,1390,(127,163,194))


def rail_gallery(brace, cart):
    """One continuous six-metre gallery, with a sealed fall at each end."""
    x, z = TRACK_X, MINE_Z
    first, last = TRACK_MID-TRACK_LENGTH//2, TRACK_MID+TRACK_LENGTH//2
    m = Part()
    m.box(x,TRACK_MID,z-35,600,TRACK_LENGTH,70,'655447')
    m.box(x,TRACK_MID,z+540,600,TRACK_LENGTH,80,rock)
    for s,door in ((-1,LANDING),(1,2300)):
        for start,end in ((first,door),(door+500,last)):
            m.box(x+s*332,(start+end)/2,z+250,64,end-start,500,rock)
            for y in range(start+92,end-80,164):
                for h in (65,250,436):
                    m.lump(x+s*326,y,z+h,rand(60,97),rand(104,166),rand(145,190),
                           rng.choice([rock,'686059','403d42']))
        m.box(x+s*78,TRACK_MID,z+24,13,TRACK_LENGTH,18,iron)
        m.box(x+s*78,TRACK_MID,z+34,18,TRACK_LENGTH,5,'97918d')
    for y in range(first+36,last,76):
        m.box(x,y,z+8,239,27,16,wood,rand(-3,3))
    m.place('LongRailGallery','Depths/Railway',(x,TRACK_MID,z))
    for sign,end,name in ((1,first,'SouthFall'),(-1,last,'NorthFall')):
        fall = Part()
        fall.box(x,end-sign*35,z+250,660,70,540,rock)
        for row in range(4):
            for i in range(6):
                fall.lump(x-260+i*104,end+sign*rand(15,105),z+row*135+38,
                          rand(90,160),rand(130,198),rand(143,213),rng.choice([stone,rock,dark]))
        for i in range(42):
            d = rand(169,569)
            fall.lump(x+rand(-269,269),end+sign*d,z,rand(35,91),rand(52,105),
                      (627-d)*rand(.22,.64),rng.choice([dark,rock,stone]))
        fall.beam((x-277,end+sign*405,z+24),(x+195,end+sign*193,z+321),43,54,oak)
        fall.beam((x+220,end+sign*372,z+9),(x+93,end+sign*202,z+371),39,37,wood)
        fall.place(name,'Depths/Railway',(x,end,z))
        lamp(name+'Light',(x+110,end+sign*516,z+285),1450,692,(165,189,216))
    for j,y in enumerate(range(first+560,last-455,340)):
        if LANDING-95<y<LANDING+595 or 2205<y<2895:
            continue
        post = place(brace,'RailSupport%02d'%j,'Depths/Timbers',(x,y,z),90)
        post.set_actor_scale3d(V(1,1.23,1.1))
        if j%2==0:
            lamp('RailLamp%02d'%j,(x-116,y,z+310),1240,677)
    for y in (TRACK_MID,2550):
        lamp('JunctionLamp',(x,y,z+342),1850,734)
    place(cart,'LoadedCart','Depths/Railway',(x,TRACK_MID-1850,z+36.5),90)


def mining():
    # Keep the original rooms in their local layout. The west crypt door now
    # opens onto the opposite wall of the gallery, 15 m beyond the stairs.
    before = set(actors.get_all_level_actors())
    rail = (300,800)
    west,east = (3100,3600),(5800,6300)
    loop = (-2650,-2150)
    pit_room('Crypt',(2650,-250,4050,1350),dict(W=rail,E=rail,S=west),701,True)
    pit_room('Haulage',(4050,300,5250,800),dict(W=rail,E=rail),475)
    pit_room('HoistHall',(5250,-250,6850,1350),dict(W=rail,E=rail,S=east),816)
    pit_room('BlindDrift',(6850,300,8500,800),dict(W=rail),475)
    pit_room('OldCut',(3100,-1800,3600,-250),dict(N=west,S=west),475)
    pit_room('Stores',(2700,-3000,4000,-1800),dict(N=west,E=loop),604)
    pit_room('Crosscut',(4000,-2650,5300,-2150),dict(W=loop,E=loop),475)
    pit_room('PumpGallery',(5800,-1800,6300,-250),dict(N=east,S=east),475)
    pit_room('DeepStope',(5300,-4200,7550,-1800),dict(N=east,W=loop),926)
    m = Part()
    for s in (-1,1):
        m.box(0,s*185,198,42,42,396,wood)
        m.box(0,s*185,51,48,48,102,iron)
        m.beam((0,s*185,253),(0,s*65,396),27,31,oak)
        m.box(0,s*185,333,47,47,12,iron)
    m.box(0,0,408,60,452,39,oak)
    m.box(0,0,443,78,460,31,wood)
    m.box(0,131,353,7,7,78,iron)
    m.box(0,131,300,24,24,41,fire,light=.85)
    for z in (277,324):
        m.box(0,131,z,31,31,6,iron)
    brace = m.save('CribAndLamp')
    for x,y,yaw,n in [(4090,550,0,5),(6900,550,0,6),(3350,-1740,90,6),
                      (6050,-1740,90,6),(4050,-2400,0,5)]:
        for j in range(n):
            a,b = x+(0 if yaw else j*274),y+(j*274 if yaw else 0)
            place(brace,'PitProp','Depths/Timbers',(a,b,-1100),yaw)
            if j%2==0:
                lamp('OilLamp',(a-(95 if yaw else 0),b+(0 if yaw else 95),-823),880,538)
    m = Part()
    for x,y in [(2910,42),(2910,1050),(3780,42),(3780,1050)]:
        m.beam((x,y,-1100),(x,y,-399),89,89,trim,8)
        for z in (-1050,-460):
            m.box(x,y,z,140,140,100,stone)
    for x in (5580,6540):
        for y in (35,1060):
            m.box(x,y,-692,62,62,816,wood)
            for z in (-967,-492):
                m.box(x,y,z,70,70,34,iron)
        m.box(x,550,-420,78,1550,84,oak)
    for y in (35,1060):
        m.box(6050,y,-488,1510,78,67,wood)
    for j in range(13):
        m.box(6040,812+j*36,-445,1400,34,18,oak)
    for x in (5450,6040,6640):
        m.box(x,823,-382,18,18,123,wood)
    m.box(6040,823,-322,1270,19,19,oak)
    for x,y in ((5720,-3210),(6840,-2360),(6960,-3630)):
        for i in range(5):
            r = rand(145,227) if 0<i<4 else 279
            m.lump(x,y,-1000+i*184,r,r,258,rock)
    for i in range(36):
        m.lump(rand(5510,7390),rand(-4030,-2790),-1114,rand(44,121),rand(49,124),rand(31,107),rock)
    m.place('PillarsAndLoft','Depths',(5100,-1150,-1100))
    lamp('Ochre',(6630,-3440,-751),4050,1050)
    lamp('StopeEntry',(5730,-2170,-762),2180,815)
    lamp('LoftLamp',(5990,909,-648),3170,935)
    lamp('StoreLamp',(3600,-2660,-858),2200,750)
    m = Part()
    m.box(0,0,64,227,196,23,iron)
    for s in (-1,1):
        for j in range(4):
            m.box(0,s*91,87+j*29,222,13,28,wood)
            m.box(s*105,0,87+j*29,14,174,28,oak)
        for t in (-1,1):
            m.box(s*97,t*98,131,22,10,139,iron)
            m.beam((s*69,t*78-11,31),(s*69,t*78+11,31),62,62,iron,12)
            m.beam((s*69,t*78-15,31),(s*69,t*78+15,31),23,23,stone,10)
    for i in range(14):
        m.lump(rand(-77,77),rand(-56,56),178,34,33,rand(25,63),dark)
    cart = m.save('OreCart')
    m = Part()
    m.box(0,0,64,137,137,128,wood)
    for s in (-1,1):
        for z in (8,119):
            m.box(0,s*68,z,147,14,17,oak)
            m.box(s*68,0,z,14,147,17,oak)
        m.beam((-66,s*70,13),(66,s*70,115),11,14,oak)
    crate = m.save('Crate')
    for i,(x,y,z) in enumerate([(2910,-2080,0),(2910,-2240,0),(2910,-2210,128),
                                (3740,-2780,0),(3560,-2780,0),(5500,1160,0),(5670,1170,0)]):
        place(crate,'Supply%02d'%i,'Depths/Stores',(x,y,-1100+z),rand(-6,6))
    offset = V(TRACK_X+300-2650,2000,MINE_Z+1100)
    for a in actors.get_all_level_actors():
        if a not in before:
            pose = a.get_actor_transform()
            pose.translation = pose.translation + offset
            assert actors.set_actor_transform(a,pose)
    rail_gallery(brace,cart)


def lighting():
    spawn(u.SkyAtmosphere,'AutumnSky',(0,0,0),'Lights')
    sun = spawn(u.DirectionalLight,'LateSun',(0,0,2800),'Lights',-37,-32)
    c = sun.get_component_by_class(u.DirectionalLightComponent)
    c.set_mobility(u.ComponentMobility.MOVABLE)
    c.set_editor_property('atmosphere_sun_light',True)
    c.set_editor_property('intensity',5.7)
    c.set_editor_property('light_color',u.Color(255,228,194,255))
    sky = spawn(u.SkyLight,'Daylight',(0,0,2500),'Lights')
    c = sky.get_component_by_class(u.SkyLightComponent)
    c.set_mobility(u.ComponentMobility.MOVABLE)
    c.set_editor_property('real_time_capture',True)
    c.set_editor_property('intensity',.89)
    fog = spawn(u.ExponentialHeightFog,'Mist',(0,0,-200),'Lights')
    c = fog.get_component_by_class(u.ExponentialHeightFogComponent)
    c.set_editor_property('fog_density',.019)
    c.set_editor_property('start_distance',690)
    c.set_editor_property('fog_height_falloff',.31)


def build_scene():
    coach()
    grounds()
    church()
    breach()
    mining()
    lighting()


create()
