"""turtlebot3_world (linorobot2_gazebo/models/turtlebot3_world/model.sdf) as a Brio room:
scene.xml (MJCF), scene.usd, assets/. Geometry read from the SDF; the two COLLADA meshes
(inch units, scaled in the SDF) become primitives: hexagon.dae a 6-sided prism mesh,
wall.dae (a hexagonal ring, not convex) six boxes."""
import math, os, re, sys, json
import numpy as np
import xml.etree.ElementTree as ET

SDF = sys.argv[1]; OUT = sys.argv[2]
INCH = 0.0254
os.makedirs(f'{OUT}/assets', exist_ok=True)
root = ET.parse(SDF).getroot()
link_pose = [float(v) for v in root.find('.//link[@name="symbol"]/pose').text.split()] if root.find('.//link[@name="symbol"]/pose') is not None else [0]*6
cyl, hexes, wall = [], [], None
for link in root.iter('link'):
    for c in link.findall('collision'):
        pose = [float(v) for v in c.find('pose').text.split()]
        g = c.find('geometry')
        if g.find('cylinder') is not None:
            cyl.append((c.get('name'), pose, float(g.find('cylinder/radius').text), float(g.find('cylinder/length').text)))
        else:
            uri = g.find('mesh/uri').text; s = float(g.find('mesh/scale').text.split()[0])
            if 'hexagon' in uri: hexes.append((c.get('name'), pose, s))
            else: wall = (c.get('name'), pose, s)
print(len(cyl), 'cylinders', len(hexes), 'hexagons', 'wall', wall)

# hexagon.dae: prism, vertices at radius 57.735 in, angles 0,60,..., z 0..100 in
def hex_prism(scale):
    R = 57.735 * INCH * scale; H = 100 * INCH * scale
    ring = [(R*math.cos(math.radians(a)), R*math.sin(math.radians(a))) for a in range(0, 360, 60)]
    return ring, H
# wall.dae: ring between radius 461.88 and 519.615 in, vertices at 30,90,..., z 0..200 in
def wall_boxes(pose, scale):
    Ri = 461.88 * INCH * scale; Ro = 519.615 * INCH * scale; H = 200 * INCH * scale
    yaw = pose[5]; out = []
    for k in range(6):
        a0 = math.radians(30 + 60*k) + yaw; a1 = a0 + math.radians(60); am = (a0 + a1) / 2
        ap_i = Ri * math.cos(math.radians(30)); ap_o = Ro * math.cos(math.radians(30))
        length = 2 * Ro * math.sin(math.radians(30))       # outer edge length
        thick = ap_o - ap_i; r = (ap_o + ap_i) / 2
        out.append(dict(name=f'wall_{k+1}', pos=(pose[0] + r*math.cos(am), pose[1] + r*math.sin(am), pose[2] + H/2),
                        half=(thick/2, length/2, H/2), yaw=am))
    return out

def write_obj(path, ring, H):
    with open(path, 'w') as f:
        for z in (0.0, H):
            for x, y in ring: f.write(f'v {x:.5f} {y:.5f} {z:.5f}\n')
        n = len(ring)
        f.write('f ' + ' '.join(str(i) for i in range(n, 0, -1)) + '\n')            # bottom
        f.write('f ' + ' '.join(str(i) for i in range(n+1, 2*n+1)) + '\n')          # top
        for i in range(n):
            j = (i+1) % n
            f.write(f'f {i+1} {j+1} {j+1+n} {i+1+n}\n')

# ---------- MJCF
objects = []
def obj(name, lo, hi, yaw=0.0):
    objects.append(dict(name=name, position=[round((a+b)/2, 4) for a, b in zip(lo, hi)],
                        size=[round(b-a, 4) for a, b in zip(lo, hi)], yaw=round(yaw, 5), movable=False))
m = ['<mujoco model="turtlebot3_world">', '  <compiler angle="radian" meshdir="assets"/>', '  <option timestep="0.002"/>',
     '  <visual><headlight ambient="0.5 0.5 0.5" diffuse="0.6 0.6 0.6"/></visual>', '  <asset>']
scales = sorted({h[2] for h in hexes})
for s in scales:
    ring, H = hex_prism(s); name = f'hexagon_{str(s).replace(".", "_")}'
    write_obj(f'{OUT}/assets/{name}.obj', ring, H)
    m.append(f'    <mesh name="{name}" file="{name}.obj"/>')
m += ['  </asset>', '  <worldbody>',
      '    <light name="sun" pos="0 0 10" dir="0 0 -1" directional="true"/>',
      '    <geom name="floor" type="plane" size="15 15 0.1" rgba="0.8 0.8 0.8 1"/>']
cyl = [(f'{i+1}', pose, r, l) for i, (_n, pose, r, l) in enumerate(cyl)]
hexes = [(f'{i+1}', pose, s) for i, (_n, pose, s) in enumerate(hexes)]
for name, pose, r, l in cyl:
    m.append(f'    <body name="pillar_{name}" pos="{pose[0]} {pose[1]} {pose[2]}">'
             f'<geom name="pillar_{name}" type="cylinder" size="{r} {l/2}" rgba="1 1 1 1"/></body>')
    obj(f'pillar_{name}', (pose[0]-r, pose[1]-r, pose[2]-l/2), (pose[0]+r, pose[1]+r, pose[2]+l/2))
for name, pose, s in hexes:
    mesh = f'hexagon_{str(s).replace(".", "_")}'
    m.append(f'    <body name="hexagon_{name}" pos="{pose[0]} {pose[1]} {pose[2]}">'
             f'<geom name="hexagon_{name}" type="mesh" mesh="{mesh}" rgba="0.1 0.6 0.2 1"/></body>')
    ring, H = hex_prism(s); xs = [p[0] for p in ring]; ys = [p[1] for p in ring]
    obj(f'hexagon_{name}', (pose[0]+min(xs), pose[1]+min(ys), max(pose[2], 0.0)), (pose[0]+max(xs), pose[1]+max(ys), pose[2]+H))
boxes = wall_boxes(wall[1], wall[2])
for b in boxes:
    m.append(f'    <body name="{b["name"]}" pos="{b["pos"][0]:.4f} {b["pos"][1]:.4f} {b["pos"][2]:.4f}" euler="0 0 {b["yaw"]:.5f}">'
             f'<geom name="{b["name"]}" type="box" size="{b["half"][0]:.4f} {b["half"][1]:.4f} {b["half"][2]:.4f}" rgba="1 1 1 1"/></body>')
    top = b['pos'][2] + b['half'][2]
    objects.append(dict(name=b['name'], position=[round(b['pos'][0], 4), round(b['pos'][1], 4), round(top/2, 4)],
                        size=[round(2*b['half'][0], 4), round(2*b['half'][1], 4), round(top, 4)], yaw=round(b['yaw'], 5), movable=False))
m += ['  </worldbody>', '</mujoco>']
json.dump({'objects': objects}, open(f'{OUT}/report.json', 'w'), indent=1)
open(f'{OUT}/scene.xml', 'w').write('\n'.join(m) + '\n')

# ---------- USD
from pxr import Usd, UsdGeom, Gf
stage = Usd.Stage.CreateNew(f'{OUT}/scene.usd')
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(stage, 1.0)
world = UsdGeom.Xform.Define(stage, '/World'); stage.SetDefaultPrim(world.GetPrim())
fl = UsdGeom.Mesh.Define(stage, '/World/floor')
fl.CreatePointsAttr([(-15, -15, 0), (15, -15, 0), (15, 15, 0), (-15, 15, 0)]); fl.CreateFaceVertexCountsAttr([4]); fl.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
fl.CreateDisplayColorAttr([(0.8, 0.8, 0.8)])
for name, pose, r, l in cyl:
    c = UsdGeom.Cylinder.Define(stage, f'/World/pillar_{name}'); c.CreateRadiusAttr(r); c.CreateHeightAttr(l); c.CreateAxisAttr('Z')
    c.AddTranslateOp().Set(Gf.Vec3d(*pose[:3])); c.CreateDisplayColorAttr([(1, 1, 1)])
for name, pose, s in hexes:
    ring, H = hex_prism(s); n = len(ring)
    h = UsdGeom.Mesh.Define(stage, f'/World/hexagon_{name}')
    h.CreatePointsAttr([(x, y, 0.0) for x, y in ring] + [(x, y, H) for x, y in ring])
    counts = [n, n] + [4]*n; idx = list(range(n-1, -1, -1)) + list(range(n, 2*n))
    for i in range(n):
        j = (i+1) % n; idx += [i, j, j+n, i+n]
    h.CreateFaceVertexCountsAttr(counts); h.CreateFaceVertexIndicesAttr(idx)
    h.AddTranslateOp().Set(Gf.Vec3d(*pose[:3])); h.CreateDisplayColorAttr([(0.1, 0.6, 0.2)])
UsdGeom.Xform.Define(stage, '/World/wall')
for b in boxes:
    c = UsdGeom.Cube.Define(stage, f'/World/wall/{b["name"]}'); c.CreateSizeAttr(1.0)
    c.AddTranslateOp().Set(Gf.Vec3d(*b['pos'])); c.AddRotateZOp().Set(math.degrees(b['yaw']))
    c.AddScaleOp().Set(Gf.Vec3f(2*b['half'][0], 2*b['half'][1], 2*b['half'][2])); c.CreateDisplayColorAttr([(1, 1, 1)])
stage.GetRootLayer().Save()

# ---------- check it loads, and a top-down occupancy print at lidar height
import mujoco
model = mujoco.MjModel.from_xml_path(f'{OUT}/scene.xml'); data = mujoco.MjData(model); mujoco.mj_forward(model, data)
print('mujoco ok: bodies', model.nbody, 'geoms', model.ngeom)
z = 0.405; N = 33; span = 3.6
for iy in range(N):
    y = span - 2*span*iy/(N-1); row = ''
    for ix in range(N*2):
        x = -span + 2*span*ix/(2*N-1)
        gid = np.zeros(1, dtype=np.int32)
        d = mujoco.mj_ray(model, data, np.array([x, y, 3.0]), np.array([0, 0, -1.0]), None, 1, -1, gid)
        row += '#' if (d >= 0 and 3.0 - d > z) else '.'
    print(row)
