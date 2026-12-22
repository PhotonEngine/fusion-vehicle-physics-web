# Usage, from the repository root: "C:\Program Files\Blender Foundation\Blender 5.1\blender.exe" --background --factory-startup --disable-autoexec --python tools/car-convert/convert.py -- [blends_dir] [out_dir]
#
# Converts Quaternius's Cars Pack (references/quaternius-cars/Blends/*.blend by default) to web/cars/<Name>.glb for
# the page: +Y up, metres, the car facing -Z like the physics car (the .blend cars face -Y), left at -X. Each car is
# five nodes with no rotation or scale: Body (origin on the ground under the car's middle) and Wheel_FL, Wheel_FR,
# Wheel_RL, Wheel_RR, each with its origin at the wheel's centre (axle along X). The pack's two rear wheels are one
# object (<Name>_BackWheels): it is split into its two loose parts. Every material becomes one glTF PBR material from
# the colour, metallic and roughness the file renders with (the active output's Principled BSDF); the body colour is
# renamed Paint. No textures, UVs or lights.
import os
import sys

import bmesh
import bpy
from mathutils import Matrix, Vector

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
args = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []
SRC = args[0] if len(args) > 0 else os.path.join(ROOT, 'references', 'quaternius-cars', 'Blends')
OUT = args[1] if len(args) > 1 else os.path.join(ROOT, 'web', 'cars')

# Each car's body colour (the material renamed Paint).
PAINT = {
    'Cop': 'White',
    'NormalCar1': 'Blue',
    'NormalCar2': 'LightBlue',
    'SUV': 'White',
    'SportsCar': 'Orange',
    'SportsCar2': 'White',
    'Taxi': 'Yellow',
}
# A half turn about Z: the car then faces +Y, which the exporter's +Y up makes -Z.
TURN = Matrix.Rotation(3.141592653589793, 4, 'Z')


def bounds_centre(mesh):
    lo = Vector([min(v.co[i] for v in mesh.vertices) for i in range(3)])
    hi = Vector([max(v.co[i] for v in mesh.vertices) for i in range(3)])
    return (lo + hi) / 2


def keep_side(obj, positive_x):
    """Deletes the vertices of obj's mesh on the other side of x = 0 (its loose parts are one per side)."""
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.delete(bm, geom=[v for v in bm.verts if (v.co.x > 0) != positive_x], context='VERTS')
    bm.to_mesh(obj.data)
    bm.free()


def flat_material(mat):
    """Replaces mat's nodes with one Principled BSDF with the values the file renders with."""
    out = next(n for n in mat.node_tree.nodes if n.type == 'OUTPUT_MATERIAL' and n.is_active_output)
    src = out.inputs['Surface'].links[0].from_node
    colour = tuple(src.inputs['Base Color'].default_value if src.type == 'BSDF_PRINCIPLED' else src.inputs['Color'].default_value)
    metallic = src.inputs['Metallic'].default_value if src.type == 'BSDF_PRINCIPLED' else 0.0
    roughness = src.inputs['Roughness'].default_value
    nodes = mat.node_tree.nodes
    nodes.clear()
    bsdf = nodes.new('ShaderNodeBsdfPrincipled')
    bsdf.inputs['Base Color'].default_value = colour
    bsdf.inputs['Metallic'].default_value = metallic
    bsdf.inputs['Roughness'].default_value = roughness
    mat.node_tree.links.new(bsdf.outputs['BSDF'], nodes.new('ShaderNodeOutputMaterial').inputs['Surface'])
    return colour


def srgb_hex(linear):
    enc = lambda c: 12.92 * c if c <= 0.0031308 else 1.055 * c ** (1 / 2.4) - 0.055
    return '#' + ''.join(f'{round(enc(c) * 255):02x}' for c in linear[:3])


def convert(name):
    bpy.ops.wm.open_mainfile(filepath=os.path.join(SRC, name + '.blend'), load_ui=False, use_scripts=False)
    objects = bpy.data.objects
    body = objects[name]
    back = objects[name + '_BackWheels']
    wheels = {'FrontLeft': objects[name + '_FrontLeftWheel'], 'FrontRight': objects[name + '_FrontRightWheel']}
    # The rear pair, split: in the file the car faces -Y, so its left is +X.
    for side, positive_x in (('BackLeft', True), ('BackRight', False)):
        obj = back.copy()
        obj.data = back.data.copy()
        bpy.context.scene.collection.objects.link(obj)
        keep_side(obj, positive_x)
        wheels[side] = obj
    objects.remove(back)

    # Turned and placed in the mesh data; each object then only moved to its origin.
    for obj in [body, *wheels.values()]:
        obj.data.transform(TURN @ obj.matrix_world)
        obj.matrix_world = Matrix.Identity(4)
    for file_name, obj in wheels.items():
        centre = bounds_centre(obj.data)
        # Facing +Y now: front is +Y, left is -X.
        node = 'Wheel_' + ('F' if centre.y > 0 else 'R') + ('L' if centre.x < 0 else 'R')
        expected = 'Wheel_' + ('F' if file_name.startswith('Front') else 'R') + ('L' if file_name.endswith('Left') else 'R')
        assert node == expected, f'{name}: {file_name} is at {centre}'
        obj.data.transform(Matrix.Translation(-centre))
        obj.location = centre
        obj.name = obj.data.name = node
    body.name = body.data.name = 'Body'

    for mat in bpy.data.materials:
        if mat.users:
            colour = flat_material(mat)
            if mat.name == PAINT[name]:
                mat.name = 'Paint'
                paint = srgb_hex(colour)
    for image in list(bpy.data.images):
        bpy.data.images.remove(image)

    os.makedirs(OUT, exist_ok=True)
    path = os.path.join(OUT, name + '.glb')
    bpy.ops.export_scene.gltf(
        filepath=path, export_format='GLB', export_yup=True, export_apply=True, export_texcoords=False,
        export_normals=True, export_tangents=False, export_materials='EXPORT', export_vertex_color='NONE',
        export_attributes=False, export_cameras=False, export_lights=False, export_animations=False,
        export_skins=False, export_morph=False, export_extras=False,
    )
    print(f'{name}: paint {PAINT[name]} {paint}, {os.path.getsize(path)} bytes -> {path}')


for file in sorted(os.listdir(SRC)):
    if file.endswith('.blend'):
        convert(file[:-6])
