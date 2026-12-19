"""Blender 5.2, run once on the original R6 v29 assembly."""
import bpy,os
assert len(bpy.context.scene.objects)==87
for mat in bpy.data.materials:
    color={'下机架':'a9da77','前电池托':'a9da77','防脱圈':'fafafa','电池':'39d6a3','电机':'21242c','三相线':'282833','相机压片':'a9da77','螺旋桨':'737c86'}.get(mat.name.split()[0])
    if color:
        rgba=[(v/255)**2.2 for v in bytes.fromhex(color)]+[1.]
        mat.diffuse_color=rgba
        if mat.node_tree:
            for n in mat.node_tree.nodes:
                if n.type=='BSDF_PRINCIPLED':n.inputs['Base Color'].default_value=rgba
        mat.name=mat.name.split()[0]+' '+color
bpy.context.scene['cell']='EVE INR21700/50PL, approx 65 g per listing, unweighed'
bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath('R6-50PL.blend'),compress=True)
