import bpy
import os 
# Clear the scene (optional)
bpy.ops.object.select_all(action='SELECT')
bpy.ops.object.delete(use_global=False)

# Parameter settings
PLATE_SIZE = (0.2, 0.1, 0.02)  # Door plate size (X, Y, Z)
TEXT_FONT_SIZE = 0.09
TEXT_EXTRUDE = 0.05 * TEXT_FONT_SIZE
START_NUMBER = 3001
END_NUMBER = 3100
PLATE_COLOR = (1, 1, 1, 1)  # White (R, G, B, Alpha)
TEXT_COLOR = (0, 0, 0, 1)  # Black (R, G, B, Alpha)
EXPORT_FOLDER = "/home/haozhechen/Projects/tests/mm_test"  # Modify to your export folder path
EXPORT_CENTER = True

# Create material
def create_material(name, color):
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get('Principled BSDF')
    bsdf.inputs['Base Color'].default_value = color
    return mat

plate_material = create_material('PlateMaterial', PLATE_COLOR)
text_material = create_material('TextMaterial', TEXT_COLOR)

# Batch generate door plates
for i, number in enumerate(range(START_NUMBER, END_NUMBER + 1)):
    if EXPORT_CENTER:
        offset_x = 0
        offset_y = 0
    else:
        offset_x = i % 10 * 0.25  # Spacing between each door plate
        offset_y = i // 10 * 0.15
    
    # Create door plate (Plate)
    bpy.ops.mesh.primitive_cube_add(size=1, location=(offset_x, offset_y, 0.01))
    plate = bpy.context.object
    plate.name = f"Plate_{number}"
    plate.scale = (PLATE_SIZE[0], PLATE_SIZE[1], PLATE_SIZE[2])
    plate.data.materials.append(plate_material)
    
    # Create text (Text)
    bpy.ops.object.text_add(location=(offset_x, offset_y, PLATE_SIZE[2] + TEXT_EXTRUDE / 2))
    text = bpy.context.object
    text.name = f"Text_{number}"
    text.data.align_x = 'CENTER'
    text.data.align_y = 'CENTER'
    text.data.body = str(number)
    text.data.extrude = TEXT_EXTRUDE
    text.data.size = TEXT_FONT_SIZE
    text.rotation_euler = (0, 0, 0)

    
    # Convert to Mesh
    bpy.context.view_layer.objects.active = text
    bpy.ops.object.convert(target='MESH')
    
    # Assign material
    text.data.materials.append(text_material)
    

    # Group plate and text into a single collection
    bpy.ops.object.select_all(action='DESELECT')
    plate.select_set(True)
    text.select_set(True)
    bpy.context.view_layer.objects.active = plate

    bpy.ops.object.parent_set(type='OBJECT', keep_transform=True)
    group_name = f"PlateText_{number}"
    bpy.ops.object.select_all(action='DESELECT')
    plate.select_set(True)
    text.select_set(True)
    bpy.context.view_layer.objects.active = plate
    
    # Export the current group as FBX
    export_path = os.path.join(EXPORT_FOLDER, f"{number}.fbx")
    bpy.ops.export_scene.fbx(
        filepath=export_path,
        use_selection=True,
        use_active_collection=False,
        object_types={'MESH'},
        bake_space_transform=True,
        apply_unit_scale=True
    )
    
    bpy.ops.object.delete()
    
    # Clear selection to avoid interference in the next loop
    bpy.ops.object.select_all(action='DESELECT')
    
    
    # Boolean operation (engrave text into the door plate)
    # bpy.context.view_layer.objects.active = plate
    # bpy.ops.object.modifier_add(type='BOOLEAN')
    # plate.modifiers['Boolean'].operation = 'UNION'
    # plate.modifiers['Boolean'].object = text
    
    # Apply Boolean modifier
    # bpy.ops.object.modifier_apply(modifier='Boolean')
    
    # Delete text object
    # bpy.data.objects.remove(text)
    
    # bpy.context.view_layer.objects.active = plate
    # bpy.ops.object.mode_set(mode="EDIT")
    # bpy.ops.mesh.select_all(action="DESELECT")
    
    # bpy.ops.mesh.select_face_by_sides(number=3, type='EQUAL')
    # bpy.ops.mesh.select_more()
    
    # if len(plate.data.materials) == 1:
    #    plate.data.materials.append(text_material)
    # bpy.context.object.active_material_index = 1
    # bpy.ops.object.material_slot_assign()
    
    # bpy.ops.object.mode_set(mode="OBJECT")
    


print("✅ Door plate generation completed!")
