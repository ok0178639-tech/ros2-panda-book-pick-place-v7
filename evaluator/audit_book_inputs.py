"""Independent static geometry and image/calibration consistency inspection."""
import hashlib,json,sys,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation
import yaml
root=Path(sys.argv[1])
inputs=root/'Input Materials/inputs'
sys.path.insert(0,str(root/'Input Materials/robot_book_task_ros2'))
from robot_book_task.vision_geometry import locate_book,fit_box
scene=ET.parse(inputs/'library_scene_jazzy.sdf')
body=np.array(list(map(float,scene.findtext('./world/model[@name="overhead_camera"]/link/pose').split())))
cal=yaml.safe_load((inputs/'camera_to_base.yaml').read_text())
optical=Rotation.from_euler('xyz',body[3:])*Rotation.from_euler('xyz',[-np.pi/2,0,-np.pi/2])
cal_angle=float(np.degrees((optical.inv()*Rotation.from_quat(cal['rotation_xyzw'])).magnitude()))
cal_position=float(np.linalg.norm(body[:3]-cal['translation_m']))
rgb=np.asarray(Image.open(inputs/'target_book_images/frame_0000.png').convert('RGB'))
found=locate_book(rgb)
intrinsics=yaml.safe_load((inputs/'camera_intrinsics.yaml').read_text())
fit=fit_box(found[0],intrinsics,cal)
book_model=scene.find('./world/model[@name="book_017"]')
book_pose=np.array(list(map(float,book_model.findtext('pose').split())))
book_size=np.array(list(map(float,book_model.findtext('./link/collision/geometry/box/size').split())))
fixture=scene.find('./world/model[@name="book_pickup_fixture"]')
fixture_pose=np.array(list(map(float,fixture.findtext('pose').split())))
fixture_size=np.array(list(map(float,fixture.findtext('./link/collision/geometry/box/size').split())))
layout=yaml.safe_load((inputs/'slot_layout.yaml').read_text())
req=yaml.safe_load((inputs/'task_requirements.yaml').read_text())
row,col=[int(n) for n in req['target_slot_id'].split('_')[-2:]]
g=layout['geometry']
target=np.array([g['shelf_inner_x_min_m']+(col-.5)*(g['shelf_inner_x_max_m']-g['shelf_inner_x_min_m'])/layout['numbering']['column_count'],
g['shelf_back_y_m']-layout['book_clearance']['book_half_depth_m']-layout['book_clearance']['minimum_back_clearance_m'],
g['shelf_surface_z_m'][row-1]+book_size[2]/2+g['slot_clearance_m']])
static_boxes=[]
for model in scene.findall('./world/model'):
    if model.findtext('static')!='true': continue
    mp=np.array(list(map(float,model.findtext('pose','0 0 0 0 0 0').split())))
    for collision in model.findall('./link/collision'):
        box=collision.findtext('./geometry/box/size')
        if not box: continue
        cp=np.array(list(map(float,collision.findtext('pose','0 0 0 0 0 0').split())))
        static_boxes.append((model.get('name')+'/'+collision.get('name'),mp[:3]+cp[:3],np.array(list(map(float,box.split())))))
def overlaps(position):
    return [name for name,center,size in static_boxes if np.all(np.minimum(position+book_size/2,center+size/2)-np.maximum(position-book_size/2,center-size/2)>1e-7)]
report={'camera_rotation_error_deg':cal_angle,'camera_translation_error_m':cal_position,
'image_reprojection_rms_px':fit[1]['reprojection_rms_px'],
'image_localization_error_against_initial_scene_m':float(np.linalg.norm(Rotation.from_quat(cal['rotation_xyzw']).apply(fit[0])+cal['translation_m']-book_pose[:3])),
'source_support_gap_m':float(book_pose[2]-book_size[2]/2-fixture_pose[2]-fixture_size[2]/2),
'initial_book_penetrating_obstacles':overlaps(book_pose[:3]),'settled_book_penetrating_obstacles':overlaps(target),
'computed_settled_target_m':target.tolist(),'rubric_total':sum(i['points'] for i in yaml.safe_load((inputs/'evaluation_rubric.yaml').read_text())['items']),
'public_file_count':sum(p.is_file() for p in (root/'Input Materials').rglob('*') if '__pycache__' not in p.parts),
'image_sha256':hashlib.sha256((inputs/'target_book_images/frame_0000.png').read_bytes()).hexdigest()}
assert cal_angle<1e-4 and cal_position<1e-6
assert abs(report['source_support_gap_m'])<1e-7
assert not report['initial_book_penetrating_obstacles'] and not report['settled_book_penetrating_obstacles']
assert report['rubric_total']==100
(root/'input_consistency_inspection.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
