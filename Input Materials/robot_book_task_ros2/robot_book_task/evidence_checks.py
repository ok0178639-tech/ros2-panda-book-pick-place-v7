"""Numerical validation of recorded evidence; success flags are not inputs."""
import json
import math
import re
import xml.etree.ElementTree as ET
import yaml
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from robot_book_task.collision_audit import CollisionAudit


def check_evidence(output_dir):
    folder = Path(output_dir)
    raw = [json.loads(line) for line in (folder/'raw/runtime_state_samples.jsonl').read_text().splitlines()]
    entities = [r['data'] for r in raw if r['kind']=='entity']
    frames = [r['data'] for r in raw if r['kind']=='physics_contacts']
    transforms = [r['data'] for r in raw if r['kind']=='tf']
    result = json.loads((folder/'physical_placement_verification.json').read_text())
    states = result['post_release_state_samples']
    phases = json.loads((folder/'execution_report.json').read_text())['phases']
    motion = json.loads((folder/'joint_state_motion_evidence.json').read_text())['phases']
    failures = []
    def require(condition, message):
        if not condition:
            failures.append(message)
    public = Path(__file__).resolve().parents[2]/'inputs'
    layout = yaml.safe_load((public/'slot_layout.yaml').read_text())
    requirements = yaml.safe_load((public/'task_requirements.yaml').read_text())
    row,column = [int(n) for n in requirements['target_slot_id'].split('_')[-2:]]
    geometry,clearance = layout['geometry'],layout['book_clearance']
    target = [geometry['shelf_inner_x_min_m']+(column-.5)*(geometry['shelf_inner_x_max_m']-geometry['shelf_inner_x_min_m'])/layout['numbering']['column_count'],
              geometry['shelf_back_y_m']-clearance['book_half_depth_m']-clearance['minimum_back_clearance_m'],
              geometry['shelf_surface_z_m'][row-1]+.15+geometry['slot_clearance_m']]
    require(math.dist(result['target_position_m'],target)<1e-9,'Reported target disagrees with public support geometry')
    require(result['book_id']==requirements['target_book_id'] and result['slot_id']==requirements['target_slot_id'],'Reported task identifiers disagree with public requirements')
    initial = [float(n) for n in ET.parse(public/'library_scene_jazzy.sdf').findtext('./world/model[@name="book_017"]/pose').split()[:3]]
    require(math.dist(states[-1]['position_m'],initial)>=.05,'Book displacement from public source below 0.05 m')
    require({'pickup','place'}<={p['phase'] for p in phases},'Both controller action results are required')
    for p in phases:
        require(p['action_status_code']==4 and p['action_result_error_code']==0,'Controller action failed, cancelled or timed out')
        require(len(p['feedback'])>=2,'Action feedback missing')
        require(p['max_final_joint_error_rad']<=.03,'Measured joint endpoint error exceeds 0.03 rad')
    start = min(s['stamp_sec'] for p in motion.values() for s in p['samples'])
    end = states[-1]['simulation_time_sec']
    require(len(entities)>20 and all(e['book_entity_exists'] for e in entities),'Numeric book entity stream missing or interrupted')
    require(len({e['book_model_id'] for e in entities})==1 and len({e['book_link_id'] for e in entities})==1,'Book numeric identity changed')
    active = [e for e in entities if e['joint_component_present']]
    require(all(e.get('book_gravity_enabled') is True for e in entities),'Book gravity was disabled or not monitored')
    require(len(active)>=5,'Native fixed joint not observed')
    rigid_drift = float('inf')
    rigid_angle = float('inf')
    lift_time = float('inf')
    if active:
        require(len({e['joint_entity_id'] for e in active})==1,'Native attachment joint changed during transport')
        local = []
        local_rotation = []
        for e in active:
            parent = Rotation.from_quat(e['parent_orientation_xyzw'])
            local.append(parent.inv().apply(np.array(e['book_position_m'])-e['parent_position_m']))
            local_rotation.append(parent.inv()*Rotation.from_quat(e['book_orientation_xyzw']))
        rigid_drift = max(float(np.linalg.norm(p-local[0])) for p in local)
        rigid_angle = max(float(np.degrees((local_rotation[0].inv()*q).magnitude())) for q in local_rotation)
        require(rigid_drift<=.005 and rigid_angle<=2.,'Book did not preserve its physical rigid grasp transform')
        require(max(math.dist(e['parent_position_m'],active[0]['parent_position_m']) for e in active)>=.05,'Wrist movement below 0.05 m during transport')
        require(max(math.dist(e['book_position_m'],active[0]['book_position_m']) for e in active)>=.05,'Book movement below 0.05 m during transport')
        lift_time = min((e['simulation_time_sec'] for e in active if math.dist(e['book_position_m'],active[0]['book_position_m'])>.003),default=float('inf'))
        require(any(not e['joint_component_present'] and e['simulation_time_sec']>active[-1]['simulation_time_sec'] for e in entities),'Native joint removal missing')
    selected = [f for f in frames if f['last_sim_time_sec']>=start and f['first_sim_time_sec']<=end]
    require(bool(selected) and selected[0]['first_sim_time_sec']<=start and selected[-1]['last_sim_time_sec']>=end,'Physics contact coverage does not contain complete motion and final readback')
    require(not any(b['first_iteration']!=a['last_iteration']+1 for a,b in zip(selected,selected[1:])),'Missing physics contact windows')
    required_links = {f'panda_link{i}' for i in range(8)}|{'panda_leftfinger','panda_rightfinger','link'}
    bad_inventory = [f for f in selected if not required_links<={c['name'].split('::')[-2] for c in f['inventory']} or any(c['observed_physics_steps']!=f['physics_step_count'] for c in f['inventory'])]
    require(not bad_inventory,'Missing per-step collision component coverage')
    violations = [e for f in selected for e in f['events'] if CollisionAudit.forbidden(e,lift_time)]
    require(not violations,'Forbidden physical contacts were recorded')
    stable_contact = [e for f in selected for e in f['events'] if e['last_sim_time_sec']>=states[0]['simulation_time_sec'] and 'book_017::' in ''.join(e['pair']) and 'panda::' in ''.join(e['pair'])]
    require(not stable_contact,'Gripper still touches book during final settled readback')
    required_tf = {('world','base_link'),('world','panda_link0'),('world','camera_color_optical_frame'),('panda_link0','tool0')}
    require(required_tf<={(t['parent'],t['child']) for t in transforms},'Actual TF lookup results incomplete')
    require(len(states)>=3 and end-states[0]['simulation_time_sec']>=2.,'Two simulation seconds of settled independent readback required')
    require(all(b['simulation_time_sec']>a['simulation_time_sec'] for a,b in zip(states,states[1:])),'Stale final readback timestamps')
    require({s['entity_id'] for s in states}=={e['book_model_id'] for e in entities},'Final readback numeric entity mismatch')
    require(max(math.dist(s['position_m'],result['target_position_m']) for s in states)<=.02,'Final position tolerance exceeded')
    require(max(float(np.degrees(Rotation.from_quat(s['orientation_xyzw']).magnitude())) for s in states)<=5.,'Final orientation tolerance exceeded')
    require(max(math.dist(s['position_m'],states[0]['position_m']) for s in states)<=.01,'Released book did not remain stable')
    readbacks = [json.loads(line) for line in (folder/'raw/gazebo_model_pose_readbacks.jsonl').read_text().splitlines()]
    require(len(readbacks)==len(states) and all('pose {' in r['raw_gazebo_message'] and r['topic']=='/world/library_scene/dynamic_pose/info' for r in readbacks),'Original independent Gazebo readback messages missing')
    for record,state in zip(readbacks,states):
        text = record['raw_gazebo_message']
        match = re.search(r'pose\s*\{\s*name:\s*"book_017"(?P<body>.*?)(?=\n\s*pose\s*\{|\Z)',text,re.S)
        if not match:
            require(False,'Original Gazebo message does not contain the book')
            continue
        body = match['body']
        p = re.search(r'position\s*\{(.*?)\}',body,re.S)
        q = re.search(r'orientation\s*\{(.*?)\}',body,re.S)
        numeric_id = re.search(r'\bid:\s*(\d+)',body)
        stamp = re.search(r'stamp\s*\{(.*?)\}',text,re.S)
        if not all((p,q,numeric_id,stamp)):
            require(False,'Original Gazebo message is missing pose, identity or time')
            continue
        pv = dict((k,float(v)) for k,v in re.findall(r'\b([xyz]):\s*([-+0-9.eE]+)',p[1]))
        qv = dict((k,float(v)) for k,v in re.findall(r'\b([xyzw]):\s*([-+0-9.eE]+)',q[1]))
        tv = dict((k,int(v)) for k,v in re.findall(r'\b(sec|nsec):\s*(\d+)',stamp[1]))
        require(int(numeric_id[1])==state['entity_id'] and math.dist([pv.get(k,0.) for k in 'xyz'],state['position_m'])<1e-9 and
                max(abs(qv.get(k,1. if k=='w' else 0.)-v) for k,v in zip('xyzw',state['orientation_xyzw']))<1e-9 and
                abs(tv.get('sec',0)+tv.get('nsec',0)/1e9-state['simulation_time_sec'])<1e-9,'Reported final state disagrees with original Gazebo message')
    metrics = {'rigid_grasp_translation_drift_m':rigid_drift,'rigid_grasp_rotation_drift_deg':rigid_angle,
               'audited_physics_windows':len(selected),'forbidden_contact_events':violations,'failures':failures}
    if failures:
        raise RuntimeError('; '.join(failures))
    return metrics
