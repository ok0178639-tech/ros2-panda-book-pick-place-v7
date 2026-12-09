"""Exercise missing/stale/forged-evidence rejection using a real good run."""
import json,sys,tempfile,shutil
from pathlib import Path
source=Path(sys.argv[1])/'Input Materials/robot_book_task_ros2'
sys.path.insert(0,str(source))
from robot_book_task.evidence_checks import check_evidence
original=Path(sys.argv[2])
results={}
def j(path): return json.loads(path.read_text())
def save(path,value): path.write_text(json.dumps(value))
with tempfile.TemporaryDirectory(prefix='book_evidence_faults_') as scratch:
    folder=Path(scratch)
    required=['execution_report.json','joint_state_motion_evidence.json','physical_placement_verification.json',
              'raw/runtime_state_samples.jsonl','raw/gazebo_model_pose_readbacks.jsonl']
    for case in ('missing_contact_window','teleported_book','missing_native_joint','forged_target','stale_final_time'):
        work=folder/case
        for name in required:
            (work/name).parent.mkdir(parents=True,exist_ok=True)
            shutil.copy2(original/name,work/name)
        if case in ('missing_contact_window','teleported_book','missing_native_joint'):
            path=work/'raw/runtime_state_samples.jsonl'
            rows=[json.loads(line) for line in path.read_text().splitlines()]
            if case=='missing_contact_window':
                motion=j(work/'joint_state_motion_evidence.json')
                inside_motion=min(s['stamp_sec'] for phase in motion['phases'].values() for s in phase['samples'])+1.
                index=next(i for i,r in enumerate(rows) if r['kind']=='physics_contacts' and r['data']['first_sim_time_sec']>inside_motion)
                del rows[index]
            elif case=='missing_native_joint':
                for r in rows:
                    if r['kind']=='entity': r['data']['joint_component_present']=False
            else:
                active=[r for r in rows if r['kind']=='entity' and r['data']['joint_component_present']]
                active[len(active)//2]['data']['book_position_m'][0]+=.10
            path.write_text(''.join(json.dumps(r)+'\n' for r in rows))
        else:
            path=work/'physical_placement_verification.json'
            value=j(path)
            if case=='forged_target': value['target_position_m']=value['measured_position_m']
            else: value['post_release_state_samples'][-1]['simulation_time_sec']=value['post_release_state_samples'][0]['simulation_time_sec']
            save(path,value)
        try:
            check_evidence(work)
            results[case]={'rejected':False}
        except Exception as exc:
            results[case]={'rejected':True,'reason':str(exc)}
assert all(v['rejected'] for v in results.values()),results
(original/'evidence_negative_checks.json').write_text(json.dumps(results,indent=2))
print(json.dumps(results,indent=2))
