"""Audit particle counts from the actual PhysX samples, without double counting."""
import json
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parent

def classify_particles(particles, bottle_pose):
    pose=np.asarray(bottle_pose)
    local=(particles-pose[:3,3])@pose[:3,:3]
    radius=np.interp(local[:,2],[.006,.025,.072,.092,.101],[.022,.027,.025,.020,.019])
    bottle=(local[:,2]>0)&(local[:,2]<.107)&(np.linalg.norm(local[:,:2],axis=1)<radius+.002)
    height=particles[:,2]-.7423
    bowl_radius=np.interp(height,[.008,.022,.052,.084],[.027,.040,.060,.071])
    bowl=(height>.006)&(height<.085)&(np.linalg.norm(particles[:,:2]-[.204,.7],axis=1)<bowl_radius)&~bottle
    return bottle,bowl

def measure_pour_direction(row):
    if row is None:
        return None
    pose=np.asarray(row['bottle'])
    outlet=pose[:3,3]+pose[:3,:3]@np.array([0.,0.,.104])
    lid=pose[:3,3]+pose[:3,:3]@np.array([-.041,.002,.107])
    camera_to_base=np.asarray(json.loads((ROOT/'scene_geometry85.json').read_text(encoding='utf-8'))['camera']['base_from_optical'])
    world_from_base=np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]])
    base_and_outlet=np.stack([pose[:3,3],outlet])@world_from_base
    camera_points=(base_and_outlet-camera_to_base[:3,3])@camera_to_base[:3,:3]
    pixels=722.925476*camera_points[:,0]/camera_points[:,2]
    return {'sample_time_s':row['time_s'],'outlet_right_of_base_m':float(outlet[0]-pose[0,3]),
            'outlet_right_of_base_head_px':float(pixels[1]-pixels[0]),
            'lid_center_above_outlet_m':float(lid[2]-outlet[2])}

def audit(round_number):
    prefix=f'round{round_number}-'
    report=json.loads((ROOT/(prefix+'result.json')).read_text(encoding='utf-8'))
    trace=[json.loads(row) for row in (ROOT/(prefix+'trace.jsonl')).read_text(encoding='utf-8').splitlines()]
    states=np.load(ROOT/(prefix+'particle_states.npz'))
    position=states['positions']
    assert len(position)==len(trace) and np.isfinite(position).all()
    assert np.allclose(states['time_s'],[v['time_s'] for v in trace])
    counts=[]
    bowl_history=[]
    for particles,row in zip(position,trace):
        bottle,bowl=classify_particles(particles,row['bottle'])
        bowl_history.append(bowl)
        counts.append(dict(total=len(particles),in_bottle=int(bottle.sum()),in_bowl=int(bowl.sum()),elsewhere=int((~bottle&~bowl).sum())))
    proof=report.get('proof_lift')
    final=counts[-1]
    last_second=states['time_s']>=states['time_s'][-1]-1.
    stable=int(np.asarray(bowl_history)[last_second].all(axis=0).sum())
    executed_pour=any(s['stage'].startswith('pour_') and s['status']=='passed' for s in report['stages'])
    pour_passed=bool(executed_pour and proof and proof['passed'] and stable>0)
    tilt_samples=[row for row in trace if row['phase'].startswith('pour_') or row['phase']=='settle_particles']
    extreme=min(tilt_samples,key=lambda row:row['bottle'][2][2],default=None)
    max_bottle_tilt=None if extreme is None else float(np.rad2deg(np.arccos(np.clip(extreme['bottle'][2][2],-1,1))))
    release=report.get('release_verified')
    held=report.get('held_until_release')
    release_gap_mm=None if held is None else (held['pre_release_base_m'][2]-.7423)*1000
    right_park=next((s for s in report['stages'] if s['stage']=='park_right_arm'),None)
    return dict(round=round_number,physics_status=report['status'],error=report.get('error'),
                proof_lift=proof,grasp_strategy=report.get('grasp_strategy'),pour_plan=report.get('pour_plan'),
                reached_pour_angle_deg=report.get('reached_pour_angle_deg'),pour_checkpoints=report.get('pour_checkpoints'),
                max_observed_bottle_tilt_deg=max_bottle_tilt,pour_direction_at_max_tilt=measure_pour_direction(extreme),
                simulation_seconds=report['simulation_seconds'],samples=len(trace),initial_particles=counts[0],
                final_particles=final,max_particles_in_bowl=max(s['in_bowl'] for s in counts),
                stable_particles_in_bowl_last_second=stable,intentional_pour_passed=pour_passed,
                held_until_release=held,release_verified=release,release_gap_above_table_mm=release_gap_mm,
                right_arm_park=right_park,capture_phase=trace[-1]['phase'],success=pour_passed and release is True,
                video=prefix+'四视角.mp4',raw_result=prefix+'result.json')

if __name__=='__main__':
    rounds=[audit(i) for i in range(1,6) if (ROOT/f'round{i}-particle_states.npz').exists()]
    report={'task':'85号 EX001 桌面颗粒倾倒仿真','lift_m':.42,'execution_engine':'Isaac Sim 5.1 PhysX','physical_robot_connected':False,'native_benchmark':False,'scene':'桌面85-v3.usda','rounds':rounds,'success_count':sum(r['success'] for r in rounds),'pour_pass_count':sum(r['intentional_pour_passed'] for r in rounds),'measured_rounds':len(rounds),'requested_rounds':2,'success_criterion':'主动倾倒后至少有一颗粒连续一秒留在碗内。整段任务还需保持夹持完成回正，低位受控释放后瓶在桌上直立。','geometry_limits':'由85号实拍、棋盘格尺度及URDF反算。尺寸待独立量具复核，摩擦及颗粒材质采用仿真假设。'}
    report['grasp_drift_audit']='夹持漂移复核.json'
    report['follow_up']='右臂让位、持瓶回正复验与按头部画面向右倾倒'
    handoff=ROOT/'85号右倒交接.json'
    if handoff.is_file() and any(row['round']==5 and row['success'] for row in rounds):
        report['selected_for_hardware']={'reference_round':5,'handoff':handoff.name,'validation_status':'simulation_verified_hardware_pending'}
    (ROOT/'单任务.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(report,ensure_ascii=False,indent=2))
