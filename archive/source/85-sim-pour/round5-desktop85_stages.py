"""CAP stage controller for the reconstructed desktop; no external model calls."""
import json
import time
import traceback
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from scipy.interpolate import PchipInterpolator


def run_cap(c):
    out=c['out']; args=c['args']; robot=c['robot']; target=c['target']; index=c['index']
    np=c['np']; torch=c['torch']; dt=c['dt']; sim=c['sim']; profile=c['profile']; result=c['result']
    frame=c['frame']; physics_step=c['physics_step']; bottle_pose=c['bottle_pose']; stats=c['stats']
    particles=c['particles']; cameras=c['cameras']; writers=c['writers']; Image=c['Image']; ImageDraw=c['ImageDraw']
    start=c['bottle_start'].copy(); bowl=c['bowl_xy']; step=0; phase='initial'; stages=result['stages']; trace=[]; particle_trace=[]
    names=list(robot.joint_names); arm=[index[f'left_arm_joint{i}'] for i in range(1,7)]; motor=index['left_arm_gripper']
    right_arm=[index[f'right_arm_joint{i}'] for i in range(1,7)]
    fingers=[index[f'left_arm_gripper_{side}_joint'] for side in ('left','right')]
    held_reference=None
    peak_translation=0.
    peak_rotation=0.
    verify_release=args.round>=3
    k=c['Kinematics'](profile['urdf'],side='left',base=(0,0,0),lift=.42,tcp=c['nominal_tcp'](profile))
    fps=10; stride=round(1/dt/fps); started=time.monotonic()
    for name,(_,size) in cameras.items():writers.append(c['VideoStreamWriter'](str(out/(name+'.mp4')),size[1],size[0],3,fps))
    def q():return robot.data.joint_pos[0].cpu().numpy().copy()
    def tcp():
        k.lift=float(q()[index['lift_joint']]);return k.fk(q()[arm])
    def retention():
        observed=np.linalg.inv(tcp())@bottle_pose()
        translation=float(np.linalg.norm(observed[:3,3]-held_reference[:3,3]))
        rotation=float(np.rad2deg(Rotation.from_matrix(observed[:3,:3]@held_reference[:3,:3].T).magnitude()))
        return translation,rotation
    def event(name):
        nonlocal phase
        phase=name;stages.append({'stage':name,'physics_step':step,'time_s':step*dt,'status':'running'});print('CAP_STAGE',name,step,flush=True)
    def complete(**metrics):
        stages[-1].update(status='passed',**metrics);(out/'result.json').write_text(json.dumps(result,indent=2));print('CAP_CHECK',stages[-1],flush=True)
    def capture():
        sim.render();sim.render()
        status=stats();row={'step':step,'time_s':step*dt,'phase':phase,'joints':q().tolist(),'command':target[0].cpu().numpy().tolist(),'bottle':bottle_pose().tolist(),'particles':status}
        if held_reference is not None:
            translation,rotation=retention()
            row.update(grasp_drift_m=translation,grasp_drift_deg=rotation,finger_position_rad=q()[fingers].tolist())
        trace.append(row);particle_trace.append(particles())
        for writer,name in zip(writers,cameras):
            im=Image.fromarray(frame(name));draw=ImageDraw.Draw(im);draw.rectangle((0,0,im.width,27),fill=(15,20,25));draw.text((7,5),f'CAP | {phase} | {step*dt:.2f}s | bowl {status["in_bowl"]}/{status["count"]}',fill='white');writer.append(np.asarray(im))
    def tick():
        nonlocal step,peak_translation,peak_rotation
        if step%stride==0:capture()
        physics_step();step+=1
        if verify_release and held_reference is not None and step%8==0:
            translation,rotation=retention()
            peak_translation=max(peak_translation,translation);peak_rotation=max(peak_rotation,rotation)
            if translation>.018 or rotation>12.:
                raise RuntimeError(f'Grip lost in {phase}: {translation*1000:.1f} mm / {rotation:.1f} deg relative drift')
    def hold(sec):
        for _ in range(round(sec/dt)):tick()
    def ramp(goal,seconds):
        initial=target.clone()
        for a in np.linspace(0,1,max(2,round(seconds/dt))):
            u=a*a*(3-2*a);target.copy_(initial+(goal-initial)*u);tick()
    def grip(value,name):
        event(name);goal=target.clone();goal[0,motor]=value;ramp(goal,.85);hold(.35);complete(actual_motor=float(q()[motor]))
    def execute(points,rotations,stage,speed=.075):
        event(stage);start_pose=tcp();last=q()[arm];qs=[last.copy()];times=[0.];prev=start_pose[:3,3];prev_r=start_pose[:3,:3]
        for pos,rot in zip(points,rotations):
            distance=np.linalg.norm(pos-prev);angle=Rotation.from_matrix(rot@prev_r.T).magnitude();n=max(2,int(distance/.012)+1,int(angle/.085)+1);slerp=Slerp([0,1],Rotation.from_matrix([prev_r,rot]))
            start_pos=prev.copy()
            for a in np.linspace(0,1,n)[1:]:
                goal=(1-a)*start_pos+a*pos;goal_r=slerp(a).as_matrix();solution=k.ik(goal,goal_r,last,attempts=3)
                jump=float(np.max(np.abs(solution-last)))
                if jump>.50:raise RuntimeError(f'IK branch jump {jump:.3f} rad')
                times.append(times[-1]+max(.045,distance/(n-1)/speed,angle/(n-1)/.7,jump/.65));qs.append(solution);last=solution
            prev=pos;prev_r=rot
        curve=PchipInterpolator(times,qs,axis=0);samples=np.linspace(0,times[-1],max(2,round(times[-1]/dt)));peak=np.max(np.abs(curve(samples,1)));stretch=max(1.,peak/.75)
        for t in np.linspace(0,times[-1],max(2,round(times[-1]*stretch/dt))):
            target[0,arm]=torch.as_tensor(curve(t),device=target.device,dtype=target.dtype);tick()
        hold(.35);actual=tcp();err=float(np.linalg.norm(actual[:3,3]-points[-1]));rerr=float(np.rad2deg(Rotation.from_matrix(rotations[-1]@actual[:3,:3].T).magnitude()))
        if err>.025 or rerr>8.:raise RuntimeError(f'{stage}: tracking error {err:.3f}m / {rerr:.1f}deg')
        complete(tcp_error_m=err,orientation_error_deg=rerr,peak_joint_speed_rad_s=float(peak/stretch))
    def move(pos,rot,name,speed=.075):execute([np.array(pos)],[rot],name,speed)
    def joint_move(pos,rot,name):
        event(name);qq=k.ik(pos,rot,q()[arm],attempts=12);goal=target.clone();goal[0,arm]=torch.as_tensor(qq,device=target.device,dtype=target.dtype);ramp(goal,max(2.,float(np.max(np.abs(qq-q()[arm])))/.55));hold(.4);err=float(np.linalg.norm(tcp()[:3,3]-pos));
        if err>.025:raise RuntimeError('Approach tracking error')
        complete(tcp_error_m=err)
    try:
        if result['initial_particles']['in_bottle']<.9*result['initial_particles']['count']:raise RuntimeError('Initial grains leaked before manipulation')
        yaw,pitch=90,15
        R=Rotation.from_euler('z',yaw,degrees=True).as_matrix()@Rotation.from_euler('y',pitch,degrees=True).as_matrix()
        grasp=start+np.array([0,0,.052])+R[:,0]*.008
        pre=grasp-R[:,0]*.085
        result['grasp_strategy']={'arm':'left','yaw_deg':yaw,'pitch_down_deg':pitch,'target_m':grasp.tolist(),'contact_only':True}
        result['status']='running';event('settle');hold(.4);complete(particles=stats())
        if verify_release:
            event('park_right_arm')
            right_k=c['Kinematics'](profile['urdf'],side='right',base=(0,0,0),lift=.42,tcp=c['nominal_tcp'](profile))
            right_initial=q()[right_arm];right_goal=right_initial.copy()
            # Keep the right wrist on the outside throughout the left-arm transfer.
            right_goal[0]=max((-.65,.65),key=lambda angle:right_k.fk(np.r_[angle,right_initial[1:]])[0,3])
            goal=target.clone();goal[0,right_arm]=torch.as_tensor(right_goal,device=target.device,dtype=target.dtype)
            ramp(goal,1.7);hold(.3)
            before=right_k.fk(right_initial)[:3,3];after=right_k.fk(q()[right_arm])[:3,3]
            if after[0]-before[0]<.08:raise RuntimeError('Right wrist failed to clear the working side')
            complete(right_tcp_before_m=before.tolist(),right_tcp_after_m=after.tolist(),right_joint_target_rad=right_goal.tolist())
        grip(profile['motor_open'],'open')
        joint_move(pre+[0,0,.10],R,'approach_high')
        move(pre,R,'descend_outside',.055)
        move(grasp,R,'forward_align',.035)
        shift=float(np.linalg.norm(bottle_pose()[:3,3]-start));result['preclose_bottle_shift_m']=shift
        if shift>.025:raise RuntimeError(f'Bottle displaced {shift:.3f}m before closure')
        grip(0.,'close')
        offset=np.linalg.inv(tcp())@bottle_pose();result['grasp_motor_actual']=float(q()[motor])
        move(tcp()[:3,3]+[0,0,.065],R,'proof_lift',.04)
        lifted=float(bottle_pose()[2,3]-start[2]);slip=float(np.linalg.norm((tcp()@offset)[:3,3]-bottle_pose()[:3,3]));result['proof_lift']={'bottle_lift_m':lifted,'slip_m':slip,'passed':lifted>.035 and slip<.025}
        if not result['proof_lift']['passed']:raise RuntimeError(f'Proof lift failed: lift={lifted:.3f}m slip={slip:.3f}m')
        # Ground-truth rigid pose used for offline physical diagnostic of a held
        # object's relative transform. Future hardware transfer needs visual estimation.
        offset=np.linalg.inv(tcp())@bottle_pose();initial_R=bottle_pose()[:3,:3].copy();inv=np.linalg.inv(offset)
        if verify_release:held_reference=offset.copy()
        def bottle_target(p,r):
            T=np.eye(4);T[:3,3]=p;T[:3,:3]=r;return T@inv
        def carry(p,r,name):
            goal=bottle_target(np.array(p),r);move(goal[:3,3],goal[:3,:3],name,.065)
            slip=float(np.linalg.norm((tcp()@offset)[:3,3]-bottle_pose()[:3,3]));stages[-1]['retention_error_m']=slip
            if slip>.035:raise RuntimeError('Bottle lost during carry')
        carry([start[0],.58,.86],initial_R,'retract_held')
        carry([-.02,.58,.86],initial_R,'cross_to_bowl')
        # Round one entered the bowl while upright. Raise the bottle base
        # above the rim and use a continuous, reachable oblique tilt path.
        mouth=np.array([bowl[0]-.015,bowl[1],.91]) if args.round==1 else np.array([.17,.67,.96]);mouth_local=np.array([0,0,.104])
        direction=0 if args.round==1 else 135
        pour_yaw=0.
        mouth_start_offset=0.
        if args.round==4:
            mouth=np.array([.19,.66,.96])
            direction=180  # Upper end of the bottle rotates toward robot centerline (-world X).
        if args.round==5:
            mouth=np.array([.183,.68,.97])
            # +world X is image-right. Turn the upright bottle slightly first
            # so the left wrist can carry the rightward tip beyond 100 degrees.
            direction=-15.
            pour_yaw=-35.
            mouth_start_offset=-.055
        theta=np.deg2rad(direction);tilt_axis=np.array([-np.sin(theta),np.cos(theta),0.])
        angles={1:[55,105,145],2:[45,90,120],3:[45,90,120],4:[90,100,110,120],5:[90,100,110,120]}[args.round]
        pour_upright=Rotation.from_euler('z',pour_yaw,degrees=True).as_matrix()@initial_R
        def mouth_at(angle):
            displacement=mouth_start_offset*np.cos(np.deg2rad(min(angle,90.)))
            return mouth+np.array([displacement,0.,0.])
        result['pour_plan']={'mouth_target_m':mouth.tolist(),'mouth_at_upright_m':mouth_at(0).tolist(),
                             'tilt_direction_deg':direction,'pre_pour_yaw_deg':pour_yaw,
                             'max_angle_deg':angles[-1],'planned_check_angles_deg':angles}
        carry(mouth_at(0)-pour_upright@mouth_local,pour_upright,'align_mouth')
        def tilt(begin,end,name,speed):
            points=[];rotations=[]
            for angle in np.linspace(begin,end,max(3,int(abs(end-begin)/5)+1))[1:]:
                rot=Rotation.from_rotvec(tilt_axis*np.deg2rad(angle)).as_matrix()@pour_upright
                g=bottle_target(mouth_at(angle)-rot@mouth_local,rot)
                points.append(g[:3,3]);rotations.append(g[:3,:3])
            execute(points,rotations,name,speed)
        pour_angle=0
        checkpoints=result['pour_checkpoints']=[]
        for end in angles:
            tilt(pour_angle,end,f'pour_{end}deg',.045);pour_angle=end
            hold(1. if args.round>=4 else .6)
            result['pour_particles']=stats();checkpoints.append({'angle_deg':end,'particles':result['pour_particles']})
            if np.linalg.norm((tcp()@offset)[:3,3]-bottle_pose()[:3,3])>.035:raise RuntimeError('Bottle slipped while pouring')
            if verify_release and result['pour_particles']['in_bowl']>0:break
        result['reached_pour_angle_deg']=pour_angle
        event('settle_particles');hold(1.5 if verify_release else 6.);complete(particles=stats());result['pour_particles']=stats()
        fraction=result['pour_particles']['in_bowl']/result['pour_particles']['count'];result['pour_fraction']=fraction
        if verify_release:
            tilt(pour_angle,0,'return_upright',.045)
            carry([-.02,.58,.86],initial_R,'clear_bowl')
            carry([start[0],.58,.86],initial_R,'return_across_table')
            carry([start[0],start[1],.84],initial_R,'above_bottle_stand')
            carry([start[0],start[1],start[2]+.002],initial_R,'set_bottle_down')
            seated=bottle_pose()
            if seated[2,3]-c['table_z']>.008 or seated[2,2]<.985:
                raise RuntimeError('Bottle is not upright at the table before release')
            result['held_until_release']={'max_slip_m':peak_translation,'max_rotation_drift_deg':peak_rotation,'pre_release_base_m':seated[:3,3].tolist()}
            held_reference=None
            grip(profile['motor_open'],'release_on_table')
            move(pre,R,'withdraw_open',.045)
            event('verify_released_bottle');hold(1.5)
            final=bottle_pose();counts=stats()
            released=bool(final[2,3]-c['table_z']<.008 and final[2,2]>.985 and np.linalg.norm(final[:3,3]-seated[:3,3])<.02)
            complete(bottle_released_upright=released,particles=counts)
            result['release_verified']=released
            result['status']='pour_completed' if released and counts['in_bowl']>0 else 'failed_attempt'
        else:
            result['status']='pour_completed' if fraction>=.90 else ('partial_pour' if fraction>0 else 'pour_no_deposit')
    except Exception as exc:
        result.update(status='failed_attempt',error=str(exc));print('CAP_STOP',str(exc),flush=True)
        if stages:stages[-1].update(status='failed',error=str(exc))
        traceback.print_exc();held_reference=None;hold(.5)
    finally:
        capture();result.update(physics_steps=step,simulation_seconds=step*dt,wall_seconds=time.monotonic()-started,final_particles=stats(),final_bottle_pose=bottle_pose().tolist(),actual_lift_m=float(q()[index['lift_joint']]),contact_audit=c['audit'],native_benchmark=False)
        for name in cameras:Image.fromarray(frame(name)).save(out/(name+'_final.png'))
        np.savez_compressed(out/'particle_states.npz',positions=np.asarray(particle_trace),time_s=np.array([v['time_s'] for v in trace]));(out/'trace.jsonl').write_text('\n'.join(json.dumps(v) for v in trace)+'\n');(out/'result.json').write_text(json.dumps(result,indent=2));print('CAP_RESULT',result,flush=True)
