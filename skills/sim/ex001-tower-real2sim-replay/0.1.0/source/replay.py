"""Isaac Sim archive replay. Never imports a device client."""
import time,json
import numpy as np
import torch
from pathlib import Path
from PIL import Image,ImageDraw
P=Path(__file__).resolve().parent
def simulate(ctx,robot,cams,order,exposure,run):
    a=np.load(P/'input.npz'); poses=a['q'];counts=a['counts']
    assert poses.shape[1]==16 and np.isfinite(poses).all()
    q=robot.data.default_joint_pos.clone()
    targets=torch.tensor(poses,dtype=q.dtype,device=q.device)
    q[0,order]=targets[0]
    robot.write_joint_state_to_sim(q,torch.zeros_like(q))
    robot.set_joint_position_target(q)
    robot.write_data_to_sim()
    for _ in range(180):
        ctx.step(render=False);robot.update(.004)
    read=lambda:robot.data.joint_pos[0,order].detach().cpu().numpy().copy()
    exposure(ctx,cams,read().reshape(2,8),8)
    start=time.monotonic();observations=[];frames=[]
    for k in range(len(poses)):
        q[0,order]=targets[k]
        robot.set_joint_position_target(q);robot.write_data_to_sim()
        ctx.step(render=False);robot.update(.004)
        current=read()
        assert np.isfinite(current).all()
        observations.append(current)
        if k%25==0:
            packet=exposure(ctx,cams,current.reshape(2,8),1)
            im=Image.fromarray(np.hstack([packet[key] for key in ('head','left','right')]))
            overlay=ImageDraw.Draw(im)
            sid=int(np.searchsorted(counts.cumsum(),k,side='right'))
            overlay.rectangle((0,0,440,22),fill=(12,26,43))
            overlay.text((5,4),f'ISAAC SIM   /  EX001    ARCHIVE {sid+1:02d}/11     t={.004*k:06.2f} s',fill='white')
            im.save(run/f'{len(frames):06d}.jpg',quality=94)
            frames.append(k)
            if k%500==0:print('REPLAY',k,len(poses),flush=True)
        delay=.004*(k+1)-(time.monotonic()-start)
        if delay>0:time.sleep(delay)
    wall=time.monotonic()-start
    readings=np.array(observations)
    np.savez_compressed(run/'feedback.npz',readings=readings,frames=frames)
    err=np.abs(readings-poses).reshape(-1,2,8)[:,:,:6]
    summary=dict(steps=len(poses),sim_s=len(poses)*.004,wall_s=wall,frames=len(frames),
                 max_rad=float(err.max()),p95_rad=float(np.percentile(err,95)),
                 by_stage_max_rad=[float(seg.max()) for seg in np.split(err,counts.cumsum()[:-1])])
    (run/'summary.json').write_text(json.dumps(summary,indent=2))
    print('RESULT',summary,flush=True)

