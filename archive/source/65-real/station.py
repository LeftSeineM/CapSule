"""Isaac Sim host. No scene labels, scores, rigid body coordinates or contacts exported."""
import argparse,json,os,sys,time,traceback
from pathlib import Path
from isaaclab.app import AppLauncher
parser=argparse.ArgumentParser()
AppLauncher.add_app_launcher_args(parser)
args=parser.parse_args()
app=AppLauncher(args).app
import numpy as np
from PIL import Image
import torch
import isaaclab.sim as sim
from isaaclab.sensors import Camera,CameraCfg
from rig import CFG,ROOT,NAMES,SIDES,rotation,make_robot,build_scene,R
RUN=Path(os.environ["RUN_DIR"])
DT=.004


def cameras():
    result=[]
    for i,name in enumerate(("head","left","right")):
        if not i:
            width,height=640,360
            k=np.array(CFG["head_K"]).reshape(3,3)
            k[:2]*=.5
        else:
            width,height=480,360
            k=np.array(CFG["wrist"][i-1]["K"]).reshape(3,3)
            k[:2]*=.75
        pin=sim.PinholeCameraCfg.from_intrinsic_matrix(k.ravel().tolist(),width=width,height=height,
                                                       clipping_range=(.022,4.5))
        cfg=CameraCfg(prim_path="/World/"+name,width=width,height=height,spawn=pin,
                      data_types=["rgb","distance_to_image_plane"] if not i else ["rgb"])
        result.append(Camera(cfg))
    return result


def positions(cams,q):
    poses=[(CFG["head"],CFG["rotation"])]
    for i in range(2):
        p=np.array(CFG["base"][i])
        rot=np.eye(3)
        for offset,axis,angle in zip(CFG["links"],CFG["axes"],q[i]):
            p+=rot@offset
            rot=rot@R.from_rotvec(np.array(axis)*angle).as_matrix()
        wrist=np.array(CFG["wrist"][i]["T"]).reshape(4,4)
        poses.append((p+rot@wrist[:3,3],rot@wrist[:3,:3]))
    for cam,(pos,rot) in zip(cams,poses):
        cam.set_world_poses(positions=torch.tensor([list(pos)],dtype=torch.float32,device=cam.device),
                            orientations=torch.tensor([rotation(rot)],dtype=torch.float32,device=cam.device),
                            convention="ros")


def exposure(ctx,cams,joints,frames=2):
    positions(cams,joints[:,:6])
    for _ in range(frames):
        ctx.render()
        for c in cams:
            c.update(DT,force_recompute=True)
    out={key:c.data.output["rgb"][0,:,:,:3].cpu().numpy().copy() for key,c in zip(("head","left","right"),cams)}
    depth=cams[0].data.output["distance_to_image_plane"][0].squeeze().cpu().numpy()
    rng=np.random.default_rng()
    mm=np.rint(depth*1000+rng.normal(0,1.25,depth.shape))
    mm[(~np.isfinite(depth))|(depth<.25)|(depth>1.5)|(rng.random(depth.shape)<.018)]=0
    out.update(depth=mm.astype(np.uint16),q=joints[:,:6].round(5),
               grip=(joints[:,6]-joints[:,7]+.13).round(5))
    return out


def main():
    ctx=sim.SimulationContext(sim.SimulationCfg(dt=DT,device="cpu",use_fabric=False))
    names=build_scene(int(os.getenv("SCENE_SEED","21")))
    robot=make_robot()
    cams=cameras()
    ctx.reset()
    robot.reset()
    order=[robot.joint_names.index(k) for k in NAMES]
    print("articulation",robot.joint_names,flush=True)
    q=robot.data.default_joint_pos.clone()
    robot.write_joint_state_to_sim(q,torch.zeros_like(q))
    robot.set_joint_position_target(q)
    robot.write_data_to_sim()
    for _ in range(140):
        ctx.step(render=False)
        robot.update(DT)
    def read():
        return robot.data.joint_pos[0,order].cpu().numpy().reshape(2,8).copy()
    def capture(tag):
        packet=exposure(ctx,cams,read(),6)
        print(tag,packet["q"],packet["grip"],np.count_nonzero(packet["depth"]),flush=True)
        np.savez_compressed(RUN/(tag+".npz"),**packet)
        Image.fromarray(np.hstack([packet[k] for k in ("head","left","right")])).save(RUN/(tag+".jpg"),quality=96)
    capture("home")
    if os.getenv("TRIAL")=="capture":
        return
    from session import operate
    operate(ctx,robot,cams,read,order,exposure,names,RUN)


try:
    main()
    print("COMPLETE",flush=True)
    os._exit(0)
except BaseException:
    traceback.print_exc()
    sys.stderr.flush()
    os._exit(1)
