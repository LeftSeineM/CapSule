"""Export only pre-trial sensor, kinematic and tool calibration. Run on the workstation."""
import json
from pathlib import Path
import sys
import yaml

here=Path(__file__).resolve().parent
root=here.parents[1]
sys.path.insert(0,str(here.parent/"EX001搭塔视觉闭环"))
from hardware import HOME,BASE,ROT,HEAD,FOCAL,TCP,LIMIT,AXES,TRANSLATIONS,DIMS,SIDES,record,JOINTS,joint,fk
import numpy as np
from scipy.spatial.transform import Rotation as R

def factory(name):
    rec=yaml.safe_load((root/".tmp"/f"quick_factory_{name}.yaml").read_text(encoding="utf8"))
    assert rec["robot_id"]=="CONFIGURE_DEVICE_SERIAL"
    return rec["topic list"]

ext=factory("external_params")
intr=factory("intrinsics")
kin={}
wrist=[]
for i,side in enumerate(SIDES):
    p,o=fk(i,HOME[i])
    ref,quat=record[["leftflange","flange"][i]]
    assert np.linalg.norm(p-o@TCP-ref)<1.e-5
    assert np.linalg.norm(o-R.from_quat(quat).as_matrix())<1.e-4
    for suffix in [f"joint{i}" for i in range(1,7)]+["gripper_left_joint","gripper_right_joint"]:
        key=side+"_arm_"+suffix
        j=joint(key)
        kin[key]=dict(origin=j.find("origin").attrib,limit=j.find("limit").attrib)
    w=intr[side+"_greep_camera"]
    wrist.append(dict(T=ext[side+"_greep_action"]["transform"]["data"],
                      K=w["camera_matrix"]["data"],D=w["dist_coeffs"]["data"]))
cfg=dict(base=BASE,home=HOME,head=HEAD,rotation=ROT,head_K=record["intr"]["ci"][0],
         head_D=record["intr"]["ci"][1],wrist=wrist,tcp=TCP,limits=LIMIT,axes=AXES,
         links=TRANSLATIONS,dims=DIMS,kin=kin,depth=record["depth"],depth_K=record["intr"]["di"][0])
(here/"calibration.json").write_text(json.dumps(cfg,default=lambda x:x.tolist(),indent=2),encoding="utf8")
