"""Read-only SDK checks for 65. No SDK motor calls. Historical packets are replay only."""
from concurrent.futures import ThreadPoolExecutor
import time
import io
import numpy as np
from PIL import Image
from robot import CAL
from vision import cloud,table,rectangle,find_top
from scipy.ndimage import label,binary_opening,binary_closing
from scipy.spatial.transform import Rotation
from sdk_observation import SERIAL, ObservationFault, convert
from evidence import Hold,validate_packet,grip_check,camera_above,roof_check
from sdk_observation import Readback
from real_scene import inventory


def support_center(packet):
    """Measure the exposed upper wooden cap in the common head frame, before picking the roof."""
    xyz=cloud(packet["depth"])
    x,y,z=xyz.transpose(2,0,1)
    plane=table(xyz)
    h=plane+2*(CAL["dims"]["post"][2]+CAL["dims"]["long"][2])+CAL["dims"]["cap"][2]
    visible=(x>.35)&(x<1.0)&(abs(y)<.5)&(z>h-.008)&(z<h+.006)
    groups,count=label(binary_opening(binary_closing(visible)))
    found=[]
    for i in range(1,count+1):
        top=xyz[(groups==i)&visible]
        if len(top)<180:
            continue
        xy,axis,edges=rectangle(top[:,:2])
        if max(abs(np.asarray(edges)-CAL["dims"]["cap"][:2]))<.015:
            found.append(np.r_[xy,np.median(top[:,2])])
    if len(found)!=1:
        raise Hold("support not measurable before roof placement")
    return found[0]


def board_evidence(packet,reference=None):
    validate_packet(packet)
    grip_check(packet["grip"],"short",[0,1],reference)
    heights=camera_above(packet["q"],[0,1])
    return dict(wrist_height=heights,grip=packet["grip"].tolist())


def inspect_stage(packet,stage,*,support=None,reference=None):
    """Stage is supplied by the task executor. Never infer permission from a class label."""
    validate_packet(packet)
    if stage=="opening":
        return inventory(packet)
    if stage=="board_approach":
        return camera_above(packet["q"],[0,1])
    if stage in ("board_closed","board_lifted","board_arrived"):
        if stage!="board_closed" and reference is None:
            raise Hold("missing closure reference")
        return board_evidence(packet,reference)
    if stage=="cap_exposed":
        return support_center(packet)
    if stage=="roof_held":
        if support is None:
            raise Hold("remeasure cap before carrying roof")
        grip_check(packet["grip"],"roof",[1],reference)
        return roof_check(packet,support)
    if stage=="after_home":
        if min(packet["grip"])<.60 or np.max(abs(packet["q"]))>.06:
            raise Hold("home or release missing")
        points=cloud(packet["depth"])
        height=table(points)+sum(CAL["dims"][kind][2] for kind in ("post","long","post","short","cap"))
        hits=find_top(points,packet["head"],"roof",height)
        if len(hits)!=1:
            raise Hold("roof not uniquely visible after withdrawal")
        return dict(roof_visible=True,estimated_xy=hits[0]["xy"].tolist())
    raise ValueError(stage)


def seconds(msg):
    stamp=getattr(getattr(msg,"header",None),"stamp",None)
    if stamp is None:
        raise ObservationFault("source stamp unavailable")
    return stamp.sec+stamp.nanosec*1e-9


def joint_tf(packet):
    """Read a single coherent SDK TF batch using the EX001 joint axes."""
    frames={t.child_frame_id.lstrip("/"):t for t in packet.transforms}
    if "left_arm_link1" not in frames:
        return None
    angles={}
    times=[]
    for side in ("left","right"):
        for n,axis in enumerate([*CAL["axes"],[1,0,0]],1):
            jaw=n==7
            target=side+("_arm_gripper_motor_link" if jaw else f"_arm_link{n}")
            parent=side+("_arm_gripper_base_link" if jaw else
                         "_arm_base_link" if n==1 else f"_arm_link{n-1}")
            t=frames.get(target)
            if t is None or t.header is None or t.header.frame_id.lstrip("/")!=parent:
                raise ObservationFault("incomplete joint TF: "+target)
            times.append(seconds(t))
            rot=t.transform.rotation
            quat=np.array([rot.x,rot.y,rot.z,rot.w])
            if not np.isfinite(quat).all() or abs(np.linalg.norm(quat)-1)>.001:
                raise ObservationFault("invalid joint quaternion")
            rv=Rotation.from_quat(quat).as_rotvec()
            angle=float(rv@axis)
            if np.linalg.norm(rv-angle*np.asarray(axis))>.001:
                raise ObservationFault("unexpected joint axis")
            if not jaw:
                lo,hi=np.array(CAL["limits"])[:,n-1]
                if angle<lo-.01 and angle+2*np.pi<=hi+.01:
                    angle+=2*np.pi
                if not lo-.01<=angle<=hi+.01:
                    raise ObservationFault("joint outside calibrated range")
            angles[side+("_arm_gripper" if jaw else f"_arm_joint{n}")]=angle
    if not np.isfinite(times).all() or min(times)<=0 or np.ptp(times)>.001:
        raise ObservationFault("incoherent joint TF clock")
    return min(times),angles


def stationary_tf(robot):
    """Use real TF source time, cross-check each angle against joint readback."""
    stream=robot.tf.subscribe_tf(timeout=2.)
    try:
        frames=[]
        for batch in stream:
            sample=joint_tf(batch)
            if sample is None:
                continue
            if frames and sample[0]<=frames[-1][0]:
                raise ObservationFault("joint TF stopped advancing")
            frames.append(sample)
            if sample[0]-frames[0][0]>=.030:
                break
    finally:
        stream.close()
    if len(frames)<2 or frames[-1][0]-frames[0][0]<.030:
        raise ObservationFault("insufficient joint TF frames")
    # Use the first stamped sample, closest to the camera exposure, after
    # verifying that it remained stable through the full observation window.
    at,angles=frames[0]
    direct=robot.state.get_all_joint_states(timeout=2.)
    observed=dict(zip(direct.name,direct.position,strict=True))
    if not 0<=time.time()-at<.25:
        raise ObservationFault("stale TF")
    errors=[]
    for key,value in angles.items():
        if key not in observed or not np.isfinite(observed[key]):
            raise ObservationFault("missing joint feedback: "+key)
        errors.append(abs(value-observed[key]))
        if max(abs(q[key]-value) for _,q in frames)>.004:
            raise ObservationFault("joint changed during stationary check")
    if max(errors)>.004:
        raise ObservationFault("TF/encoder disagreement")
    return at,angles,max(errors)


def _jaw(gripper):
    stream=gripper.get_joint_states_stream(timeout=2.)
    try:
        return next(stream)
    finally:
        stream.close()


def read_stationary(robot,meta,recorder_health,gate):
    """Poll a stationary, already-configured SDK session on the robot's clock.

    meta is the current TF and intrinsics from the SDK calibration capture.
    The caller supplies the existing recording monitor and one Readback per
    connection. A failure invalidates the entire session, without retrying writes.
    """
    if gate.fault:
        raise ObservationFault("connection invalidated")
    try:
        from x2robot.sdk import ManipulatorControlMode
        serial=robot.system.get_static_info(timeout=3).device_sn
        if serial!=SERIAL:
            raise ObservationFault("wrong SDK serial")
        mode=robot.robot_control.get_manipulator_control_mode(timeout=3).mode
        if mode!=ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS:
            raise ObservationFault("SDK joint mode unavailable")
        # Depth is the slowest source. Use its exposure as an anchor, then
        # collect RGB and TF immediately. Keep the original skew limit.
        depth_msg=robot.head_camera.get_depth_image(timeout=2.)
        streams={"head":robot.head_camera.get_rgb_image,
                 "left":robot.left_arm_camera.get_raw_image,"right":robot.right_arm_camera.get_raw_image,
                 "left_arm":robot.left_arm.get_joint_states,"right_arm":robot.right_arm.get_joint_states}
        with ThreadPoolExecutor(max_workers=8) as pool:
            tf_sample=pool.submit(stationary_tf,robot)
            jobs={k:pool.submit(fn,timeout=2.) for k,fn in streams.items()}
            for s in ("left","right"):
                jobs[s+"_grip"]=pool.submit(_jaw,getattr(robot,s+"_gripper"))
            raw={k:v.result() for k,v in jobs.items()}
            raw["depth"]=depth_msg
        current=dict(meta)
        joints={"lift_joint":robot.lift.get_lift_position(timeout=2.).position}
        arm_keys=("left_arm","right_arm","left_grip","right_grip")
        stamps={k:seconds(raw[k]) for k in ("head","depth","left","right")}
        for key in arm_keys:
            joints.update(zip(raw[key].name,raw[key].position,strict=True))
        if any(getattr(raw[k],"header",None) is None for k in arm_keys):
            at,angles,err=tf_sample.result()
            for key,value in angles.items():
                if not abs(joints[key]-value)<=.004:
                    raise ObservationFault("joint changed since camera exposure: "+key)
            joints.update(angles)
            stamps.update(dict.fromkeys(arm_keys,at))
            source="sdk_dynamic_tf"
        else:
            stamps.update({k:seconds(raw[k]) for k in arm_keys})
            source="sdk_joint_state"
            err=None
        recording=recorder_health()
        gate.check(serial,True,stamps,time.time(),recording)
        current["joints"]=joints
        depth=bytes(raw["depth"].data)
        sig=depth.find(b"\x89PNG\r\n\x1a\n")
        if sig<0:
            raise ObservationFault("depth PNG missing")
        with Image.open(io.BytesIO(depth[sig:])) as image:
            raw_depth=np.asarray(image)
            if image.mode not in ("I;16","I;16L","I") or raw_depth.min()<0 or raw_depth.max()>65535:
                raise ObservationFault("depth format")
        views={k:np.asarray(Image.open(io.BytesIO(raw[k].data)).convert("RGB")) for k in ("head","left","right")}
        image=convert(current,raw_depth.astype(np.uint16),views)
        validate_packet(image)
        if time.time()-min(stamps.values())>.30:
            raise ObservationFault("observation stale after registration")
        image["joint_time_source"]=source
        image["tf_encoder_max_error_rad"]=err
        return image,stamps
    except Exception:
        gate.fault=True
        raise


class SDKReview:
    """One read-only review session. A failed read invalidates all cached references."""
    def __init__(self,robot,recorder_health):
        self.robot=robot
        self.recording=recorder_health
        self.gate=Readback()
        self.reference=None
        self.support=None
        self.prev=None

    def inspect(self,stage,meta):
        try:
            packet,stamps=read_stationary(self.robot,meta,self.recording,self.gate)
            if stage=="board_lifted" and self.prev!="board_closed":
                raise Hold("missing board closure evidence")
            if stage=="board_arrived" and self.prev!="board_lifted":
                raise Hold("missing trial lift evidence")
            if stage=="roof_held" and self.prev!="cap_exposed":
                raise Hold("missing current support reference")
            evidence=inspect_stage(packet,stage,support=self.support,
                                   reference=self.reference if stage in ("board_lifted","board_arrived") else None)
            if stage=="board_closed":
                self.reference=packet["grip"].copy()
            elif stage!="board_lifted":
                self.reference=None
            self.support=evidence if stage=="cap_exposed" else None
            self.prev=stage
            return evidence,stamps
        except Exception:
            self.gate.fault=True
            self.reference=self.support=self.prev=None
            raise
