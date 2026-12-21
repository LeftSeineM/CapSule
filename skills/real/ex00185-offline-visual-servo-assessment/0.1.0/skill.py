"""Offline visual-servo assessment for 85号红笔入笔筒.
Reads saved images/labels and SDK event logs only. Never imports a vendor client.
"""
import argparse,json,math
from pathlib import Path

def read_jsonl(path):
    rows=[]
    for n,line in enumerate(path.read_text(encoding='utf-8-sig').splitlines(),1):
        try: v=json.loads(line)
        except json.JSONDecodeError: continue
        if isinstance(v,dict): v['_line']=n; rows.append(v)
    return rows

def centroid(points): return (sum(float(p[0]) for p in points)/len(points),sum(float(p[1]) for p in points)/len(points))
def pixel_error(x):
    target=x.get('target_center_px') or list(centroid(x['top_manual']))
    grip=x['gripper_center_px']; dx=float(target[0])-float(grip[0]); dy=float(target[1])-float(grip[1]); w,h=x.get('image_size',[640,480])
    return {'target_center_px':target,'gripper_center_px':grip,'error_u_px':dx,'error_v_px':dy,'error_norm_px':math.hypot(dx,dy),'error_u_normalized':dx/w,'error_v_normalized':dy/h}
def main():
    p=argparse.ArgumentParser(); p.add_argument('--labels',type=Path,required=True); p.add_argument('--events',type=Path); p.add_argument('--calibration',type=Path); p.add_argument('--output',type=Path,required=True); a=p.parse_args()
    labels=json.loads(a.labels.read_text(encoding='utf-8')); rows=read_jsonl(a.events) if a.events and a.events.exists() else []
    moves=[r for r in rows if r.get('event')=='move_request']; samples=[r for r in rows if r.get('event')=='sample']
    missing=['validated left-wrist intrinsics and hand-eye transform','frame-level timestamp association between left RGB image and joint state','red-pen mask or keypoints for automatic target extraction','筒口 rim labels at several heights','gripper keypoints or calibrated TCP projection','commanded joint trajectory at the measured-state clock','post-lift object-relative motion labels for Held and Carry']
    if not a.calibration: missing.insert(0,'calibration file path')
    result={'mode':'offline_visual_servo_assessment','motion_submission':False,'sdk_client':False,'calibration_file':str(a.calibration) if a.calibration else None,'labels':len(labels),'pixel_error':[{'source':x.get('source'),'phase':x.get('phase'),'error':pixel_error(x)} for x in labels],'event_summary':{'available':bool(rows),'rows':len(rows),'move_requests':len(moves),'samples':len(samples),'has_image_timestamps':any(r.get('stamps',{}).get('left') for r in samples),'has_commanded_points':any(r.get('points') for r in moves),'has_measured_joints':any(r.get('state',{}).get('joints') for r in samples)},'candidate_action':{'type':'relative_camera_error_only','translation':'not emitted until hand-eye and depth-plane validation are present','rotation':'not estimated'},'missing_code_or_data':missing}
    a.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+chr(10),encoding='utf-8'); print(json.dumps({'output':str(a.output),'labels':len(labels),'motion_submission':False},ensure_ascii=False))
if __name__=='__main__': main()

