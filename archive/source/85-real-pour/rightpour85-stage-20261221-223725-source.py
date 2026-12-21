
import socket,subprocess,fcntl,os,json,time,base64,hashlib,importlib.metadata
from pathlib import Path
assert socket.gethostname()=='xr-ex001-85'
fd=os.open('CONFIGURE_LOCAL_PATH',os.O_RDONLY|os.O_DIRECTORY)
fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
assert not subprocess.check_output(['ss','-Htn','state','established','( sport = :50051 or dport = :50051 or sport = :8770 or dport = :8770 )']).strip()
assert not subprocess.check_output(['ss','-Hltn','sport = :8770']).strip()
from x2robot import connect
assert importlib.metadata.version('x2robot')=='1.0.9'
r=connect('x2://127.0.0.1:50051',model='quanta_x1')
try:
 s=r.system.get_static_info(timeout=2)
 assert s.device_sn=='CONFIGURE_DEVICE_SERIAL' and s.device_name=='xr-ex001-85' and str(s.model).lower()=='ex001'
 def obs():
  q=r.state.get_all_joint_states(timeout=2);return dict(wall_ns=time.time_ns(),joints=dict(zip(q.name,q.position)),lift_m=r.lift.get_lift_position(timeout=2).position)
 take='rightpour85-stage-20261221-223725'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.01125335693359375, 'left_arm_joint1': -0.10948657989501953, 'left_arm_joint2': 0.0024929046630859375, 'left_arm_joint3': -0.032021522521972656, 'left_arm_joint4': 0.049782752990722656, 'left_arm_joint5': 0.042153358459472656, 'left_arm_joint6': 0.08411502838134766, 'lift_joint': 0.7800108337402344, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.0017261505126953125, 'right_arm_joint2': 0.009012222290039062, 'right_arm_joint3': -0.018215179443359375, 'right_arm_joint4': 0.12073707580566406, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': -0.00018310546875, 'head_yaw_joint': -0.00054931640625}
 """Passive veto monitor for the previously reported 85 lift fault. Never sends control commands."""
 import json,time,threading,subprocess,shlex,datetime,math
 class Health:
     def __init__(self,script,trace):
         self.trace=trace
         self.fault=None
         self.values={}
         self.errors={}
         self.seen={}
         self.lock=threading.Lock()
         self.process=subprocess.Popen(['docker','exec','-i','ex001-tools-1','bash','-lc',
             'source /opt/ros/jazzy/setup.bash && source /opt/xr/bot/setup.bash && python3 -Bu -'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL)
         self.process.stdin.write(script.encode())
         self.process.stdin.close()
         self.thread=threading.Thread(target=self.read,daemon=True)
         self.thread.start()
     def read(self):
         try:
             with self.trace.open('xb') as f:
                 for raw in self.process.stdout:
                     f.write(raw)
                     row=json.loads(raw)
                     if row['event']!='sample':continue
                     when=datetime.datetime.fromisoformat(row['received_utc']).timestamp()
                     msg=row['message']
                     topic=row['topic']
                     with self.lock:
                         if topic=='/robot_state':
                             if msg['error_msg'] or msg['robot_state']!=0:
                                 self.fault=('robot_state',msg)
                             self.seen['robot_state']=when
                         if topic=='/application/error_codes':
                             for x in msg['error_codes']:
                                 if x['level']>=3 or x['error_code'] in [307473,262422,262423]:
                                     self.fault=('application',x)
                         if topic=='/application/status_code':
                             if any(x['level']>=3 or x['error_code'] in (307473,262422,262423) for x in msg['error_code']):self.fault=('status',msg)
                             key=msg['domain'],msg['unit']
                             if key in [(4,177),(7,2)]:
                                 if msg['state_code']!=2 or any(not(key==(7,2) and e.get('level')==1 and e.get('error_code')==1 and e.get('exception')=='/camera_head_front/color/image_raw/compressed') for e in msg['error_code']):self.fault=('status',msg)
                                 self.seen[str(key)]=when
                         if topic=='/diagnostics':
                             for item in msg['status']:
                                 name=item['hardware_id']
                                 if name not in ('left_arm','right_arm','left_arm_gripper','right_arm_gripper') or not item['name'].endswith(': Motor Status'):continue
                                 count=1 if name.endswith('gripper') else 6
                                 v={x['key']:x['value'] for x in item['values']}
                                 temps=[float(x) for k,x in v.items() if k.endswith('_temp')]
                                 codes=[int(x) for k,x in v.items() if k.endswith('_error_code')]
                                 if (len(temps)!=count or not all(math.isfinite(x) for x in temps) or len(codes)!=count or any(codes)
                                     or int(v['Enabled Motors'])!=count or int(v['Error Count']) or int(v['Warning Count']) or item['level'] not in ('\x00',0)):
                                     self.fault=('diagnostic',item)
                                 self.seen[name]=when
                                 self.values[name]=temps
                 f.flush()
         except Exception as e:
             self.fault=('observer',repr(e))
     def check(self):
         with self.lock:
             if self.fault:raise RuntimeError(str(self.fault)[:500])
             if self.process.poll() is not None:raise RuntimeError('passive monitor ended')
             for k in ['robot_state','(4, 177)','(7, 2)','left_arm','right_arm','left_arm_gripper','right_arm_gripper']:
                 age=time.time()-self.seen.get(k,0)
                 if not 0<=age<(.45 if k=='robot_state' else 2.5):raise RuntimeError('diagnostic not current '+k)
             return self.values.copy()
     def ready(self):
         for _ in range(100):
             if self.fault:break
             if len(self.seen)==7:break
             time.sleep(.1)
         return self.check()


 from x2robot.sdk import RobotModeParam,RobotWorkMode,ManipulatorControlMode,ManipulatorControlModeParam
 def enable_session(robot,check):
  check()
  ack=robot.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK),timeout=4)
  if ack.is_success is not True:raise RuntimeError('work mode refused')
  check()
  joint=ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS
  ack=robot.robot_control.set_manipulator_control_mode(ManipulatorControlModeParam(mode=joint),timeout=4)
  if ack.is_success is not True:raise RuntimeError('joint mode refused')
  check()
  if robot.robot_control.get_manipulator_control_mode(timeout=1).mode!=joint:raise RuntimeError('mode mismatch')
  check()

 def mode_before_activation():
  try:return str(r.robot_control.get_manipulator_control_mode(timeout=2).mode)
  except Exception as e:
   if 'Control mode is not set' in str(e):return 'unset before activation'
   raise
 import threading,traceback
 root=Path.home()/'cap_runs'/take
 root.mkdir(mode=0o700)
 def log(event,**kw):
  row=json.dumps(dict(event=event,wall=time.time(),**kw),allow_nan=False)
  with (root/'events.jsonl').open('a') as f:f.write(row+'\n')
  print(row,flush=True)
 last={};errors=[];threads=[];done=threading.Event();counts={}
 def cam(n,fn):
  try:
   stream=fn()
   with (root/(n+'.mjpg')).open('xb') as f,(root/(n+'.jsonl')).open('x') as g:
    for m in stream:
     if done.is_set():break
     b=bytes(m.data);ts=m.header.stamp;stamp=ts.sec+ts.nanosec*1e-9
     if not (b.startswith(b'\xff\xd8') and b.rstrip(b'\x00').endswith(b'\xff\xd9') and 0<=time.time()-stamp<.5):
      continue
     if not (stamp>last.get(n,0)):
      continue
     g.write(json.dumps([stamp,f.tell(),len(b)])+'\n');f.write(b)
     last[n]=stamp;counts[n]=counts.get(n,0)+1
     (root/(n+'.jpg')).write_bytes(b)
   stream.close()
  except Exception as e:errors.append([n,repr(e)])
 def can():
  try:
   with (root/'can.log').open('x') as f:
    for l in canproc.stdout:
     if done.is_set():break
     f.write(l);tm,dev,payload=l.split();last[payload.split('#')[0]]=float(tm[1:-1])
  except Exception as e:errors.append(['can',repr(e)])
 def bus():
  import re
  b=subprocess.check_output(['ip','-details','-statistics','link','show','can3'],text=True,timeout=2)
  assert 'ERROR-ACTIVE (berr-counter tx 0 rx 0)' in b and all(not any(map(int,l.split()[2:5])) for l in re.findall(r'(?:RX|TX):.*\n([^\n]+)',b)),b
 def guard():
  h.check()
  if errors:raise RuntimeError(str(errors))
  callers=[('head',r.head_camera.get_rgb_image),('left',r.left_arm_camera.get_raw_image),('right',r.right_arm_camera.get_raw_image)]
  for view,fetch in callers:
   if not 0<=time.time()-last.get(view,0)<.45:
    frame=fetch(timeout=.35)
    ts=frame.header.stamp
    stamp=ts.sec+ts.nanosec*1e-9
    raw=bytes(frame.data)
    if not (0<=time.time()-stamp<.45 and raw.startswith(b'\xff\xd8') and raw.rstrip(b'\x00').endswith(b'\xff\xd9')):
     raise RuntimeError(f'stale {view} after SDK single-frame fetch')
    name=f'{view}-reacquired-{ts.sec}-{ts.nanosec}.jpg'
    (root/name).write_bytes(raw)
    last[view]=max(stamp,last.get(view,0))
    log('camera_reacquired',view=view,frame=name,source_stamp=stamp)
    h.check()
    if errors:raise RuntimeError(str(errors))
  for n in ['head','left','right','181','281','701']:
   if not 0<=time.time()-last.get(n,0)<(.12 if n in ('181','281') else .25 if n=='701' else .45):raise RuntimeError('stale '+n)
 bus()
 h=Health(monitor,root/'ros.jsonl')
 canproc=subprocess.Popen(['stdbuf','-oL','candump','-L','can3,181:7FF,281:7FF,701:7FF'],stdout=subprocess.PIPE,text=True)
 try:
  for fn,args in [(can,()),(cam,('head',r.head_camera.get_rgb_video_stream)),(cam,('left',r.left_arm_camera.get_video_stream)),(cam,('right',r.right_arm_camera.get_video_stream))]:
   th=threading.Thread(target=fn,args=args,daemon=True);th.start();threads.append(th)
  h.ready();guard();bus()
  before=obs();log('before',readback=before,counts=counts,health=h.check(),dynamic=str(r.system.get_dynamic_info(timeout=2))[:500],mode=mode_before_activation())
  for _ in range(10):time.sleep(.05);guard()
  action="from x2robot.sdk import GripperPosition, JointPositions\n\ndef protect():\n    guard()\n    bus()\n    assert r.system.get_static_info(timeout=2).device_sn=='CONFIGURE_DEVICE_SERIAL'\n    assert not subprocess.check_output(['ss','-Hltn','sport = :8770']).strip()\n    peers=subprocess.check_output(['ss','-Htnp','state','established','dport = :50051'],text=True)\n    assert peers.strip() and all('pid='+str(os.getpid())+',' in line for line in peers.splitlines()),'unexpected client'\n\ndef capture(label):\n    guard()\n    for n,fn in [('head',r.head_camera.get_rgb_image),('depth',r.head_camera.get_depth_image),('left',r.left_arm_camera.get_raw_image),('right',r.right_arm_camera.get_raw_image)]:\n        m=fn(timeout=2)\n        stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9\n        assert 0<=time.time()-stamp<.5,'stale '+n\n        (root/(label+'-'+n+('.bin' if n=='depth' else '.jpg'))).write_bytes(bytes(m.data))\n\nprotect()\nactual_reference=obs()['joints']\ndifferences={n:actual_reference[n]-v for n,v in expected.items()}\nmax_change=max(map(abs,differences.values()))\nif max_change>=.012:\n    log('reference_mismatch',deltas={n:d for n,d in differences.items() if abs(d)>.004})\nassert max_change<.012,'reference changed'\ncapture('premotion')\nprotect()\nstart=obs()['joints']\nlog('verified_start',joints=start)\nassert max(abs(start[n]-v) for n,v in expected.items())<.012,'pose changed at activation'\nside=plan.get('side','left')\nassert side in ('left','right')\nnames=[side+'_arm_joint'+str(i) for i in range(1,7)]\narm=r.left_arm if side=='left' else r.right_arm\nif plan.get('op')=='open':\n    log('begin',stage='open_left_at_approach',readback=obs())\n    reply=r.left_gripper.set_position(GripperPosition(position=plan['grip_target']),timeout=3)\n    log('open_reply',reply=str(reply))\n    assert reply.is_success,'open command refused'\n    samples=[]\n    for i in range(20):\n        time.sleep(.12)\n        guard()\n        actual=obs()['joints']\n        assert max(abs(actual[n]-v) for n,v in start.items() if n!='left_arm_gripper')<.012,'held axis moved'\n        samples.append(actual['left_arm_gripper'])\n        if len(samples)>=3 and min(samples[-3:])>.68 and max(samples[-3:])-min(samples[-3:])<.003:\n            break\n    capture('postmotion')\n    log('open_readback',samples=samples,readback=obs())\n    assert len(samples)>=3 and .68<samples[-1]<.82 and max(samples[-3:])-min(samples[-3:])<.003,'open did not settle'\n    protect()\n    log('open_accepted',readback=obs())\nelif plan.get('op') in ('close','snug'):\n    if plan['op']=='close':\n        assert .68<start['left_arm_gripper']<.82,'left gripper is not open at the reviewed grasp'\n    else:\n        assert .47<start['left_arm_gripper']<.55 and start['left_arm_gripper']-plan['grip_target']<=.10,'unexpected grip for preloaded adjustment'\n    log('begin',stage='close_left_on_bottle' if plan['op']=='close' else 'snug_left_on_bottle',readback=obs())\n    reply=r.left_gripper.set_position(GripperPosition(position=plan['grip_target']),timeout=3)\n    log('close_reply',reply=str(reply))\n    assert reply.is_success,'close command refused'\n    samples=[]\n    for i in range(14):\n        time.sleep(.12)\n        guard()\n        actual=obs()['joints']\n        assert max(abs(actual[n]-v) for n,v in start.items() if n!='left_arm_gripper')<.012,'held axis moved'\n        samples.append(actual['left_arm_gripper'])\n        if len(samples)>=3 and max(samples[-3:])-min(samples[-3:])<.005:\n            break\n    capture('postmotion')\n    log('close_readback',samples=samples,readback=obs())\n    assert len(samples)>=3 and .18<samples[-1]<.76 and max(samples[-3:])-min(samples[-3:])<.005,'close did not settle'\n    protect()\n    log('close_observed',readback=obs())\nelse:\n    def execute_motion():\n        # Bounded single-stage path, checked locally before this session.\n        goal=plan['target_q']\n        stage_name=plan.get('stage','left_approach_high')\n        level='fk_chain' in plan\n        if level:\n            import numpy as np\n            def tcp(joints):\n                matrix=np.eye(4)\n                for item in plan['fk_chain']:\n                    matrix=matrix@np.array(item['local'])\n                    if item['axis'] is not None:\n                        x,y,z=item['axis']\n                        cross=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])\n                        angle=joints[item['joint']]\n                        rotation=np.eye(3)+math.sin(angle)*cross+(1-math.cos(angle))*(cross@cross)\n                        matrix[:3,:3]=matrix[:3,:3]@rotation\n                return (matrix[:3,3]+matrix[:3,:3]@np.array(plan['tip_offset'])).tolist()\n            import math\n            start_tip=tcp(start)\n            assert abs(start_tip[2]-plan['measured_start_tcp'][2])<.005,'left tip height changed after review'\n        if 'nodes' in plan:\n            nodes=plan['nodes']\n        else:\n            nodes=[[start[n] for n in names],goal]\n        log('begin',stage=stage_name,start=start,target=goal,nodes=len(nodes))\n        def smooth_rows():\n            import bisect,math\n            distances=[0.]\n            for a,b in zip(nodes,nodes[1:]):\n                distances.append(distances[-1]+max(abs(x-y) for x,y in zip(a,b)))\n            count=max(40,math.ceil(distances[-1]*1.875/plan.get('rate_step_rad',.002)))\n            for i in range(1,count+1):\n                x=i/count\n                distance=distances[-1]*x**3*(10-15*x+6*x*x)\n                k=min(len(nodes)-2,max(0,bisect.bisect_right(distances,distance)-1))\n                size=distances[k+1]-distances[k]\n                f=(distance-distances[k])/size if size else 1.\n                yield k,i,[a+f*(b-a) for a,b in zip(nodes[k],nodes[k+1])]\n        if plan.get('continuous'):\n            path=smooth_rows()\n        else:\n            def segment_rows():\n                for segment,(a,b) in enumerate(zip(nodes,nodes[1:])):\n                    delta=[x-y for x,y in zip(b,a)]\n                    steps=max(8,int(max(map(abs,delta))/.0015)+1)\n                    for i in range(1,steps+1):\n                        x=i/steps\n                        u=x**3*(10-15*x+6*x*x)\n                        yield segment,i,[v+u*d for v,d in zip(a,delta)]\n            path=segment_rows()\n        for segment,i,row in path:\n                tick=time.monotonic()\n                guard()\n                reply=arm.set_joint_positions(JointPositions(positions=row),timeout=.6)\n                assert reply.is_success,'joint command refused'\n                if i%4==0:\n                    state=obs()\n                    actual=state['joints']\n                    error=max(abs(actual[n]-v) for n,v in zip(names,row))\n                    extra={'tcp_m':tcp(actual)} if level else {}\n                    log('move_feedback',segment=segment,seq=i,error=error,readback=state,**extra)\n                    assert error<.05,'following error'\n                    if level:assert extra['tcp_m'][2]>=start_tip[2]-.008,'left tip fell below checked level'\n                    assert max(abs(actual[n]-v) for n,v in start.items() if n not in names)<.012,'held axis moved'\n                time.sleep(max(0,.025-(time.monotonic()-tick)))\n        for _ in range(5):\n            guard()\n            time.sleep(.1)\n        protect()\n        state=obs()\n        err=max(abs(state['joints'][n]-v) for n,v in zip(names,goal))\n        extra={'start_tcp_m':start_tip,'actual_tcp_m':tcp(state['joints'])} if level else {}\n        log('endpoint',error_rad=err,readback=state,**extra)\n        capture('postmotion')\n        assert err<.025,'stage endpoint did not settle'\n        log('left_stage_accepted',stage=stage_name,readback=state)\n    try:\n        execute_motion()\n    except Exception:\n        try:\n            capture('stopped')\n            log('stopped_readback',readback=obs())\n        except Exception as observation_error:\n            log('stopped_observation_error',detail=str(observation_error))\n        raise\n"
  import select,sys

  def get_ready(i):
      guard()
      label='ready'+str(i)
      for n,fn in [('head',r.head_camera.get_rgb_image),('depth',r.head_camera.get_depth_image),('left',r.left_arm_camera.get_raw_image),('right',r.right_arm_camera.get_raw_image)]:
          frame=fn(timeout=2)
          stamp=frame.header.stamp.sec+frame.header.stamp.nanosec*1e-9
          assert 0<=time.time()-stamp<.5,'stale '+n
          (root/(label+'-'+n+('.bin' if n=='depth' else '.jpg'))).write_bytes(bytes(frame.data))
      log('ready',label=label,seq=i,readback=obs())

  guard()
  assert -.02<obs()['joints']['left_arm_gripper']<.82,'unexpected grasp state'
  enable_session(r,guard)
  time.sleep(.3)
  for sequence in range(1,21):
      get_ready(sequence)
      end=time.monotonic()+110
      while not select.select([sys.stdin],[],[],.1)[0]:
          guard()
          if time.monotonic()>=end:
              break
      else:
          line=sys.stdin.readline()
          if not line:break
          plan=json.loads(line)
          if plan.get('op')=='finish':break
          assert plan['source']==take+'/ready'+str(sequence),'wrong observation'
          assert min(plan['distances_m'].values())>0,'path contains contact'
          expected=plan['start']
          scope=dict(globals(),**locals())
          exec(action,scope)
          for n in ('head.jpg','left.jpg','right.jpg','depth.bin'):
              for pose in ('premotion','postmotion','stopped'):
                  src=root/(pose+'-'+n)
                  if src.exists():src.rename(root/(str(sequence)+'-'+pose+'-'+n))
          continue
      break
  guard();log('after',readback=obs(),health=h.check())
 except Exception as e:
  log('error',detail=str(e)[:500],cams=errors,seen=list(last));raise
 finally:
  time.sleep(.4);done.set();canproc.terminate()
  for th in threads:th.join(1)
  h.process.terminate();h.thread.join(1)
  log('sealed',counts=counts,errors=errors,alive=[th.name for th in threads if th.is_alive()],health_fault=str(h.fault))


finally:
 r.close()
