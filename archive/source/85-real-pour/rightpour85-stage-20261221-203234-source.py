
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
 take='rightpour85-stage-20261221-203234'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.09031105041503906, 'left_arm_joint2': 1.9168739318847656, 'left_arm_joint3': -0.7472295761108398, 'left_arm_joint4': -0.7372016906738281, 'left_arm_joint5': 0.08678531646728516, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000000000000004, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4005546569824219, 'right_arm_joint2': 0.03087139129638672, 'right_arm_joint3': -0.02089977264404297, 'right_arm_joint4': 0.12531471252441406, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': 0.00018310546875}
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
                                 if msg['error_code'] or msg['state_code']!=2:self.fault=('status',msg)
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
     assert b.startswith(b'\xff\xd8') and b.rstrip(b'\x00').endswith(b'\xff\xd9') and 0<=time.time()-stamp<.5
     assert stamp>last.get(n,0)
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
  plan={'op': 'move', 'stage': 'left_last_insert', 'nodes': [[-0.09031105041503906, 1.9168739318847656, -0.7472295761108398, -0.7372016906738281, 0.08678531646728516, -0.01735687255859375], [-0.09248906968801081, 1.9218941424266287, -0.7550771481558488, -0.7342939968471961, 0.08876280113456103, -0.01827326543145197], [-0.09464520848358624, 1.926913703442305, -0.7629533491190803, -0.7313560252451541, 0.09072034684745103, -0.019180769914184922], [-0.09677977512348415, 1.9319329463928814, -0.7708583336046233, -0.7283879939432271, 0.0926582341132086, -0.020079513226447694], [-0.09889307257711613, 1.9369522011715476, -0.7787922643547298, -0.7253901100172654, 0.09457673861083464, -0.020969620199933092], [-0.10098539856620734, 1.9419717962673246, -0.7867553123126488, -0.722362569686129, 0.09647613128352814, -0.021851213333451493], [-0.10305704566736527, 1.9469920589285468, -0.7947476566919025, -0.7193055584462977, 0.09835667842941537, -0.02272441284652426]], 'target_q': [-0.10305704566736527, 1.9469920589285468, -0.7947476566919025, -0.7193055584462977, 0.09835667842941537, -0.02272441284652426], 'goal': [0.7730563226336132, 0.231, 0.7968722669645185], 'start': {'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.09031105041503906, 'left_arm_joint2': 1.9168739318847656, 'left_arm_joint3': -0.7472295761108398, 'left_arm_joint4': -0.7372016906738281, 'left_arm_joint5': 0.08678531646728516, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000000000000004, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4005546569824219, 'right_arm_joint2': 0.03087139129638672, 'right_arm_joint3': -0.02089977264404297, 'right_arm_joint4': 0.12531471252441406, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': 0.00018310546875}, 'source': 'rightpour85-stage-20261221-203127', 'distances_m': {'left_arm_link1/head_yaw_link': 0.3052833765194052, 'left_arm_link1/head_pitch_link': 0.3301976985372007, 'left_arm_link1/right_arm_link1': 0.4319524925984502, 'left_arm_link1/right_arm_link2': 0.40104066331596006, 'left_arm_link1/right_arm_link3': 0.3935424540193288, 'left_arm_link1/right_arm_link4': 0.4395591910726322, 'left_arm_link1/right_arm_link5': 0.4836603197985574, 'left_arm_link1/right_arm_link6': 0.5181612293832761, 'left_arm_link1/right_arm_gripper_base_link': 0.5083796393798594, 'left_arm_link1/right_arm_gripper_left_link': 0.5303526646634287, 'left_arm_link1/right_arm_gripper_right_link': 0.572711118686438, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5667251436869502, 'left_arm_link2/lift_link': 0.0193213321915242, 'left_arm_link2/head_yaw_link': 0.23036032362211806, 'left_arm_link2/head_pitch_link': 0.21801414052300414, 'left_arm_link2/right_arm_link1': 0.4396341673823464, 'left_arm_link2/right_arm_link2': 0.4147411044217648, 'left_arm_link2/right_arm_link3': 0.4071965061817726, 'left_arm_link2/right_arm_link4': 0.44415936338723744, 'left_arm_link2/right_arm_link5': 0.48454616708035153, 'left_arm_link2/right_arm_link6': 0.5179761583530987, 'left_arm_link2/right_arm_gripper_base_link': 0.5103750083184546, 'left_arm_link2/right_arm_gripper_left_link': 0.5287152475325791, 'left_arm_link2/right_arm_gripper_right_link': 0.572943743220179, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5594114233531844, 'left_arm_link3/lift_link': 0.18696356386516033, 'left_arm_link3/head_yaw_link': 0.22686711023968908, 'left_arm_link3/head_pitch_link': 0.21656848904150208, 'left_arm_link3/left_arm_link1': 0.19450851490968363, 'left_arm_link3/right_arm_link1': 0.4843437247820371, 'left_arm_link3/right_arm_link2': 0.48245862131853307, 'left_arm_link3/right_arm_link3': 0.4590372785651367, 'left_arm_link3/right_arm_link4': 0.45681860716982303, 'left_arm_link3/right_arm_link5': 0.48667850980447885, 'left_arm_link3/right_arm_link6': 0.5178626883239107, 'left_arm_link3/right_arm_gripper_base_link': 0.5017333092774773, 'left_arm_link3/right_arm_gripper_left_link': 0.5077119338727809, 'left_arm_link3/right_arm_gripper_right_link': 0.5589678646073978, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5378920095606952, 'left_arm_link4/lift_link': 0.21918463866889365, 'left_arm_link4/head_yaw_link': 0.38592736316019394, 'left_arm_link4/head_pitch_link': 0.4055302963870243, 'left_arm_link4/left_arm_link1': 0.20000993591706528, 'left_arm_link4/left_arm_link2': 0.1613726352142825, 'left_arm_link4/right_arm_link1': 0.4841662013032916, 'left_arm_link4/right_arm_link2': 0.4897159801304378, 'left_arm_link4/right_arm_link3': 0.49438752838482286, 'left_arm_link4/right_arm_link4': 0.48550528704969453, 'left_arm_link4/right_arm_link5': 0.49947088750539403, 'left_arm_link4/right_arm_link6': 0.515116803884134, 'left_arm_link4/right_arm_gripper_base_link': 0.4977473646817708, 'left_arm_link4/right_arm_gripper_left_link': 0.5032756116547655, 'left_arm_link4/right_arm_gripper_right_link': 0.5549036628089039, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5350472988631659, 'left_arm_link5/lift_link': 0.25949890622627353, 'left_arm_link5/head_yaw_link': 0.4568099055886134, 'left_arm_link5/head_pitch_link': 0.4744317316241577, 'left_arm_link5/left_arm_link1': 0.26381600207084777, 'left_arm_link5/left_arm_link2': 0.23433096551198732, 'left_arm_link5/left_arm_link3': 0.020858661192405436, 'left_arm_link5/right_arm_link1': 0.5172789230215971, 'left_arm_link5/right_arm_link2': 0.523698897763488, 'left_arm_link5/right_arm_link3': 0.5342080294983887, 'left_arm_link5/right_arm_link4': 0.5221457798595097, 'left_arm_link5/right_arm_link5': 0.5294403969772948, 'left_arm_link5/right_arm_link6': 0.5404843682270685, 'left_arm_link5/right_arm_gripper_base_link': 0.5132513060221076, 'left_arm_link5/right_arm_gripper_left_link': 0.5184969269999372, 'left_arm_link5/right_arm_gripper_right_link': 0.5716525948628536, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.547821364260922, 'left_arm_link6/lift_link': 0.3089647439266731, 'left_arm_link6/head_yaw_link': 0.5228745026073761, 'left_arm_link6/head_pitch_link': 0.544793443581509, 'left_arm_link6/left_arm_link1': 0.3173262054237385, 'left_arm_link6/left_arm_link2': 0.3038999994998401, 'left_arm_link6/left_arm_link3': 0.08987923444283175, 'left_arm_link6/left_arm_link4': 0.02924474651491196, 'left_arm_link6/right_arm_link1': 0.5537490228575515, 'left_arm_link6/right_arm_link2': 0.5609237550699717, 'left_arm_link6/right_arm_link3': 0.5757361965900436, 'left_arm_link6/right_arm_link4': 0.5622558671805359, 'left_arm_link6/right_arm_link5': 0.5649618940760629, 'left_arm_link6/right_arm_link6': 0.5755069659054863, 'left_arm_link6/right_arm_gripper_base_link': 0.5425143024666971, 'left_arm_link6/right_arm_gripper_left_link': 0.5481760686946123, 'left_arm_link6/right_arm_gripper_right_link': 0.5975461833874057, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5763684867499523, 'left_arm_gripper_base_link/lift_link': 0.3063589314501556, 'left_arm_gripper_base_link/head_yaw_link': 0.5231385881588841, 'left_arm_gripper_base_link/head_pitch_link': 0.5453905884926326, 'left_arm_gripper_base_link/left_arm_link1': 0.3152025286027247, 'left_arm_gripper_base_link/left_arm_link2': 0.3060223958544946, 'left_arm_gripper_base_link/left_arm_link3': 0.09361962044336918, 'left_arm_gripper_base_link/left_arm_link4': 0.020487395057411636, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774775619, 'left_arm_gripper_base_link/right_arm_link1': 0.5431875476431453, 'left_arm_gripper_base_link/right_arm_link2': 0.5505186568322812, 'left_arm_gripper_base_link/right_arm_link3': 0.5678551207854378, 'left_arm_gripper_base_link/right_arm_link4': 0.5538378938716694, 'left_arm_gripper_base_link/right_arm_link5': 0.5563473820825926, 'left_arm_gripper_base_link/right_arm_link6': 0.5666821272630882, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5324697034354998, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5385864363153111, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.587145382796294, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5676635233229914, 'left_arm_gripper_left_link/lift_link': 0.35784121490861315, 'left_arm_gripper_left_link/head_yaw_link': 0.5895505182590244, 'left_arm_gripper_left_link/head_pitch_link': 0.6112135691568348, 'left_arm_gripper_left_link/left_arm_link1': 0.3673744745409464, 'left_arm_gripper_left_link/left_arm_link2': 0.3574659795405933, 'left_arm_gripper_left_link/left_arm_link3': 0.14472795037306577, 'left_arm_gripper_left_link/left_arm_link4': 0.08363799159668062, 'left_arm_gripper_left_link/left_arm_link5': 0.05500050789611186, 'left_arm_gripper_left_link/right_arm_link1': 0.6069193459328025, 'left_arm_gripper_left_link/right_arm_link2': 0.6148588895662412, 'left_arm_gripper_left_link/right_arm_link3': 0.6335938043970997, 'left_arm_gripper_left_link/right_arm_link4': 0.6189984870860422, 'left_arm_gripper_left_link/right_arm_link5': 0.6178144324848646, 'left_arm_gripper_left_link/right_arm_link6': 0.627947535989036, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.5906822338666884, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.5968512404148186, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6409172747844603, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.6242446113950322, 'left_arm_gripper_right_link/lift_link': 0.36113587394829366, 'left_arm_gripper_right_link/head_yaw_link': 0.5714363800538064, 'left_arm_gripper_right_link/head_pitch_link': 0.5953874491607087, 'left_arm_gripper_right_link/left_arm_link1': 0.37233517901283775, 'left_arm_gripper_right_link/left_arm_link2': 0.3618217315799703, 'left_arm_gripper_right_link/left_arm_link3': 0.14927397512464538, 'left_arm_gripper_right_link/left_arm_link4': 0.0831778276358603, 'left_arm_gripper_right_link/left_arm_link5': 0.055030767902560174, 'left_arm_gripper_right_link/right_arm_link1': 0.5719437012866284, 'left_arm_gripper_right_link/right_arm_link2': 0.580277522936909, 'left_arm_gripper_right_link/right_arm_link3': 0.5996086773717031, 'left_arm_gripper_right_link/right_arm_link4': 0.5845676626803065, 'left_arm_gripper_right_link/right_arm_link5': 0.581198219201406, 'left_arm_gripper_right_link/right_arm_link6': 0.5912027234393179, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5528893569729942, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5591174645908006, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.6016943302067974, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5860689550954294, 'left_arm_gripper_camera_base_link/lift_link': 0.39148085507734015, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.5971866575709328, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.6182608778204061, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.39894858745554324, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.3810827198793225, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.16513919124209128, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.08405475923659445, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182268678388594, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.6098248781845566, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.618146095589513, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.6363783535957324, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.6213137709511086, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.6146724078638676, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.6246756768984572, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.5846544739446966, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.5908377313031586, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6279241418819806, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.6155753629946481, 'table': 0.035679874671822764, 'bottle_depth': 0.005728809543387934}, 'fk_chain': [{'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'chassis_base_joint'}, {'local': [[1.0, 0.0, 0.0, -0.0385], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.78], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'lift_joint'}, {'local': [[1.0, 0.0, 0.0, 0.2305], [0.0, 1.0, 0.0, 0.266], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_frame_joint'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_connector'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0613], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint1'}, {'local': [[1.0, 0.0, 0.0, 0.025], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0542], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint2'}, {'local': [[1.0, 0.0, 0.0, -0.26], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint3'}, {'local': [[1.0, 0.0, 0.0, 0.2315], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.075], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint4'}, {'local': [[1.0, 0.0, 0.0, 0.0825], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.085], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint5'}, {'local': [[1.0, 0.0, 0.0, 0.0395], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, -0.0945], [0.0, 0.0, 0.0, 1.0]], 'axis': [1.0, 0.0, 0.0], 'joint': 'left_arm_joint6'}, {'local': [[1.0, 1.734723475976807e-18, -5.412879346133881e-17, -5.551115123125783e-17], [0.0, 1.0, 3.469446951953614e-18, -1.734723475976807e-17], [-1.768604793866979e-17, -3.469446951953614e-18, 1.0, 2.220446049250313e-16], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_gripper_connector'}], 'tip_offset': [0.217, 0.0, -0.01], 'measured_start_tcp': [0.7630563226336132, 0.2364364952306489, 0.7968722669645185]}
  from x2robot.sdk import GripperPosition, JointPositions

  def protect():
      guard()
      bus()
      assert r.system.get_static_info(timeout=2).device_sn=='CONFIGURE_DEVICE_SERIAL'
      assert not subprocess.check_output(['ss','-Hltn','sport = :8770']).strip()
      peers=subprocess.check_output(['ss','-Htnp','state','established','dport = :50051'],text=True)
      assert peers.strip() and all('pid='+str(os.getpid())+',' in line for line in peers.splitlines()),'unexpected client'

  def capture(label):
      guard()
      for n,fn in [('head',r.head_camera.get_rgb_image),('depth',r.head_camera.get_depth_image),('left',r.left_arm_camera.get_raw_image),('right',r.right_arm_camera.get_raw_image)]:
          m=fn(timeout=2)
          stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
          assert 0<=time.time()-stamp<.5,'stale '+n
          (root/(label+'-'+n+('.bin' if n=='depth' else '.jpg'))).write_bytes(bytes(m.data))

  protect()
  assert max(abs(obs()['joints'][n]-v) for n,v in expected.items())<.012,'reference changed'
  capture('premotion')
  enable_session(r,protect)
  start=obs()['joints']
  log('verified_start',joints=start)
  assert max(abs(start[n]-v) for n,v in expected.items())<.012,'pose changed at activation'
  names=['left_arm_joint'+str(i) for i in range(1,7)]
  if plan.get('op')=='open':
      log('begin',stage='open_left_at_approach',readback=obs())
      reply=r.left_gripper.set_position(GripperPosition(position=plan['grip_target']),timeout=3)
      log('open_reply',reply=str(reply))
      assert reply.is_success,'open command refused'
      samples=[]
      for i in range(20):
          time.sleep(.12)
          guard()
          actual=obs()['joints']
          assert max(abs(actual[n]-v) for n,v in start.items() if n!='left_arm_gripper')<.012,'held axis moved'
          samples.append(actual['left_arm_gripper'])
          if len(samples)>=3 and min(samples[-3:])>.68 and max(samples[-3:])-min(samples[-3:])<.003:
              break
      capture('postmotion')
      log('open_readback',samples=samples,readback=obs())
      assert len(samples)>=3 and .68<samples[-1]<.82 and max(samples[-3:])-min(samples[-3:])<.003,'open did not settle'
      protect()
      log('open_accepted',readback=obs())
  elif plan.get('op')=='close':
      assert .68<start['left_arm_gripper']<.82,'left gripper is not open at the reviewed grasp'
      log('begin',stage='close_left_on_bottle',readback=obs())
      reply=r.left_gripper.set_position(GripperPosition(position=plan['grip_target']),timeout=3)
      log('close_reply',reply=str(reply))
      assert reply.is_success,'close command refused'
      samples=[]
      for i in range(14):
          time.sleep(.12)
          guard()
          actual=obs()['joints']
          assert max(abs(actual[n]-v) for n,v in start.items() if n!='left_arm_gripper')<.012,'held axis moved'
          samples.append(actual['left_arm_gripper'])
          if len(samples)>=3 and max(samples[-3:])-min(samples[-3:])<.005:
              break
      capture('postmotion')
      log('close_readback',samples=samples,readback=obs())
      assert len(samples)>=3 and .18<samples[-1]<.76 and max(samples[-3:])-min(samples[-3:])<.005,'close did not settle'
      protect()
      log('close_observed',readback=obs())
  else:
      def execute_motion():
          # Bounded single-stage path, checked locally before this session.
          goal=plan['target_q']
          stage_name=plan.get('stage','left_approach_high')
          level='fk_chain' in plan
          if level:
              import numpy as np
              def tcp(joints):
                  matrix=np.eye(4)
                  for item in plan['fk_chain']:
                      matrix=matrix@np.array(item['local'])
                      if item['axis'] is not None:
                          x,y,z=item['axis']
                          cross=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
                          angle=joints[item['joint']]
                          rotation=np.eye(3)+math.sin(angle)*cross+(1-math.cos(angle))*(cross@cross)
                          matrix[:3,:3]=matrix[:3,:3]@rotation
                  return (matrix[:3,3]+matrix[:3,:3]@np.array(plan['tip_offset'])).tolist()
              import math
              start_tip=tcp(start)
              assert abs(start_tip[2]-plan['measured_start_tcp'][2])<.005,'left tip height changed after review'
          if 'nodes' in plan:
              nodes=plan['nodes']
          else:
              nodes=[[start[n] for n in names],goal]
          log('begin',stage=stage_name,start=start,target=goal,nodes=len(nodes))
          for segment,(a,b) in enumerate(zip(nodes,nodes[1:])):
              delta=[x-y for x,y in zip(b,a)]
              steps=max(8,int(max(map(abs,delta))/.0015)+1)
              for i in range(1,steps+1):
                  tick=time.monotonic()
                  guard()
                  x=i/steps
                  u=x**3*(10-15*x+6*x*x)
                  row=[v+u*d for v,d in zip(a,delta)]
                  reply=r.left_arm.set_joint_positions(JointPositions(positions=row),timeout=.6)
                  assert reply.is_success,'joint command refused'
                  if i%4==0 or i==steps:
                      state=obs()
                      actual=state['joints']
                      error=max(abs(actual[n]-v) for n,v in zip(names,row))
                      extra={'tcp_m':tcp(actual)} if level else {}
                      log('move_feedback',segment=segment,seq=i,error=error,readback=state,**extra)
                      assert error<.05,'following error'
                      if level:assert extra['tcp_m'][2]>=start_tip[2]-.008,'left tip fell below checked level'
                      assert max(abs(actual[n]-v) for n,v in start.items() if n not in names)<.012,'held axis moved'
                  time.sleep(max(0,.025-(time.monotonic()-tick)))
          for _ in range(5):
              guard()
              time.sleep(.1)
          protect()
          state=obs()
          err=max(abs(state['joints'][n]-v) for n,v in zip(names,goal))
          extra={'start_tcp_m':start_tip,'actual_tcp_m':tcp(state['joints'])} if level else {}
          log('endpoint',error_rad=err,readback=state,**extra)
          capture('postmotion')
          assert err<.025,'stage endpoint did not settle'
          log('left_stage_accepted',stage=stage_name,readback=state)
      try:
          execute_motion()
      except Exception:
          try:
              capture('stopped')
              log('stopped_readback',readback=obs())
          except Exception as observation_error:
              log('stopped_observation_error',detail=str(observation_error))
          raise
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
