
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
 take='rightpour85-stage-20261221-203326'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.09031105041503906, 'left_arm_joint2': 1.9191741943359375, 'left_arm_joint3': -0.7453126907348633, 'left_arm_joint4': -0.7272834777832031, 'left_arm_joint5': 0.08678531646728516, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4005546569824219, 'right_arm_joint2': 0.032021522521972656, 'right_arm_joint3': -0.02089977264404297, 'right_arm_joint4': 0.12569618225097656, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}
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
  plan={'op': 'move', 'stage': 'left_last_insert', 'nodes': [[-0.09031105041503906, 1.9191741943359375, -0.7453126907348633, -0.7272834777832031, 0.08678531646728516, -0.01735687255859375], [-0.09260281962197227, 1.9241848848915943, -0.7531795587518585, -0.7243401475202389, 0.08885228952077831, -0.018350564891781607], [-0.09487146368817251, 1.9291955551287392, -0.7610758511589225, -0.7213662046816921, 0.09089831976124096, -0.01933459082089927], [-0.09711730787087491, 1.934206528400768, -0.7690017168463986, -0.7183618711680688, 0.09292370114438459, -0.02030908883377995], [-0.09934067184251263, 1.9392181268231912, -0.7769573131564802, -0.7153273577055523, 0.09492872263063697, -0.02127419482174001], [-0.10154186979694634, 1.9442306714291546, -0.7849428059449526, -0.7122628639876236, 0.09691366827770943, -0.022230042139266944], [-0.10372121055372155, 1.949244482325472, -0.7929583696497581, -0.7091685788087033, 0.098878817331563, -0.0231767616620963]], 'target_q': [-0.10372121055372155, 1.949244482325472, -0.7929583696497581, -0.7091685788087033, 0.098878817331563, -0.0231767616620963], 'goal': [0.7705695759811889, 0.231, 0.7917911473871799], 'start': {'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.09031105041503906, 'left_arm_joint2': 1.9191741943359375, 'left_arm_joint3': -0.7453126907348633, 'left_arm_joint4': -0.7272834777832031, 'left_arm_joint5': 0.08678531646728516, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4005546569824219, 'right_arm_joint2': 0.032021522521972656, 'right_arm_joint3': -0.02089977264404297, 'right_arm_joint4': 0.12569618225097656, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}, 'source': 'rightpour85-stage-20261221-203234', 'distances_m': {'left_arm_link1/head_yaw_link': 0.30526706883855953, 'left_arm_link1/head_pitch_link': 0.3301847971176948, 'left_arm_link1/right_arm_link1': 0.4319323598409106, 'left_arm_link1/right_arm_link2': 0.40106776649921, 'left_arm_link1/right_arm_link3': 0.393567224530657, 'left_arm_link1/right_arm_link4': 0.43957289463553156, 'left_arm_link1/right_arm_link5': 0.48365907106956446, 'left_arm_link1/right_arm_link6': 0.5181483947015535, 'left_arm_link1/right_arm_gripper_base_link': 0.5083550830013525, 'left_arm_link1/right_arm_gripper_left_link': 0.5303306977945944, 'left_arm_link1/right_arm_gripper_right_link': 0.5726872946233684, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5667185571919873, 'left_arm_link2/lift_link': 0.019320356388178455, 'left_arm_link2/head_yaw_link': 0.230663854962502, 'left_arm_link2/head_pitch_link': 0.21837134500175487, 'left_arm_link2/right_arm_link1': 0.43961744024517324, 'left_arm_link2/right_arm_link2': 0.41474233951271694, 'left_arm_link2/right_arm_link3': 0.40719950855630943, 'left_arm_link2/right_arm_link4': 0.444157236995291, 'left_arm_link2/right_arm_link5': 0.4845043240384196, 'left_arm_link2/right_arm_link6': 0.5179161730799896, 'left_arm_link2/right_arm_gripper_base_link': 0.5103115078735647, 'left_arm_link2/right_arm_gripper_left_link': 0.5286312687167233, 'left_arm_link2/right_arm_gripper_right_link': 0.5728705876304578, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5593298271202087, 'left_arm_link3/lift_link': 0.187211918692666, 'left_arm_link3/head_yaw_link': 0.22718092691836475, 'left_arm_link3/head_pitch_link': 0.21695076535470245, 'left_arm_link3/left_arm_link1': 0.1941377231070748, 'left_arm_link3/right_arm_link1': 0.4842154515155609, 'left_arm_link3/right_arm_link2': 0.48240372569440654, 'left_arm_link3/right_arm_link3': 0.4591074153427285, 'left_arm_link3/right_arm_link4': 0.4567636832344041, 'left_arm_link3/right_arm_link5': 0.4866121481566768, 'left_arm_link3/right_arm_link6': 0.5176541568517883, 'left_arm_link3/right_arm_gripper_base_link': 0.5015294162205857, 'left_arm_link3/right_arm_gripper_left_link': 0.5074977099423544, 'left_arm_link3/right_arm_gripper_right_link': 0.5587580009333669, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.537707388043467, 'left_arm_link4/lift_link': 0.21852887677768537, 'left_arm_link4/head_yaw_link': 0.3862069257612493, 'left_arm_link4/head_pitch_link': 0.4058446409023271, 'left_arm_link4/left_arm_link1': 0.19958855348704166, 'left_arm_link4/left_arm_link2': 0.16115350546278712, 'left_arm_link4/right_arm_link1': 0.4840325374957645, 'left_arm_link4/right_arm_link2': 0.4895699572405278, 'left_arm_link4/right_arm_link3': 0.49433296502104507, 'left_arm_link4/right_arm_link4': 0.4854017306070463, 'left_arm_link4/right_arm_link5': 0.4993035060733845, 'left_arm_link4/right_arm_link6': 0.5149141298488599, 'left_arm_link4/right_arm_gripper_base_link': 0.4975507529839424, 'left_arm_link4/right_arm_gripper_left_link': 0.5030779634079255, 'left_arm_link4/right_arm_gripper_right_link': 0.5547062925763023, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5348920493484437, 'left_arm_link5/lift_link': 0.25806638545129446, 'left_arm_link5/head_yaw_link': 0.45748862664992795, 'left_arm_link5/head_pitch_link': 0.4752340573717126, 'left_arm_link5/left_arm_link1': 0.2627532379225239, 'left_arm_link5/left_arm_link2': 0.23427702018893112, 'left_arm_link5/left_arm_link3': 0.020844403354891138, 'left_arm_link5/right_arm_link1': 0.5169268864687405, 'left_arm_link5/right_arm_link2': 0.523318355329458, 'left_arm_link5/right_arm_link3': 0.5339993958766696, 'left_arm_link5/right_arm_link4': 0.521912937054865, 'left_arm_link5/right_arm_link5': 0.529089910079594, 'left_arm_link5/right_arm_link6': 0.5401271324622414, 'left_arm_link5/right_arm_gripper_base_link': 0.5128754406203488, 'left_arm_link5/right_arm_gripper_left_link': 0.5181535562445041, 'left_arm_link5/right_arm_gripper_right_link': 0.5713071546593246, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5475835441407793, 'left_arm_link6/lift_link': 0.30731724491892126, 'left_arm_link6/head_yaw_link': 0.5233137367973536, 'left_arm_link6/head_pitch_link': 0.5454036127109949, 'left_arm_link6/left_arm_link1': 0.3161566870039431, 'left_arm_link6/left_arm_link2': 0.303275453626418, 'left_arm_link6/left_arm_link3': 0.0898719223069676, 'left_arm_link6/left_arm_link4': 0.029244264600463546, 'left_arm_link6/right_arm_link1': 0.5532168856442, 'left_arm_link6/right_arm_link2': 0.5603743188525306, 'left_arm_link6/right_arm_link3': 0.5754289146034351, 'left_arm_link6/right_arm_link4': 0.5619229008984055, 'left_arm_link6/right_arm_link5': 0.564557890608785, 'left_arm_link6/right_arm_link6': 0.5750889467258684, 'left_arm_link6/right_arm_gripper_base_link': 0.5420752535058582, 'left_arm_link6/right_arm_gripper_left_link': 0.5477856038305899, 'left_arm_link6/right_arm_gripper_right_link': 0.5971538374717279, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5761221099972862, 'left_arm_gripper_base_link/lift_link': 0.30463063772588195, 'left_arm_gripper_base_link/head_yaw_link': 0.5236111430897006, 'left_arm_gripper_base_link/head_pitch_link': 0.5460414131751715, 'left_arm_gripper_base_link/left_arm_link1': 0.313938841501189, 'left_arm_gripper_base_link/left_arm_link2': 0.3047566035639179, 'left_arm_gripper_base_link/left_arm_link3': 0.09360154917325639, 'left_arm_gripper_base_link/left_arm_link4': 0.020487090149452145, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774775272, 'left_arm_gripper_base_link/right_arm_link1': 0.5425836251686617, 'left_arm_gripper_base_link/right_arm_link2': 0.5498985559944559, 'left_arm_gripper_base_link/right_arm_link3': 0.5674717554819632, 'left_arm_gripper_base_link/right_arm_link4': 0.5534378565693623, 'left_arm_gripper_base_link/right_arm_link5': 0.5559125803898549, 'left_arm_gripper_base_link/right_arm_link6': 0.5662278402090075, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5320232632831114, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5381903460241441, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5867656796231931, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5674203371719984, 'left_arm_gripper_left_link/lift_link': 0.35603450053113067, 'left_arm_gripper_left_link/head_yaw_link': 0.5899372657439154, 'left_arm_gripper_left_link/head_pitch_link': 0.6117691186913373, 'left_arm_gripper_left_link/left_arm_link1': 0.36609802210825876, 'left_arm_gripper_left_link/left_arm_link2': 0.35678490248523564, 'left_arm_gripper_left_link/left_arm_link3': 0.14470708109331942, 'left_arm_gripper_left_link/left_arm_link4': 0.08363799159668041, 'left_arm_gripper_left_link/left_arm_link5': 0.05500050789611187, 'left_arm_gripper_left_link/right_arm_link1': 0.6062437161680102, 'left_arm_gripper_left_link/right_arm_link2': 0.6141692183961813, 'left_arm_gripper_left_link/right_arm_link3': 0.6331916547241659, 'left_arm_gripper_left_link/right_arm_link4': 0.6185712888118268, 'left_arm_gripper_left_link/right_arm_link5': 0.6175739822536379, 'left_arm_gripper_left_link/right_arm_link6': 0.6276898976626379, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.5901939593876544, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.5964220692948857, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6406083420836063, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.6239939327773699, 'left_arm_gripper_right_link/lift_link': 0.35931625095813025, 'left_arm_gripper_right_link/head_yaw_link': 0.5718467353558029, 'left_arm_gripper_right_link/head_pitch_link': 0.5959726210277692, 'left_arm_gripper_right_link/left_arm_link1': 0.37103102074549293, 'left_arm_gripper_right_link/left_arm_link2': 0.36114591378283484, 'left_arm_gripper_right_link/left_arm_link3': 0.1492826771957637, 'left_arm_gripper_right_link/left_arm_link4': 0.08317324002612413, 'left_arm_gripper_right_link/left_arm_link5': 0.055030767902560035, 'left_arm_gripper_right_link/right_arm_link1': 0.5712396234640618, 'left_arm_gripper_right_link/right_arm_link2': 0.5795601249784935, 'left_arm_gripper_right_link/right_arm_link3': 0.5991925281312515, 'left_arm_gripper_right_link/right_arm_link4': 0.5841232151570748, 'left_arm_gripper_right_link/right_arm_link5': 0.5809466017834319, 'left_arm_gripper_right_link/right_arm_link6': 0.5909334891103728, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5524310165074219, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5586789182714031, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.6013820576332923, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5858166967777322, 'left_arm_gripper_camera_base_link/lift_link': 0.3897670276923027, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.5977893643990613, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.619061563366095, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.3977985099108469, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.3807545073219572, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.16511350733368685, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.08405374726749333, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182268678388584, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.6091444101194173, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.6174691574266822, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.6360171925149325, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.6209104328053014, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.6144357177699628, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.6244158881087577, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.5843073063003194, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.5905756255071622, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6275653548105674, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.6153099556836734, 'table': 0.03061181067152252, 'bottle_depth': 0.005768928403245104}, 'fk_chain': [{'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'chassis_base_joint'}, {'local': [[1.0, 0.0, 0.0, -0.0385], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.7800001525878906], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'lift_joint'}, {'local': [[1.0, 0.0, 0.0, 0.2305], [0.0, 1.0, 0.0, 0.266], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_frame_joint'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_connector'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0613], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint1'}, {'local': [[1.0, 0.0, 0.0, 0.025], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0542], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint2'}, {'local': [[1.0, 0.0, 0.0, -0.26], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint3'}, {'local': [[1.0, 0.0, 0.0, 0.2315], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.075], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint4'}, {'local': [[1.0, 0.0, 0.0, 0.0825], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.085], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint5'}, {'local': [[1.0, 0.0, 0.0, 0.0395], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, -0.0945], [0.0, 0.0, 0.0, 1.0]], 'axis': [1.0, 0.0, 0.0], 'joint': 'left_arm_joint6'}, {'local': [[1.0, 0.0, -2.0816681711721685e-17, 1.1102230246251565e-16], [0.0, 1.0, 3.469446951953614e-18, 6.938893903907228e-18], [-1.7740258047294066e-17, 3.469446951953614e-18, 1.0, -2.220446049250313e-16], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_gripper_connector'}], 'tip_offset': [0.217, 0.0, -0.01], 'measured_start_tcp': [0.7605695759811889, 0.2366616884979706, 0.7917911473871799]}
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
