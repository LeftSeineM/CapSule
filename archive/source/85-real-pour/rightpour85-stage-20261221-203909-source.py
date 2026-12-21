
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
 take='rightpour85-stage-20261221-203909'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.7753486633300781, 'left_arm_joint1': -0.09299564361572266, 'left_arm_joint2': 2.0871429443359375, 'left_arm_joint3': -1.0126047134399414, 'left_arm_joint4': -0.6147480010986328, 'left_arm_joint5': 0.08564090728759766, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.4199998474121094, 'right_arm_gripper': 0.00896453857421875, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.039691925048828125, 'right_arm_joint3': -0.022049903869628906, 'right_arm_joint4': 0.12760353088378906, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}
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
  plan={'op': 'close', 'target_q': [-0.09299564361572266, 2.0871429443359375, -1.0126047134399414, -0.6147480010986328, 0.08564090728759766, -0.01735687255859375], 'start': {'left_arm_gripper': 0.7753486633300781, 'left_arm_joint1': -0.09299564361572266, 'left_arm_joint2': 2.0871429443359375, 'left_arm_joint3': -1.0126047134399414, 'left_arm_joint4': -0.6147480010986328, 'left_arm_joint5': 0.08564090728759766, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.4199998474121094, 'right_arm_gripper': 0.00896453857421875, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.039691925048828125, 'right_arm_joint3': -0.022049903869628906, 'right_arm_joint4': 0.12760353088378906, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}, 'source': 'rightpour85-stage-20261221-203826', 'distances_m': {'left_arm_link1/head_yaw_link': 0.3054833681752245, 'left_arm_link1/head_pitch_link': 0.3303805383153028, 'left_arm_link1/right_arm_link1': 0.43226623779319184, 'left_arm_link1/right_arm_link2': 0.4013807009808785, 'left_arm_link1/right_arm_link3': 0.3938605036054538, 'left_arm_link1/right_arm_link4': 0.44011374559078337, 'left_arm_link1/right_arm_link5': 0.48423885849837967, 'left_arm_link1/right_arm_link6': 0.518628034694734, 'left_arm_link1/right_arm_gripper_base_link': 0.5087605337303137, 'left_arm_link1/right_arm_gripper_left_link': 0.5306517801123135, 'left_arm_link1/right_arm_gripper_right_link': 0.5730522385235183, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5671277679193611, 'left_arm_link2/lift_link': 0.019287934103548926, 'left_arm_link2/head_yaw_link': 0.25328138171890924, 'left_arm_link2/head_pitch_link': 0.2479567163215492, 'left_arm_link2/right_arm_link1': 0.43998131905881116, 'left_arm_link2/right_arm_link2': 0.4148856421617501, 'left_arm_link2/right_arm_link3': 0.4073078471418735, 'left_arm_link2/right_arm_link4': 0.444783996543267, 'left_arm_link2/right_arm_link5': 0.4847222527827372, 'left_arm_link2/right_arm_link6': 0.5165555740233434, 'left_arm_link2/right_arm_gripper_base_link': 0.5086253519206735, 'left_arm_link2/right_arm_gripper_left_link': 0.5250015156010251, 'left_arm_link2/right_arm_gripper_right_link': 0.5702625196169508, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5553165433795186, 'left_arm_link3/lift_link': 0.2060618996035839, 'left_arm_link3/head_yaw_link': 0.24994741433986079, 'left_arm_link3/head_pitch_link': 0.2476123651223301, 'left_arm_link3/left_arm_link1': 0.19546042927873028, 'left_arm_link3/right_arm_link1': 0.4830737743327142, 'left_arm_link3/right_arm_link2': 0.48682981753162313, 'left_arm_link3/right_arm_link3': 0.4657701278424207, 'left_arm_link3/right_arm_link4': 0.45926934971071326, 'left_arm_link3/right_arm_link5': 0.48755788320552024, 'left_arm_link3/right_arm_link6': 0.5214105012509456, 'left_arm_link3/right_arm_gripper_base_link': 0.5056171214093972, 'left_arm_link3/right_arm_gripper_left_link': 0.5141405037692719, 'left_arm_link3/right_arm_gripper_right_link': 0.5664120917928448, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5430588323880746, 'left_arm_link4/lift_link': 0.26812290987096327, 'left_arm_link4/head_yaw_link': 0.4268207259842085, 'left_arm_link4/head_pitch_link': 0.44641215464564593, 'left_arm_link4/left_arm_link1': 0.2550913757093988, 'left_arm_link4/left_arm_link2': 0.1793957569523496, 'left_arm_link4/right_arm_link1': 0.503516793515737, 'left_arm_link4/right_arm_link2': 0.5098187794013571, 'left_arm_link4/right_arm_link3': 0.5164105319445186, 'left_arm_link4/right_arm_link4': 0.5054164988892359, 'left_arm_link4/right_arm_link5': 0.515370683807182, 'left_arm_link4/right_arm_link6': 0.5280748380009364, 'left_arm_link4/right_arm_gripper_base_link': 0.505514827082472, 'left_arm_link4/right_arm_gripper_left_link': 0.5108145559356583, 'left_arm_link4/right_arm_gripper_right_link': 0.5634497804959349, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5404804672887881, 'left_arm_link5/lift_link': 0.31244428592013784, 'left_arm_link5/head_yaw_link': 0.5017981721092403, 'left_arm_link5/head_pitch_link': 0.5193970563752903, 'left_arm_link5/left_arm_link1': 0.31882529219995476, 'left_arm_link5/left_arm_link2': 0.24206322847531617, 'left_arm_link5/left_arm_link3': 0.020829230109850216, 'left_arm_link5/right_arm_link1': 0.5421813963120382, 'left_arm_link5/right_arm_link2': 0.549792097672433, 'left_arm_link5/right_arm_link3': 0.5619455346552258, 'left_arm_link5/right_arm_link4': 0.5486859446225881, 'left_arm_link5/right_arm_link5': 0.5493944999204023, 'left_arm_link5/right_arm_link6': 0.5601500904850578, 'left_arm_link5/right_arm_gripper_base_link': 0.5282540009056682, 'left_arm_link5/right_arm_gripper_left_link': 0.5335324916950067, 'left_arm_link5/right_arm_gripper_right_link': 0.5837420089660417, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5606811193265501, 'left_arm_link6/lift_link': 0.3623993864658061, 'left_arm_link6/head_yaw_link': 0.5671812036039161, 'left_arm_link6/head_pitch_link': 0.5890245826639171, 'left_arm_link6/left_arm_link1': 0.3721657561241491, 'left_arm_link6/left_arm_link2': 0.3197411507421663, 'left_arm_link6/left_arm_link3': 0.09017659206629285, 'left_arm_link6/left_arm_link4': 0.02924901500653541, 'left_arm_link6/right_arm_link1': 0.5812100264453501, 'left_arm_link6/right_arm_link2': 0.589498811361248, 'left_arm_link6/right_arm_link3': 0.6058541945205638, 'left_arm_link6/right_arm_link4': 0.5913354329169959, 'left_arm_link6/right_arm_link5': 0.5873526875108737, 'left_arm_link6/right_arm_link6': 0.5976199770453934, 'left_arm_link6/right_arm_gripper_base_link': 0.5604243985316035, 'left_arm_link6/right_arm_gripper_left_link': 0.5662627466748528, 'left_arm_link6/right_arm_gripper_right_link': 0.6113182536999551, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5922932586167465, 'left_arm_gripper_base_link/lift_link': 0.3597766105968122, 'left_arm_gripper_base_link/head_yaw_link': 0.568112717919743, 'left_arm_gripper_base_link/head_pitch_link': 0.5903253225258155, 'left_arm_gripper_base_link/left_arm_link1': 0.3699231863722533, 'left_arm_gripper_base_link/left_arm_link2': 0.32245373875713496, 'left_arm_gripper_base_link/left_arm_link3': 0.09396651046915677, 'left_arm_gripper_base_link/left_arm_link4': 0.020486822481197927, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774778323, 'left_arm_gripper_base_link/right_arm_link1': 0.5709173774995848, 'left_arm_gripper_base_link/right_arm_link2': 0.5793526820643508, 'left_arm_gripper_base_link/right_arm_link3': 0.5979867565218869, 'left_arm_gripper_base_link/right_arm_link4': 0.5829729220443335, 'left_arm_gripper_base_link/right_arm_link5': 0.5787059585021299, 'left_arm_gripper_base_link/right_arm_link6': 0.5887380616104785, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5505270528590717, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5566247727739526, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.6001297322776785, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5835506781885909, 'left_arm_gripper_left_link/lift_link': 0.41127668634425435, 'left_arm_gripper_left_link/head_yaw_link': 0.633040915303583, 'left_arm_gripper_left_link/head_pitch_link': 0.6545909736539134, 'left_arm_gripper_left_link/left_arm_link1': 0.4220312223462329, 'left_arm_gripper_left_link/left_arm_link2': 0.3769030731890985, 'left_arm_gripper_left_link/left_arm_link3': 0.1451074651032639, 'left_arm_gripper_left_link/left_arm_link4': 0.08363591000868545, 'left_arm_gripper_left_link/left_arm_link5': 0.05500002483207538, 'left_arm_gripper_left_link/right_arm_link1': 0.6363001140821033, 'left_arm_gripper_left_link/right_arm_link2': 0.6444382084571812, 'left_arm_gripper_left_link/right_arm_link3': 0.6650490692188235, 'left_arm_gripper_left_link/right_arm_link4': 0.6496270978320229, 'left_arm_gripper_left_link/right_arm_link5': 0.6424479713673745, 'left_arm_gripper_left_link/right_arm_link6': 0.6522321358555622, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.610777258910757, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.6172338173587485, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6532147726365124, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.6425443223160331, 'left_arm_gripper_right_link/lift_link': 0.41459297350501306, 'left_arm_gripper_right_link/head_yaw_link': 0.6165329403860446, 'left_arm_gripper_right_link/head_pitch_link': 0.640141061393948, 'left_arm_gripper_right_link/left_arm_link1': 0.4268776808756408, 'left_arm_gripper_right_link/left_arm_link2': 0.3809897596913503, 'left_arm_gripper_right_link/left_arm_link3': 0.14924922802549218, 'left_arm_gripper_right_link/left_arm_link4': 0.0831948921032154, 'left_arm_gripper_right_link/left_arm_link5': 0.05500008841244941, 'left_arm_gripper_right_link/right_arm_link1': 0.6012356751905246, 'left_arm_gripper_right_link/right_arm_link2': 0.6088443699529945, 'left_arm_gripper_right_link/right_arm_link3': 0.6311977888965099, 'left_arm_gripper_right_link/right_arm_link4': 0.6152370474650295, 'left_arm_gripper_right_link/right_arm_link5': 0.6052828219673418, 'left_arm_gripper_right_link/right_arm_link6': 0.6148856756857562, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5716134268277704, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5782839428705013, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.611606004945384, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.6028914732049657, 'left_arm_gripper_camera_base_link/lift_link': 0.44496545778027646, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.643218525814605, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.6642232612705447, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.45400048447922114, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.3925737110534454, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.16539058129959702, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.0840838150800199, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182268678388583, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.6421811851149365, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.6494875800116596, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.6708113739726446, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.654949265947891, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.642546931249687, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.6521841335211608, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.6072941722806188, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.6121812465926165, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6412027608548303, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.6365528942755667, 'table': 0.02433796230670726, 'bottle_depth': 0.02727836428253324}, 'grip_target': 0.5}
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
