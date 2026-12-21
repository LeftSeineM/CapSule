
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
 take='rightpour85-stage-20261221-204057'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.5006866455078125, 'left_arm_joint1': -0.09376239776611328, 'left_arm_joint2': 2.03652286529541, 'left_arm_joint3': -1.0310125350952148, 'left_arm_joint4': -0.52777099609375, 'left_arm_joint5': 0.08564090728759766, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000000000000004, 'right_arm_gripper': 0.00896453857421875, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.04160881042480469, 'right_arm_joint3': -0.022049903869628906, 'right_arm_joint4': 0.12836647033691406, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': 0.00018310546875}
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
  plan={'op': 'snug', 'target_q': [-0.09376239776611328, 2.03652286529541, -1.0310125350952148, -0.52777099609375, 0.08564090728759766, -0.01735687255859375], 'start': {'left_arm_gripper': 0.5006866455078125, 'left_arm_joint1': -0.09376239776611328, 'left_arm_joint2': 2.03652286529541, 'left_arm_joint3': -1.0310125350952148, 'left_arm_joint4': -0.52777099609375, 'left_arm_joint5': 0.08564090728759766, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000000000000004, 'right_arm_gripper': 0.00896453857421875, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.04160881042480469, 'right_arm_joint3': -0.022049903869628906, 'right_arm_joint4': 0.12836647033691406, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': 0.00018310546875}, 'source': 'rightpour85-stage-20261221-203953', 'distances_m': {'left_arm_link1/head_yaw_link': 0.30547082356561417, 'left_arm_link1/head_pitch_link': 0.33036723889792396, 'left_arm_link1/right_arm_link1': 0.43224263102526467, 'left_arm_link1/right_arm_link2': 0.4014395783482548, 'left_arm_link1/right_arm_link3': 0.3939136029664923, 'left_arm_link1/right_arm_link4': 0.4401490031608312, 'left_arm_link1/right_arm_link5': 0.48424957082929143, 'left_arm_link1/right_arm_link6': 0.5186152960425541, 'left_arm_link1/right_arm_gripper_base_link': 0.5087273646081439, 'left_arm_link1/right_arm_gripper_left_link': 0.5306196430866423, 'left_arm_link1/right_arm_gripper_right_link': 0.5730187001272377, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5671220447064189, 'left_arm_link2/lift_link': 0.019283269710957, 'left_arm_link2/head_yaw_link': 0.2463363625323441, 'left_arm_link2/head_pitch_link': 0.23829094095239847, 'left_arm_link2/right_arm_link1': 0.43993350980803647, 'left_arm_link2/right_arm_link2': 0.4148451503518334, 'left_arm_link2/right_arm_link3': 0.4072913549719558, 'left_arm_link2/right_arm_link4': 0.44477705100678644, 'left_arm_link2/right_arm_link5': 0.4849418231439016, 'left_arm_link2/right_arm_link6': 0.5173798871046247, 'left_arm_link2/right_arm_gripper_base_link': 0.5095760375524727, 'left_arm_link2/right_arm_gripper_left_link': 0.5267271036160804, 'left_arm_link2/right_arm_gripper_right_link': 0.571579042875889, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5572681013569954, 'left_arm_link3/lift_link': 0.2002508565942192, 'left_arm_link3/head_yaw_link': 0.24291295451876949, 'left_arm_link3/head_pitch_link': 0.23787522630688215, 'left_arm_link3/left_arm_link1': 0.19538742780971516, 'left_arm_link3/right_arm_link1': 0.48380433955261, 'left_arm_link3/right_arm_link2': 0.48549297278060694, 'left_arm_link3/right_arm_link3': 0.4636600349800947, 'left_arm_link3/right_arm_link4': 0.4585876614265321, 'left_arm_link3/right_arm_link5': 0.4880878622395751, 'left_arm_link3/right_arm_link6': 0.5233524539988383, 'left_arm_link3/right_arm_gripper_base_link': 0.5077078379218166, 'left_arm_link3/right_arm_gripper_left_link': 0.5153157556951271, 'left_arm_link3/right_arm_gripper_right_link': 0.5674066764710408, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5436354968851661, 'left_arm_link4/lift_link': 0.2761905966925516, 'left_arm_link4/head_yaw_link': 0.4184366697380875, 'left_arm_link4/head_pitch_link': 0.43659256633749005, 'left_arm_link4/left_arm_link1': 0.25874353674498807, 'left_arm_link4/left_arm_link2': 0.17939168425171678, 'left_arm_link4/right_arm_link1': 0.5048160285570256, 'left_arm_link4/right_arm_link2': 0.5114064073630835, 'left_arm_link4/right_arm_link3': 0.5159810644013457, 'left_arm_link4/right_arm_link4': 0.5046762627916653, 'left_arm_link4/right_arm_link5': 0.5141756266174619, 'left_arm_link4/right_arm_link6': 0.528113933021028, 'left_arm_link4/right_arm_gripper_base_link': 0.5059042305156729, 'left_arm_link4/right_arm_gripper_left_link': 0.5113845078788838, 'left_arm_link4/right_arm_gripper_right_link': 0.5639379480887978, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5404212998420488, 'left_arm_link5/lift_link': 0.31500399248666183, 'left_arm_link5/head_yaw_link': 0.49435099524663173, 'left_arm_link5/head_pitch_link': 0.5114395677932412, 'left_arm_link5/left_arm_link1': 0.3177234823405652, 'left_arm_link5/left_arm_link2': 0.24566328922116057, 'left_arm_link5/left_arm_link3': 0.02082942470512817, 'left_arm_link5/right_arm_link1': 0.5422561720638439, 'left_arm_link5/right_arm_link2': 0.5499255631708351, 'left_arm_link5/right_arm_link3': 0.559970111735616, 'left_arm_link5/right_arm_link4': 0.5471141309625474, 'left_arm_link5/right_arm_link5': 0.547899857460141, 'left_arm_link5/right_arm_link6': 0.5587260859588037, 'left_arm_link5/right_arm_gripper_base_link': 0.5275779287167659, 'left_arm_link5/right_arm_gripper_left_link': 0.5328415285713529, 'left_arm_link5/right_arm_gripper_right_link': 0.5833187807829164, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5592896198662207, 'left_arm_link6/lift_link': 0.36317515254016974, 'left_arm_link6/head_yaw_link': 0.5582416681376977, 'left_arm_link6/head_pitch_link': 0.5792867861347363, 'left_arm_link6/left_arm_link1': 0.36987156534253457, 'left_arm_link6/left_arm_link2': 0.32195186995654235, 'left_arm_link6/left_arm_link3': 0.09015095977209012, 'left_arm_link6/left_arm_link4': 0.02924901500653561, 'left_arm_link6/right_arm_link1': 0.5800015979916922, 'left_arm_link6/right_arm_link2': 0.5882754940647396, 'left_arm_link6/right_arm_link3': 0.6026926180742203, 'left_arm_link6/right_arm_link4': 0.5885536613730116, 'left_arm_link6/right_arm_link5': 0.5847220642031188, 'left_arm_link6/right_arm_link6': 0.5951576580082947, 'left_arm_link6/right_arm_gripper_base_link': 0.5588047932268555, 'left_arm_link6/right_arm_gripper_left_link': 0.5644316095196595, 'left_arm_link6/right_arm_gripper_right_link': 0.6105515463821616, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5898456996370073, 'left_arm_gripper_base_link/lift_link': 0.3598070401762076, 'left_arm_gripper_base_link/head_yaw_link': 0.5591570987940511, 'left_arm_gripper_base_link/head_pitch_link': 0.5806575435370624, 'left_arm_gripper_base_link/left_arm_link1': 0.36683057041687295, 'left_arm_gripper_base_link/left_arm_link2': 0.3251442981732714, 'left_arm_gripper_base_link/left_arm_link3': 0.09397663170661383, 'left_arm_gripper_base_link/left_arm_link4': 0.020486822481198083, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774775827, 'left_arm_gripper_base_link/right_arm_link1': 0.5690281944390999, 'left_arm_gripper_base_link/right_arm_link2': 0.5773980665571236, 'left_arm_gripper_base_link/right_arm_link3': 0.5940667750848537, 'left_arm_gripper_base_link/right_arm_link4': 0.5794237961270265, 'left_arm_gripper_base_link/right_arm_link5': 0.5752414912132451, 'left_arm_gripper_base_link/right_arm_link6': 0.5854571277535597, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5480919315408151, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.553975796034101, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5979495330582567, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5803087228276919, 'left_arm_gripper_left_link/lift_link': 0.41053057191289677, 'left_arm_gripper_left_link/head_yaw_link': 0.6239147081282673, 'left_arm_gripper_left_link/head_pitch_link': 0.6446700715348938, 'left_arm_gripper_left_link/left_arm_link1': 0.4187135990981072, 'left_arm_gripper_left_link/left_arm_link2': 0.37829954538390154, 'left_arm_gripper_left_link/left_arm_link3': 0.14514331526782218, 'left_arm_gripper_left_link/left_arm_link4': 0.08363592118626624, 'left_arm_gripper_left_link/left_arm_link5': 0.054999994299220596, 'left_arm_gripper_left_link/right_arm_link1': 0.6342057998688657, 'left_arm_gripper_left_link/right_arm_link2': 0.6425050085309374, 'left_arm_gripper_left_link/right_arm_link3': 0.6609977964641365, 'left_arm_gripper_left_link/right_arm_link4': 0.6459399036448664, 'left_arm_gripper_left_link/right_arm_link5': 0.6391838857087727, 'left_arm_gripper_left_link/right_arm_link6': 0.649160921744113, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.6087293361343352, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.6149722304150896, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6527092535929436, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.6398832050032228, 'left_arm_gripper_right_link/lift_link': 0.4138068272768854, 'left_arm_gripper_right_link/head_yaw_link': 0.607141220094931, 'left_arm_gripper_right_link/head_pitch_link': 0.6299776515374729, 'left_arm_gripper_right_link/left_arm_link1': 0.4235094926759927, 'left_arm_gripper_right_link/left_arm_link2': 0.3824540042198537, 'left_arm_gripper_right_link/left_arm_link3': 0.1492899620780537, 'left_arm_gripper_right_link/left_arm_link4': 0.08321701747074084, 'left_arm_gripper_right_link/left_arm_link5': 0.05502840023442964, 'left_arm_gripper_right_link/right_arm_link1': 0.5984457255524703, 'left_arm_gripper_right_link/right_arm_link2': 0.6061509739732369, 'left_arm_gripper_right_link/right_arm_link3': 0.6266197536032718, 'left_arm_gripper_right_link/right_arm_link4': 0.6109722144563237, 'left_arm_gripper_right_link/right_arm_link5': 0.6009851201632315, 'left_arm_gripper_right_link/right_arm_link6': 0.6107536714061261, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5681778964765851, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5746371977697042, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.6090245102865689, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5986720958351582, 'left_arm_gripper_camera_base_link/lift_link': 0.44506509865020716, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.6350097740375698, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.6552462608272572, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.45178057200074306, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.3954781066877324, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.16540933027476254, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.08408381508001996, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182268678388583, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.6401879640457834, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.6475206662456561, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.6671642209821174, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.6509876370746209, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.63922758080532, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.6490343365710319, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.6048533143043124, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.6103786868175258, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6396492828228378, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.6333784708156487, 'table': 0.03783615974819721, 'bottle_depth': 0.021522169242566648}, 'grip_target': 0.43}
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
  elif plan.get('op') in ('close','snug'):
      if plan['op']=='close':
          assert .68<start['left_arm_gripper']<.82,'left gripper is not open at the reviewed grasp'
      else:
          assert .47<start['left_arm_gripper']<.55 and start['left_arm_gripper']-plan['grip_target']<=.10,'unexpected grip for preloaded adjustment'
      log('begin',stage='close_left_on_bottle' if plan['op']=='close' else 'snug_left_on_bottle',readback=obs())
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
