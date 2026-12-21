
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
 take='rightpour85-stage-20261221-201341'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.01087188720703125, 'left_arm_joint1': -0.07228755950927734, 'left_arm_joint2': 0.898707389831543, 'left_arm_joint3': -0.5351600646972656, 'left_arm_joint4': -0.06504154205322266, 'left_arm_joint5': 0.061989784240722656, 'left_arm_joint6': -0.00782012939453125, 'lift_joint': 0.42000000000000004, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4101428985595703, 'right_arm_joint2': 0.015147209167480469, 'right_arm_joint3': -0.01974964141845703, 'right_arm_joint4': 0.12150001525878906, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': 0.00018310546875}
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
  plan={'op': 'open', 'target_q': [-0.07228755950927734, 0.898707389831543, -0.5351600646972656, -0.06504154205322266, 0.061989784240722656, -0.00782012939453125], 'start': {'left_arm_gripper': 0.01087188720703125, 'left_arm_joint1': -0.07228755950927734, 'left_arm_joint2': 0.898707389831543, 'left_arm_joint3': -0.5351600646972656, 'left_arm_joint4': -0.06504154205322266, 'left_arm_joint5': 0.061989784240722656, 'left_arm_joint6': -0.00782012939453125, 'lift_joint': 0.42000000000000004, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4101428985595703, 'right_arm_joint2': 0.015147209167480469, 'right_arm_joint3': -0.01974964141845703, 'right_arm_joint4': 0.12150001525878906, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': 0.00018310546875}, 'source': 'rightpour85-stage-20261221-201203', 'distances_m': {'left_arm_link1/head_yaw_link': 0.3059044578834027, 'left_arm_link1/head_pitch_link': 0.3307661909015462, 'left_arm_link1/right_arm_link1': 0.4326928145369654, 'left_arm_link1/right_arm_link2': 0.3982248076857437, 'left_arm_link1/right_arm_link3': 0.3907776635594875, 'left_arm_link1/right_arm_link4': 0.43985013888281393, 'left_arm_link1/right_arm_link5': 0.4850881446428188, 'left_arm_link1/right_arm_link6': 0.5201642550777484, 'left_arm_link1/right_arm_gripper_base_link': 0.5106289493858721, 'left_arm_link1/right_arm_gripper_left_link': 0.5328948998924523, 'left_arm_link1/right_arm_gripper_right_link': 0.5750918312882365, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.569017978610184, 'left_arm_link2/lift_link': 0.01932157929970781, 'left_arm_link2/head_yaw_link': 0.20322735031873626, 'left_arm_link2/head_pitch_link': 0.2136531381903182, 'left_arm_link2/right_arm_link1': 0.44038717545381134, 'left_arm_link2/right_arm_link2': 0.39770128598482196, 'left_arm_link2/right_arm_link3': 0.3870795914733889, 'left_arm_link2/right_arm_link4': 0.44551461545232307, 'left_arm_link2/right_arm_link5': 0.49129776860652385, 'left_arm_link2/right_arm_link6': 0.5257403746029541, 'left_arm_link2/right_arm_gripper_base_link': 0.5161622676473074, 'left_arm_link2/right_arm_gripper_left_link': 0.5371945826435333, 'left_arm_link2/right_arm_gripper_right_link': 0.5801139521654216, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5731852471773505, 'left_arm_link3/lift_link': 0.12736101582270584, 'left_arm_link3/head_yaw_link': 0.1855509172301852, 'left_arm_link3/head_pitch_link': 0.18284600176889232, 'left_arm_link3/left_arm_link1': 0.15036194430488425, 'left_arm_link3/right_arm_link1': 0.48103333690556854, 'left_arm_link3/right_arm_link2': 0.3977421256917973, 'left_arm_link3/right_arm_link3': 0.3857728459663667, 'left_arm_link3/right_arm_link4': 0.4578409639396094, 'left_arm_link3/right_arm_link5': 0.49692951623389725, 'left_arm_link3/right_arm_link6': 0.5312719254912746, 'left_arm_link3/right_arm_gripper_base_link': 0.5232690704122589, 'left_arm_link3/right_arm_gripper_left_link': 0.5404866044429181, 'left_arm_link3/right_arm_gripper_right_link': 0.5852972580511476, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5674225921887511, 'left_arm_link4/lift_link': 0.18638124076441182, 'left_arm_link4/head_yaw_link': 0.2405466604493464, 'left_arm_link4/head_pitch_link': 0.2455556819650286, 'left_arm_link4/left_arm_link1': 0.14935679446244113, 'left_arm_link4/left_arm_link2': 0.13160627132447011, 'left_arm_link4/right_arm_link1': 0.47659277649713166, 'left_arm_link4/right_arm_link2': 0.4708432977837296, 'left_arm_link4/right_arm_link3': 0.4535673780096206, 'left_arm_link4/right_arm_link4': 0.45463001648362483, 'left_arm_link4/right_arm_link5': 0.49063740533686073, 'left_arm_link4/right_arm_link6': 0.5227661075751635, 'left_arm_link4/right_arm_gripper_base_link': 0.5143548334336334, 'left_arm_link4/right_arm_gripper_left_link': 0.5293562384966521, 'left_arm_link4/right_arm_gripper_right_link': 0.5751966871719763, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.557078869150553, 'left_arm_link5/lift_link': 0.2220854335846703, 'left_arm_link5/head_yaw_link': 0.29925804905918507, 'left_arm_link5/head_pitch_link': 0.29907348622547053, 'left_arm_link5/left_arm_link1': 0.16414392314688608, 'left_arm_link5/left_arm_link2': 0.1517313518709197, 'left_arm_link5/left_arm_link3': 0.02082525230835107, 'left_arm_link5/right_arm_link1': 0.4903869014935415, 'left_arm_link5/right_arm_link2': 0.49775630840781776, 'left_arm_link5/right_arm_link3': 0.4822945073222589, 'left_arm_link5/right_arm_link4': 0.4741191149404491, 'left_arm_link5/right_arm_link5': 0.4996103992200879, 'left_arm_link5/right_arm_link6': 0.5300106127507901, 'left_arm_link5/right_arm_gripper_base_link': 0.5190710897854626, 'left_arm_link5/right_arm_gripper_left_link': 0.5308844322405961, 'left_arm_link5/right_arm_gripper_right_link': 0.5795754854671825, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5584677306980854, 'left_arm_link6/lift_link': 0.24535097763153688, 'left_arm_link6/head_yaw_link': 0.35072701723744293, 'left_arm_link6/head_pitch_link': 0.361536282961297, 'left_arm_link6/left_arm_link1': 0.20139566857035837, 'left_arm_link6/left_arm_link2': 0.18970646763626692, 'left_arm_link6/left_arm_link3': 0.09065499703282995, 'left_arm_link6/left_arm_link4': 0.029253759845600052, 'left_arm_link6/right_arm_link1': 0.5117869105653455, 'left_arm_link6/right_arm_link2': 0.5195301037717458, 'left_arm_link6/right_arm_link3': 0.5105384642588692, 'left_arm_link6/right_arm_link4': 0.5019841712656313, 'left_arm_link6/right_arm_link5': 0.5198237954358504, 'left_arm_link6/right_arm_link6': 0.5451516549372251, 'left_arm_link6/right_arm_gripper_base_link': 0.5315030506946543, 'left_arm_link6/right_arm_gripper_left_link': 0.5416615222001151, 'left_arm_link6/right_arm_gripper_right_link': 0.5909556205027229, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5695387068417626, 'left_arm_gripper_base_link/lift_link': 0.23678014745474749, 'left_arm_gripper_base_link/head_yaw_link': 0.3478415278075547, 'left_arm_gripper_base_link/head_pitch_link': 0.3592428087196034, 'left_arm_gripper_base_link/left_arm_link1': 0.19291464358597943, 'left_arm_gripper_base_link/left_arm_link2': 0.18367451799895804, 'left_arm_gripper_base_link/left_arm_link3': 0.09479534134970907, 'left_arm_gripper_base_link/left_arm_link4': 0.020472378314033736, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774777425, 'left_arm_gripper_base_link/right_arm_link1': 0.49706917387079497, 'left_arm_gripper_base_link/right_arm_link2': 0.5043069525559365, 'left_arm_gripper_base_link/right_arm_link3': 0.49836447460720634, 'left_arm_gripper_base_link/right_arm_link4': 0.4901568064013791, 'left_arm_gripper_base_link/right_arm_link5': 0.5062968842081583, 'left_arm_gripper_base_link/right_arm_link6': 0.5252114280329634, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5082879024406737, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5143926261876594, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5657298991480185, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.543518907684378, 'left_arm_gripper_left_link/lift_link': 0.2719741088585986, 'left_arm_gripper_left_link/head_yaw_link': 0.41651087029674605, 'left_arm_gripper_left_link/head_pitch_link': 0.4283034029188021, 'left_arm_gripper_left_link/left_arm_link1': 0.23945244314462755, 'left_arm_gripper_left_link/left_arm_link2': 0.23028378946091324, 'left_arm_gripper_left_link/left_arm_link3': 0.14583266602441747, 'left_arm_gripper_left_link/left_arm_link4': 0.08355561904590046, 'left_arm_gripper_left_link/left_arm_link5': 0.05500011735469437, 'left_arm_gripper_left_link/right_arm_link1': 0.5514506438985425, 'left_arm_gripper_left_link/right_arm_link2': 0.5583132416271526, 'left_arm_gripper_left_link/right_arm_link3': 0.5559152303510266, 'left_arm_gripper_left_link/right_arm_link4': 0.5465806997470227, 'left_arm_gripper_left_link/right_arm_link5': 0.5598120849561734, 'left_arm_gripper_left_link/right_arm_link6': 0.57930092798788, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.562624444278233, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.5687748639326682, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6200643927189289, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.5976772732682651, 'left_arm_gripper_right_link/lift_link': 0.273117532507589, 'left_arm_gripper_right_link/head_yaw_link': 0.3883853114420357, 'left_arm_gripper_right_link/head_pitch_link': 0.4031291017904064, 'left_arm_gripper_right_link/left_arm_link1': 0.24250044859060801, 'left_arm_gripper_right_link/left_arm_link2': 0.2328123804991228, 'left_arm_gripper_right_link/left_arm_link3': 0.14889049308207125, 'left_arm_gripper_right_link/left_arm_link4': 0.0832848822869153, 'left_arm_gripper_right_link/left_arm_link5': 0.05500001860416583, 'left_arm_gripper_right_link/right_arm_link1': 0.5085953607247589, 'left_arm_gripper_right_link/right_arm_link2': 0.5157608283403781, 'left_arm_gripper_right_link/right_arm_link3': 0.513047183612572, 'left_arm_gripper_right_link/right_arm_link4': 0.5027929198363064, 'left_arm_gripper_right_link/right_arm_link5': 0.5148491845520415, 'left_arm_gripper_right_link/right_arm_link6': 0.5339603815047093, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5155849053641984, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5211022326571002, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.5725014127694964, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5471488943370841, 'left_arm_gripper_camera_base_link/lift_link': 0.3114978270549947, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.4203757715695443, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.43043141554967, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.27700873833267986, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.26720995206103565, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.16585394512323837, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.0840780264958517, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182034348608894, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.5490801283592031, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.5567213293116489, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.551919157320369, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.5408388381404745, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.5506041533088607, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.5699367044394544, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.54904878937064, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.5561324390548253, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6078424310396412, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.5815081137137663, 'table': 0.20656614031925435, 'bottle_depth': 0.1699798182034311}, 'grip_target': 0.79}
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
  else:
      def execute_motion():
          # Bounded single-stage path, checked locally before this session.
          goal=plan['target_q']
          stage_name=plan.get('stage','left_approach_high')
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
                      log('move_feedback',segment=segment,seq=i,error=error,readback=state)
                      assert error<.05,'following error'
                      assert max(abs(actual[n]-v) for n,v in start.items() if n not in names)<.012,'held axis moved'
                  time.sleep(max(0,.025-(time.monotonic()-tick)))
          for _ in range(5):
              guard()
              time.sleep(.1)
          protect()
          state=obs()
          err=max(abs(state['joints'][n]-v) for n,v in zip(names,goal))
          log('endpoint',error_rad=err,readback=state)
          capture('postmotion')
          assert err<.025,'stage endpoint did not settle'
          log('left_stage_accepted',stage=stage_name,readback=state)
      execute_motion()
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
