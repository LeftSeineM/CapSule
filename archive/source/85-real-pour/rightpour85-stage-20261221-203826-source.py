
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
 take='rightpour85-stage-20261221-203826'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.7749671936035156, 'left_arm_joint1': -0.09644699096679688, 'left_arm_joint2': 2.032303810119629, 'left_arm_joint3': -0.9190330505371094, 'left_arm_joint4': -0.6517505645751953, 'left_arm_joint5': 0.08564090728759766, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.03854084014892578, 'right_arm_joint3': -0.021666526794433594, 'right_arm_joint4': 0.12760353088378906, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}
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
  plan={'op': 'move', 'stage': 'left_level_advance', 'nodes': [[-0.09644699096679688, 2.032303810119629, -0.9190330505371094, -0.6517505645751953, 0.08564090728759766, -0.01735687255859375], [-0.09572825690091541, 2.0403890991336517, -0.9326573215283256, -0.6462389554822194, 0.08499736525554291, -0.017035653647525455], [-0.09502012375296448, 2.0484835100521828, -0.9463546463330059, -0.6406628063934322, 0.08436330656659613, -0.016719206982344893], [-0.09432235939837554, 2.0565885430004323, -0.9601266019176082, -0.6350220583024159, 0.08373852381694154, -0.016407427059599633], [-0.0936347384205541, 2.0647057016715045, -0.9739748272562897, -0.6293165931145926, 0.08312281558733826, -0.01610021146125828], [-0.09295704187095158, 2.0728364957867997, -0.9879010259889627, -0.6235462334779456, 0.08251598622941453, -0.01579746074275282], [-0.09228905703944232, 2.080982443589905, -1.0019069692739828, -0.6177107424507908, 0.08191784566115912, -0.01549907832592621], [-0.09163057723433354, 2.0891450743847684, -1.0159944988508522, -0.6118098230025625, 0.0813282091709829, -0.015204970396547998]], 'target_q': [-0.09163057723433354, 2.0891450743847684, -1.0159944988508522, -0.6118098230025625, 0.0813282091709829, -0.015204970396547998], 'goal': [0.8156329441861774, 0.22946898729751336, 0.7857329231986714], 'start': {'left_arm_gripper': 0.7749671936035156, 'left_arm_joint1': -0.09644699096679688, 'left_arm_joint2': 2.032303810119629, 'left_arm_joint3': -0.9190330505371094, 'left_arm_joint4': -0.6517505645751953, 'left_arm_joint5': 0.08564090728759766, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.03854084014892578, 'right_arm_joint3': -0.021666526794433594, 'right_arm_joint4': 0.12760353088378906, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}, 'source': 'rightpour85-stage-20261221-203743', 'distances_m': {'left_arm_link1/head_yaw_link': 0.30541343009824473, 'left_arm_link1/head_pitch_link': 0.3303172750992175, 'left_arm_link1/right_arm_link1': 0.43216019610153944, 'left_arm_link1/right_arm_link2': 0.4013328013119198, 'left_arm_link1/right_arm_link3': 0.3938152833739, 'left_arm_link1/right_arm_link4': 0.4399805884730031, 'left_arm_link1/right_arm_link5': 0.48407210218909413, 'left_arm_link1/right_arm_link6': 0.5184693636031588, 'left_arm_link1/right_arm_gripper_base_link': 0.5086101832506947, 'left_arm_link1/right_arm_gripper_left_link': 0.5305193633870828, 'left_arm_link1/right_arm_gripper_right_link': 0.5729119869297585, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5669865730258226, 'left_arm_link2/lift_link': 0.019276078993290098, 'left_arm_link2/head_yaw_link': 0.24548055403919167, 'left_arm_link2/head_pitch_link': 0.23725508544114582, 'left_arm_link2/right_arm_link1': 0.43986443745159687, 'left_arm_link2/right_arm_link2': 0.4148361118791835, 'left_arm_link2/right_arm_link3': 0.4072777642692819, 'left_arm_link2/right_arm_link4': 0.44460418856691875, 'left_arm_link2/right_arm_link5': 0.4846636256005584, 'left_arm_link2/right_arm_link6': 0.5166395719179079, 'left_arm_link2/right_arm_gripper_base_link': 0.508704857102571, 'left_arm_link2/right_arm_gripper_left_link': 0.5250485858105368, 'left_arm_link2/right_arm_gripper_right_link': 0.570329282657314, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5553677629461985, 'left_arm_link3/lift_link': 0.19941916267546994, 'left_arm_link3/head_yaw_link': 0.24201907187423258, 'left_arm_link3/head_pitch_link': 0.23667929166718243, 'left_arm_link3/left_arm_link1': 0.19534618093815448, 'left_arm_link3/right_arm_link1': 0.48323390917073406, 'left_arm_link3/right_arm_link2': 0.4851906618856287, 'left_arm_link3/right_arm_link3': 0.46325619293134124, 'left_arm_link3/right_arm_link4': 0.4582285577650676, 'left_arm_link3/right_arm_link5': 0.4875213691498103, 'left_arm_link3/right_arm_link6': 0.5215827317026088, 'left_arm_link3/right_arm_gripper_base_link': 0.5053830617553291, 'left_arm_link3/right_arm_gripper_left_link': 0.511065558793474, 'left_arm_link3/right_arm_gripper_right_link': 0.5630122171833979, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5407848329890292, 'left_arm_link4/lift_link': 0.25082670315205785, 'left_arm_link4/head_yaw_link': 0.4122460565157396, 'left_arm_link4/head_pitch_link': 0.43199731468342834, 'left_arm_link4/left_arm_link1': 0.23622264975947696, 'left_arm_link4/left_arm_link2': 0.17854071624071433, 'left_arm_link4/right_arm_link1': 0.49523878350713696, 'left_arm_link4/right_arm_link2': 0.5012135747585246, 'left_arm_link4/right_arm_link3': 0.5073805142830657, 'left_arm_link4/right_arm_link4': 0.4968961006630984, 'left_arm_link4/right_arm_link5': 0.5084778123362623, 'left_arm_link4/right_arm_link6': 0.5223348110353156, 'left_arm_link4/right_arm_gripper_base_link': 0.5019191557904698, 'left_arm_link4/right_arm_gripper_left_link': 0.5072614434326832, 'left_arm_link4/right_arm_gripper_right_link': 0.5595235522447564, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5378419331113116, 'left_arm_link5/lift_link': 0.2935308865915114, 'left_arm_link5/head_yaw_link': 0.48621285365433004, 'left_arm_link5/head_pitch_link': 0.5039901597612509, 'left_arm_link5/left_arm_link1': 0.29958043228749354, 'left_arm_link5/left_arm_link2': 0.24053151186253674, 'left_arm_link5/left_arm_link3': 0.02081766158869766, 'left_arm_link5/right_arm_link1': 0.5315910559637831, 'left_arm_link5/right_arm_link2': 0.5388128839934138, 'left_arm_link5/right_arm_link3': 0.5506044603726757, 'left_arm_link5/right_arm_link4': 0.5376809477876306, 'left_arm_link5/right_arm_link5': 0.5408510084822914, 'left_arm_link5/right_arm_link6': 0.5517171537170313, 'left_arm_link5/right_arm_gripper_base_link': 0.5217093473018848, 'left_arm_link5/right_arm_gripper_left_link': 0.5269645226631284, 'left_arm_link5/right_arm_gripper_right_link': 0.5784167403620024, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5551199575837962, 'left_arm_link6/lift_link': 0.34320662994976453, 'left_arm_link6/head_yaw_link': 0.551627526471856, 'left_arm_link6/head_pitch_link': 0.5737357578039223, 'left_arm_link6/left_arm_link1': 0.35290604018576427, 'left_arm_link6/left_arm_link2': 0.3186636619212559, 'left_arm_link6/left_arm_link3': 0.09017261248096838, 'left_arm_link6/left_arm_link4': 0.029249015006535605, 'left_arm_link6/right_arm_link1': 0.5695675885166352, 'left_arm_link6/right_arm_link2': 0.5775118498412044, 'left_arm_link6/right_arm_link3': 0.5936063967148011, 'left_arm_link6/right_arm_link4': 0.5793853294460405, 'left_arm_link6/right_arm_link5': 0.5775753126333116, 'left_arm_link6/right_arm_link6': 0.5879390913148692, 'left_arm_link6/right_arm_gripper_base_link': 0.5524709409846881, 'left_arm_link6/right_arm_gripper_left_link': 0.5582003491430496, 'left_arm_link6/right_arm_gripper_right_link': 0.6054416792040178, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5852525981326734, 'left_arm_gripper_base_link/lift_link': 0.3405247433232679, 'left_arm_gripper_base_link/head_yaw_link': 0.5523572998671953, 'left_arm_gripper_base_link/head_pitch_link': 0.5748439792812177, 'left_arm_gripper_base_link/left_arm_link1': 0.3506421049217259, 'left_arm_gripper_base_link/left_arm_link2': 0.32113685109271417, 'left_arm_gripper_base_link/left_arm_link3': 0.09398011426532905, 'left_arm_gripper_base_link/left_arm_link4': 0.02048580835445407, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774775896, 'left_arm_gripper_base_link/right_arm_link1': 0.5591174943268202, 'left_arm_gripper_base_link/right_arm_link2': 0.567209111160392, 'left_arm_gripper_base_link/right_arm_link3': 0.5856690919517078, 'left_arm_gripper_base_link/right_arm_link4': 0.5709217960653054, 'left_arm_gripper_base_link/right_arm_link5': 0.5688883609514052, 'left_arm_gripper_base_link/right_arm_link6': 0.5790299715256593, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5424499452536974, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5485590841371023, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5945545475285562, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5765177850692726, 'left_arm_gripper_left_link/lift_link': 0.39197102141587575, 'left_arm_gripper_left_link/head_yaw_link': 0.6177619355258646, 'left_arm_gripper_left_link/head_pitch_link': 0.6395798012421411, 'left_arm_gripper_left_link/left_arm_link1': 0.4027967420585009, 'left_arm_gripper_left_link/left_arm_link2': 0.37614448386446586, 'left_arm_gripper_left_link/left_arm_link3': 0.14512071388270673, 'left_arm_gripper_left_link/left_arm_link4': 0.08362244323347867, 'left_arm_gripper_left_link/left_arm_link5': 0.05500021000454975, 'left_arm_gripper_left_link/right_arm_link1': 0.6238945156216108, 'left_arm_gripper_left_link/right_arm_link2': 0.6323624319197751, 'left_arm_gripper_left_link/right_arm_link3': 0.6522849359395918, 'left_arm_gripper_left_link/right_arm_link4': 0.637075790573832, 'left_arm_gripper_left_link/right_arm_link5': 0.6318115577116986, 'left_arm_gripper_left_link/right_arm_link6': 0.6416855200447623, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.6017221098985482, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.6080606818780341, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6475945003738647, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.6343675115185341, 'left_arm_gripper_right_link/lift_link': 0.3953075778549193, 'left_arm_gripper_right_link/head_yaw_link': 0.6007027866503424, 'left_arm_gripper_right_link/head_pitch_link': 0.6246629772299845, 'left_arm_gripper_right_link/left_arm_link1': 0.40760546678542997, 'left_arm_gripper_right_link/left_arm_link2': 0.380022160447075, 'left_arm_gripper_right_link/left_arm_link3': 0.14918792584355647, 'left_arm_gripper_right_link/left_arm_link4': 0.08321492890836904, 'left_arm_gripper_right_link/left_arm_link5': 0.05502806333924481, 'left_arm_gripper_right_link/right_arm_link1': 0.5897471748262422, 'left_arm_gripper_right_link/right_arm_link2': 0.5977709677439597, 'left_arm_gripper_right_link/right_arm_link3': 0.6191460433197765, 'left_arm_gripper_right_link/right_arm_link4': 0.6034710879056655, 'left_arm_gripper_right_link/right_arm_link5': 0.5958687582341824, 'left_arm_gripper_right_link/right_arm_link6': 0.6056006217413645, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5642070797890445, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5706645353553238, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.6084078290481632, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5964504494737581, 'left_arm_gripper_camera_base_link/lift_link': 0.4257120814756932, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.6272328936172181, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.6485167570659439, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.434691847693715, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.39108786000331525, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.1653907467093512, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.08408381508001997, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182216375901287, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.6287002631087465, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.6363095905622477, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.6569849863288872, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.6413130419040615, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.6307289591613785, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.6404538631089807, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.5970480693233412, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.6036529609670781, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6349564590418327, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.6270858088513672, 'table': 0.024573879654388953, 'bottle_depth': 0.0013870652825237833}, 'fk_chain': [{'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'chassis_base_joint'}, {'local': [[1.0, 0.0, 0.0, -0.0385], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.7800001525878906], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'lift_joint'}, {'local': [[1.0, 0.0, 0.0, 0.2305], [0.0, 1.0, 0.0, 0.266], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_frame_joint'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_connector'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0613], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint1'}, {'local': [[1.0, 0.0, 0.0, 0.025], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0542], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint2'}, {'local': [[1.0, 0.0, 0.0, -0.26], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint3'}, {'local': [[1.0, 0.0, 0.0, 0.2315], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.075], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint4'}, {'local': [[1.0, 0.0, 0.0, 0.0825], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.085], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint5'}, {'local': [[1.0, 0.0, 0.0, 0.0395], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, -0.0945], [0.0, 0.0, 0.0, 1.0]], 'axis': [1.0, 0.0, 0.0], 'joint': 'left_arm_joint6'}, {'local': [[1.0, -2.3852447794681098e-18, -9.510485931771284e-18, -2.7755575615628914e-17], [4.336808689942018e-19, 0.9999999999999999, -3.469446951953614e-18, -4.163336342344337e-17], [4.8768768971113596e-17, 3.469446951953614e-18, 0.9999999999999999, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_gripper_connector'}], 'tip_offset': [0.217, 0.0, -0.01], 'measured_start_tcp': [0.7956329441861774, 0.22946898729751336, 0.7857329231986714]}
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
