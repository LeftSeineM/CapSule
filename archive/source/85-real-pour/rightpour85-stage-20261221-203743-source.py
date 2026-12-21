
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
 take='rightpour85-stage-20261221-203743'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.7753486633300781, 'left_arm_joint1': -0.1025838851928711, 'left_arm_joint2': 1.9525375366210938, 'left_arm_joint3': -0.7859621047973633, 'left_arm_joint4': -0.7028684616088867, 'left_arm_joint5': 0.08678531646728516, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000000000000004, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.03700733184814453, 'right_arm_joint3': -0.021666526794433594, 'right_arm_joint4': 0.12722206115722656, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': 0.00018310546875}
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
  plan={'op': 'move', 'stage': 'left_level_advance_first_look', 'nodes': [[-0.1025838851928711, 1.9525375366210938, -0.7859621047973633, -0.7028684616088867, 0.08678531646728516, -0.01735687255859375], [-0.10173386202674249, 1.96084225779499, -0.7993171508969679, -0.6978510677287769, 0.08602504893236079, -0.016975274446595474], [-0.10089776245025922, 1.9691406166582155, -0.812735927379986, -0.692762755576581, 0.08527722260827883, -0.01659997582101459], [-0.10007524827554155, 1.9774343515677486, -0.8262196037141697, -0.6876041211198731, 0.08454153571164055, -0.016230822072475483], [-0.09926599214275468, 1.9857251772745608, -0.8397693985438593, -0.6823756864473906, 0.08381769610536362, -0.015867663606775304], [-0.09846967709154948, 1.994014787972494, -0.8533865811413491, -0.6770779014197091, 0.08310542091763166, -0.01551035564324023], [-0.09768599615271144, 2.0023048602767526, -0.8670724729912499, -0.6717111451128877, 0.08240443617880736, -0.015158758022790975], [-0.09691465195884057, 2.010597056141619, -0.8808284495122806, -0.6662757270615941, 0.08171447647522834, -0.014812735025111698], [-0.09615535637302017, 2.018893025730558, -0.8946559419228614, -0.6607718883078494, 0.08103528461896471, -0.014472155194421599], [-0.09540783013448206, 2.0271944102503996, -0.9085564392607809, -0.655199802257595, 0.0803666113326587, -0.014136891173361778], [-0.0946718025205849, 2.035502844758913, -0.9225314905625214, -0.6495595753487389, 0.07970821494882782, -0.013806819544649431]], 'target_q': [-0.0946718025205849, 2.035502844758913, -0.9225314905625214, -0.6495595753487389, 0.07970821494882782, -0.013806819544649431], 'goal': [0.7961409831351968, 0.2290105327351144, 0.7848011638433394], 'start': {'left_arm_gripper': 0.7753486633300781, 'left_arm_joint1': -0.1025838851928711, 'left_arm_joint2': 1.9525375366210938, 'left_arm_joint3': -0.7859621047973633, 'left_arm_joint4': -0.7028684616088867, 'left_arm_joint5': 0.08678531646728516, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000000000000004, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.03700733184814453, 'right_arm_joint3': -0.021666526794433594, 'right_arm_joint4': 0.12722206115722656, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': 0.00018310546875}, 'source': 'rightpour85-stage-20261221-203641', 'distances_m': {'left_arm_link1/head_yaw_link': 0.3052928629106547, 'left_arm_link1/head_pitch_link': 0.3302062832931941, 'left_arm_link1/right_arm_link1': 0.4319730304918859, 'left_arm_link1/right_arm_link2': 0.40126959387200534, 'left_arm_link1/right_arm_link3': 0.3937554904610598, 'left_arm_link1/right_arm_link4': 0.4397590935012892, 'left_arm_link1/right_arm_link5': 0.48379461026591447, 'left_arm_link1/right_arm_link6': 0.5182135752476491, 'left_arm_link1/right_arm_gripper_base_link': 0.5083674888425482, 'left_arm_link1/right_arm_gripper_left_link': 0.530313281661608, 'left_arm_link1/right_arm_gripper_right_link': 0.5726852053856057, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.566766335236813, 'left_arm_link2/lift_link': 0.019274458733255284, 'left_arm_link2/head_yaw_link': 0.23414009351867612, 'left_arm_link2/head_pitch_link': 0.22276770883864255, 'left_arm_link2/right_arm_link1': 0.43965633948616567, 'left_arm_link2/right_arm_link2': 0.41482468775874387, 'left_arm_link2/right_arm_link3': 0.4072710697573197, 'left_arm_link2/right_arm_link4': 0.44431102559693103, 'left_arm_link2/right_arm_link5': 0.48464646680497603, 'left_arm_link2/right_arm_link6': 0.5166968982201945, 'left_arm_link2/right_arm_gripper_base_link': 0.5087489888208361, 'left_arm_link2/right_arm_gripper_left_link': 0.5250051971792054, 'left_arm_link2/right_arm_gripper_right_link': 0.5703320443873497, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5553116149790602, 'left_arm_link3/lift_link': 0.18969145336786944, 'left_arm_link3/head_yaw_link': 0.23054136516862928, 'left_arm_link3/head_pitch_link': 0.22157683606087775, 'left_arm_link3/left_arm_link1': 0.19531824352188498, 'left_arm_link3/right_arm_link1': 0.4834175860794075, 'left_arm_link3/right_arm_link2': 0.4824070030650371, 'left_arm_link3/right_arm_link3': 0.45924890085218517, 'left_arm_link3/right_arm_link4': 0.45688399985080896, 'left_arm_link3/right_arm_link5': 0.48691505700669657, 'left_arm_link3/right_arm_link6': 0.517724270287896, 'left_arm_link3/right_arm_gripper_base_link': 0.5016703603384772, 'left_arm_link3/right_arm_gripper_left_link': 0.507621568300161, 'left_arm_link3/right_arm_gripper_right_link': 0.558877122502852, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5379391944373997, 'left_arm_link4/lift_link': 0.22550404733007823, 'left_arm_link4/head_yaw_link': 0.39145505477579545, 'left_arm_link4/head_pitch_link': 0.4114722412128674, 'left_arm_link4/left_arm_link1': 0.208328828226645, 'left_arm_link4/left_arm_link2': 0.16581273458284748, 'left_arm_link4/right_arm_link1': 0.48384851248547617, 'left_arm_link4/right_arm_link2': 0.48943540082796133, 'left_arm_link4/right_arm_link3': 0.494799329292343, 'left_arm_link4/right_arm_link4': 0.4853447357328528, 'left_arm_link4/right_arm_link5': 0.49943994208598924, 'left_arm_link4/right_arm_link6': 0.5149991619083738, 'left_arm_link4/right_arm_gripper_base_link': 0.49770093366930496, 'left_arm_link4/right_arm_gripper_left_link': 0.5032326146965015, 'left_arm_link4/right_arm_gripper_right_link': 0.5548452673239544, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5351704902272248, 'left_arm_link5/lift_link': 0.26559325617386126, 'left_arm_link5/head_yaw_link': 0.46358857096101375, 'left_arm_link5/head_pitch_link': 0.4817461283507567, 'left_arm_link5/left_arm_link1': 0.27111888529026074, 'left_arm_link5/left_arm_link2': 0.23814888194171654, 'left_arm_link5/left_arm_link3': 0.02081363201496085, 'left_arm_link5/right_arm_link1': 0.5167223753752282, 'left_arm_link5/right_arm_link2': 0.5233279473029373, 'left_arm_link5/right_arm_link3': 0.534584560219901, 'left_arm_link5/right_arm_link4': 0.5222025207884852, 'left_arm_link5/right_arm_link5': 0.529135480329983, 'left_arm_link5/right_arm_link6': 0.5401701210320462, 'left_arm_link5/right_arm_gripper_base_link': 0.5129850849627106, 'left_arm_link5/right_arm_gripper_left_link': 0.5183201530636278, 'left_arm_link5/right_arm_gripper_right_link': 0.5714688739181532, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.547959298004045, 'left_arm_link6/lift_link': 0.31480846999408246, 'left_arm_link6/head_yaw_link': 0.5291551161944184, 'left_arm_link6/head_pitch_link': 0.551685900223465, 'left_arm_link6/left_arm_link1': 0.3244345213858473, 'left_arm_link6/left_arm_link2': 0.3084861803469308, 'left_arm_link6/left_arm_link3': 0.09012403090686474, 'left_arm_link6/left_arm_link4': 0.029249295257756113, 'left_arm_link6/right_arm_link1': 0.5530521402201802, 'left_arm_link6/right_arm_link2': 0.5604511863950801, 'left_arm_link6/right_arm_link3': 0.5761502544665177, 'left_arm_link6/right_arm_link4': 0.5623608324884688, 'left_arm_link6/right_arm_link5': 0.5639504143857057, 'left_arm_link6/right_arm_link6': 0.574466546400765, 'left_arm_link6/right_arm_gripper_base_link': 0.5414742981260912, 'left_arm_link6/right_arm_gripper_left_link': 0.5472482024960857, 'left_arm_link6/right_arm_gripper_right_link': 0.5966480223989938, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5758167214071709, 'left_arm_gripper_base_link/lift_link': 0.31202328688220216, 'left_arm_gripper_base_link/head_yaw_link': 0.5295718686079172, 'left_arm_gripper_base_link/head_pitch_link': 0.5524448963779378, 'left_arm_gripper_base_link/left_arm_link1': 0.32213928892901456, 'left_arm_gripper_base_link/left_arm_link2': 0.31123577505330574, 'left_arm_gripper_base_link/left_arm_link3': 0.09397082913904166, 'left_arm_gripper_base_link/left_arm_link4': 0.02048399687395092, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774775456, 'left_arm_gripper_base_link/right_arm_link1': 0.5423942134839281, 'left_arm_gripper_base_link/right_arm_link2': 0.5499495776734251, 'left_arm_gripper_base_link/right_arm_link3': 0.5681600725359062, 'left_arm_gripper_base_link/right_arm_link4': 0.5538489177927827, 'left_arm_gripper_base_link/right_arm_link5': 0.5552729231573451, 'left_arm_gripper_base_link/right_arm_link6': 0.5655734937748801, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5314335646935991, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5376753341022252, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5863103460321932, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5670797976415392, 'left_arm_gripper_left_link/lift_link': 0.3633851221870753, 'left_arm_gripper_left_link/head_yaw_link': 0.5956512169358134, 'left_arm_gripper_left_link/head_pitch_link': 0.6178959098614768, 'left_arm_gripper_left_link/left_arm_link1': 0.3742867965448813, 'left_arm_gripper_left_link/left_arm_link2': 0.3620685761634372, 'left_arm_gripper_left_link/left_arm_link3': 0.14507859242277996, 'left_arm_gripper_left_link/left_arm_link4': 0.08358989892942018, 'left_arm_gripper_left_link/left_arm_link5': 0.055000230076800785, 'left_arm_gripper_left_link/right_arm_link1': 0.6061542479722994, 'left_arm_gripper_left_link/right_arm_link2': 0.6143037902567027, 'left_arm_gripper_left_link/right_arm_link3': 0.6339850518620757, 'left_arm_gripper_left_link/right_arm_link4': 0.6191013260929668, 'left_arm_gripper_left_link/right_arm_link5': 0.6168322539075749, 'left_arm_gripper_left_link/right_arm_link6': 0.6268453580877121, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.5890666612251216, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.5953736876939105, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6397068475351932, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.6231743180446783, 'left_arm_gripper_right_link/lift_link': 0.3667513554042571, 'left_arm_gripper_right_link/head_yaw_link': 0.5777889608913896, 'left_arm_gripper_right_link/head_pitch_link': 0.6023073188434389, 'left_arm_gripper_right_link/left_arm_link1': 0.3791693422240682, 'left_arm_gripper_right_link/left_arm_link2': 0.3664248401148135, 'left_arm_gripper_right_link/left_arm_link3': 0.14910182818585588, 'left_arm_gripper_right_link/left_arm_link4': 0.08321739346896637, 'left_arm_gripper_right_link/left_arm_link5': 0.05502828397322224, 'left_arm_gripper_right_link/right_arm_link1': 0.5712001088301134, 'left_arm_gripper_right_link/right_arm_link2': 0.5797472134844149, 'left_arm_gripper_right_link/right_arm_link3': 0.600052647483248, 'left_arm_gripper_right_link/right_arm_link4': 0.5847216826041131, 'left_arm_gripper_right_link/right_arm_link5': 0.580243639345101, 'left_arm_gripper_right_link/right_arm_link6': 0.5901199425012906, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5511154867830962, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5574296221248286, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.6003682309318992, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5848305628085982, 'left_arm_gripper_camera_base_link/lift_link': 0.3972070158683542, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.6039998178338268, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.6257279741649042, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.40611983547356045, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.3855553159128486, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.1653795136410159, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.08408142920290704, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182128793058083, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.6092760585284491, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.6173480876461335, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.6370470770241446, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.6216749657865167, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.6139095834950338, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.6237765250531123, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.5826238397129377, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.5889577292610926, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6260557581563666, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.6139019645342263, 'table': 0.023618706961139324, 'bottle_depth': 0.003819004583323097}, 'fk_chain': [{'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'chassis_base_joint'}, {'local': [[1.0, 0.0, 0.0, -0.0385], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.78], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'lift_joint'}, {'local': [[1.0, 0.0, 0.0, 0.2305], [0.0, 1.0, 0.0, 0.266], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_frame_joint'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_connector'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0613], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint1'}, {'local': [[1.0, 0.0, 0.0, 0.025], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0542], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint2'}, {'local': [[1.0, 0.0, 0.0, -0.26], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint3'}, {'local': [[1.0, 0.0, 0.0, 0.2315], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.075], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint4'}, {'local': [[1.0, 0.0, 0.0, 0.0825], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.085], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint5'}, {'local': [[1.0, 0.0, 0.0, 0.0395], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, -0.0945], [0.0, 0.0, 0.0, 1.0]], 'axis': [1.0, 0.0, 0.0], 'joint': 'left_arm_joint6'}, {'local': [[1.0, -4.336808689942018e-18, -6.361556247058697e-17, -1.1102230246251565e-16], [-2.6020852139652106e-18, 1.0, 6.938893903907228e-18, -4.163336342344337e-17], [-4.4967285103836296e-17, 6.938893903907228e-18, 1.0000000000000002, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_gripper_connector'}], 'tip_offset': [0.217, 0.0, -0.01], 'measured_start_tcp': [0.7667292184293144, 0.2290105327351144, 0.7848011638433394]}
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
