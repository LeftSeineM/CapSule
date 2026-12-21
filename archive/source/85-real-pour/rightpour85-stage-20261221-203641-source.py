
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
 take='rightpour85-stage-20261221-203641'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.48046875, 'left_arm_joint1': -0.1025838851928711, 'left_arm_joint2': 1.9525375366210938, 'left_arm_joint3': -0.7859621047973633, 'left_arm_joint4': -0.7032499313354492, 'left_arm_joint5': 0.08678531646728516, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.036240577697753906, 'right_arm_joint3': -0.021666526794433594, 'right_arm_joint4': 0.12722206115722656, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00054931640625}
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
  plan={'op': 'open', 'target_q': [-0.1025838851928711, 1.9525375366210938, -0.7859621047973633, -0.7032499313354492, 0.08678531646728516, -0.01735687255859375], 'start': {'left_arm_gripper': 0.48046875, 'left_arm_joint1': -0.1025838851928711, 'left_arm_joint2': 1.9525375366210938, 'left_arm_joint3': -0.7859621047973633, 'left_arm_joint4': -0.7032499313354492, 'left_arm_joint5': 0.08678531646728516, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.036240577697753906, 'right_arm_joint3': -0.021666526794433594, 'right_arm_joint4': 0.12722206115722656, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00054931640625}, 'source': 'postdocker85-20261221-203558', 'distances_m': {'left_arm_link1/head_yaw_link': 0.3052868589387425, 'left_arm_link1/head_pitch_link': 0.330204563504229, 'left_arm_link1/right_arm_link1': 0.4319730304918859, 'left_arm_link1/right_arm_link2': 0.4014351375052204, 'left_arm_link1/right_arm_link3': 0.39392954489736315, 'left_arm_link1/right_arm_link4': 0.439736599602162, 'left_arm_link1/right_arm_link5': 0.4837748938765749, 'left_arm_link1/right_arm_link6': 0.5181991267744483, 'left_arm_link1/right_arm_gripper_base_link': 0.5083588199836248, 'left_arm_link1/right_arm_gripper_left_link': 0.5303039843927424, 'left_arm_link1/right_arm_gripper_right_link': 0.5726764637890607, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5667494350086969, 'left_arm_link2/lift_link': 0.019323144495785396, 'left_arm_link2/head_yaw_link': 0.23412669571286526, 'left_arm_link2/head_pitch_link': 0.2227550159911871, 'left_arm_link2/right_arm_link1': 0.43965633948616567, 'left_arm_link2/right_arm_link2': 0.41483459587865334, 'left_arm_link2/right_arm_link3': 0.40729886421501005, 'left_arm_link2/right_arm_link4': 0.4442930457117083, 'left_arm_link2/right_arm_link5': 0.48462669094641453, 'left_arm_link2/right_arm_link6': 0.5179916356852136, 'left_arm_link2/right_arm_gripper_base_link': 0.5103782488721995, 'left_arm_link2/right_arm_gripper_left_link': 0.5286479512722513, 'left_arm_link2/right_arm_gripper_right_link': 0.5729070182211881, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5594157732250934, 'left_arm_link3/lift_link': 0.18969145336786944, 'left_arm_link3/head_yaw_link': 0.23053562628321586, 'left_arm_link3/head_pitch_link': 0.22156196504319636, 'left_arm_link3/left_arm_link1': 0.19532229981805574, 'left_arm_link3/right_arm_link1': 0.48425006857113306, 'left_arm_link3/right_arm_link2': 0.4824446181499442, 'left_arm_link3/right_arm_link3': 0.45927472433251554, 'left_arm_link3/right_arm_link4': 0.45687929287006135, 'left_arm_link3/right_arm_link5': 0.48687849995047666, 'left_arm_link3/right_arm_link6': 0.5177136599194809, 'left_arm_link3/right_arm_gripper_base_link': 0.5016539901670429, 'left_arm_link3/right_arm_gripper_left_link': 0.5076042041704482, 'left_arm_link3/right_arm_gripper_right_link': 0.5588617260751131, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5379198600680977, 'left_arm_link4/lift_link': 0.22550481481951282, 'left_arm_link4/head_yaw_link': 0.39146199392924225, 'left_arm_link4/head_pitch_link': 0.4114626889158565, 'left_arm_link4/left_arm_link1': 0.2083288660488487, 'left_arm_link4/left_arm_link2': 0.1658125467227113, 'left_arm_link4/right_arm_link1': 0.4838486366086431, 'left_arm_link4/right_arm_link2': 0.48943531581441274, 'left_arm_link4/right_arm_link3': 0.494803551609377, 'left_arm_link4/right_arm_link4': 0.48534609025760195, 'left_arm_link4/right_arm_link5': 0.4994377981663282, 'left_arm_link4/right_arm_link6': 0.5149932781551515, 'left_arm_link4/right_arm_gripper_base_link': 0.49769156275374143, 'left_arm_link4/right_arm_gripper_left_link': 0.5032233773265645, 'left_arm_link4/right_arm_gripper_right_link': 0.5548365067559808, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5351572207143709, 'left_arm_link5/lift_link': 0.26562040547742954, 'left_arm_link5/head_yaw_link': 0.46358146565746355, 'left_arm_link5/head_pitch_link': 0.4817223060581859, 'left_arm_link5/left_arm_link1': 0.2711418587673496, 'left_arm_link5/left_arm_link2': 0.2381313720070379, 'left_arm_link5/left_arm_link3': 0.020824975402276832, 'left_arm_link5/right_arm_link1': 0.5167287995675993, 'left_arm_link5/right_arm_link2': 0.523334809658142, 'left_arm_link5/right_arm_link3': 0.5345986208769548, 'left_arm_link5/right_arm_link4': 0.5222147037140701, 'left_arm_link5/right_arm_link5': 0.5291431929369181, 'left_arm_link5/right_arm_link6': 0.540177181375342, 'left_arm_link5/right_arm_gripper_base_link': 0.5129860035770636, 'left_arm_link5/right_arm_gripper_left_link': 0.5183221645845556, 'left_arm_link5/right_arm_gripper_right_link': 0.5714712335708894, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5479620928312965, 'left_arm_link6/lift_link': 0.31484348257566114, 'left_arm_link6/head_yaw_link': 0.5291555577427486, 'left_arm_link6/head_pitch_link': 0.5516683883486623, 'left_arm_link6/left_arm_link1': 0.3244618668368982, 'left_arm_link6/left_arm_link2': 0.30849848788625955, 'left_arm_link6/left_arm_link3': 0.09012418732527955, 'left_arm_link6/left_arm_link4': 0.02924929525775612, 'left_arm_link6/right_arm_link1': 0.5530640330412625, 'left_arm_link6/right_arm_link2': 0.5604635553908145, 'left_arm_link6/right_arm_link3': 0.5761705831155282, 'left_arm_link6/right_arm_link4': 0.5623793941960142, 'left_arm_link6/right_arm_link5': 0.5639669277689777, 'left_arm_link6/right_arm_link6': 0.5744823431715587, 'left_arm_link6/right_arm_gripper_base_link': 0.5414849390615514, 'left_arm_link6/right_arm_gripper_left_link': 0.5472598869687072, 'left_arm_link6/right_arm_gripper_right_link': 0.5966559618525564, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5758303366447142, 'left_arm_gripper_base_link/lift_link': 0.31206140842774416, 'left_arm_gripper_base_link/head_yaw_link': 0.5295707092126297, 'left_arm_gripper_base_link/head_pitch_link': 0.5524251988078038, 'left_arm_gripper_base_link/left_arm_link1': 0.32217005853757036, 'left_arm_gripper_base_link/left_arm_link2': 0.31125432699732064, 'left_arm_gripper_base_link/left_arm_link3': 0.09397079603553551, 'left_arm_gripper_base_link/left_arm_link4': 0.02048751857576275, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774776174, 'left_arm_gripper_base_link/right_arm_link1': 0.5424086787104875, 'left_arm_gripper_base_link/right_arm_link2': 0.5499644683012672, 'left_arm_gripper_base_link/right_arm_link3': 0.5681833212997854, 'left_arm_gripper_base_link/right_arm_link4': 0.5538706860020516, 'left_arm_gripper_base_link/right_arm_link5': 0.5552938698033747, 'left_arm_gripper_base_link/right_arm_link6': 0.5655937214090782, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5314495082501991, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5376926764667246, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5863241949910957, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5670967265892172, 'left_arm_gripper_left_link/lift_link': 0.36342552547560547, 'left_arm_gripper_left_link/head_yaw_link': 0.5956204768755403, 'left_arm_gripper_left_link/head_pitch_link': 0.6178803442480065, 'left_arm_gripper_left_link/left_arm_link1': 0.37426769029339263, 'left_arm_gripper_left_link/left_arm_link2': 0.36205171079241394, 'left_arm_gripper_left_link/left_arm_link3': 0.1450643537698644, 'left_arm_gripper_left_link/left_arm_link4': 0.08363394713439466, 'left_arm_gripper_left_link/left_arm_link5': 0.054999999749688284, 'left_arm_gripper_left_link/right_arm_link1': 0.6061590520774667, 'left_arm_gripper_left_link/right_arm_link2': 0.6143127232070832, 'left_arm_gripper_left_link/right_arm_link3': 0.6340097978882144, 'left_arm_gripper_left_link/right_arm_link4': 0.6191232328483682, 'left_arm_gripper_left_link/right_arm_link5': 0.6168341339302555, 'left_arm_gripper_left_link/right_arm_link6': 0.6268448094726647, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.5890459792611309, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.5953552807949711, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6396535093326278, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.623152524135086, 'left_arm_gripper_right_link/lift_link': 0.36675480194649507, 'left_arm_gripper_right_link/head_yaw_link': 0.577778740772196, 'left_arm_gripper_right_link/head_pitch_link': 0.6022863127126301, 'left_arm_gripper_right_link/left_arm_link1': 0.37919949501764466, 'left_arm_gripper_right_link/left_arm_link2': 0.36643857174500427, 'left_arm_gripper_right_link/left_arm_link3': 0.14931551320703854, 'left_arm_gripper_right_link/left_arm_link4': 0.0831968030839978, 'left_arm_gripper_right_link/left_arm_link5': 0.05500023318836193, 'left_arm_gripper_right_link/right_arm_link1': 0.5694430157431971, 'left_arm_gripper_right_link/right_arm_link2': 0.5779282685123119, 'left_arm_gripper_right_link/right_arm_link3': 0.5985362772452786, 'left_arm_gripper_right_link/right_arm_link4': 0.5831273193288725, 'left_arm_gripper_right_link/right_arm_link5': 0.5782690826674813, 'left_arm_gripper_right_link/right_arm_link6': 0.588113855049494, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5488263403546341, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5551525911119083, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.597606981100069, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5824592771545153, 'left_arm_gripper_camera_base_link/lift_link': 0.39724461476874584, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.6039937750511198, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.6257034607585797, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.4061464012011595, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.3855577040384488, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.165379864758292, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.08408142920290705, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182268678388597, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.6092920759904821, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.6173636686966538, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.6370737913920496, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.6216998164507278, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.6139343159373628, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.623800302869138, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.5826434925844935, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.5889784608225924, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6260698862712822, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.6139257912495851, 'table': 0.022985200052762056, 'bottle_depth': 0.0034475720741037864}, 'grip_target': 0.79}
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
