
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
 take='rightpour85-stage-20261221-214245'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.00743865966796875, 'left_arm_joint1': -0.0009584426879882812, 'left_arm_joint2': 0.005560874938964844, 'left_arm_joint3': -0.02320098876953125, 'left_arm_joint4': -0.00438690185546875, 'left_arm_joint5': 0.00362396240234375, 'left_arm_joint6': 0.00705718994140625, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00896453857421875, 'right_arm_joint1': -0.0005750656127929688, 'right_arm_joint2': 0.012463569641113281, 'right_arm_joint3': 0.0024929046630859375, 'right_arm_joint4': 0.01354217529296875, 'right_arm_joint5': -0.00553131103515625, 'right_arm_joint6': -0.00438690185546875, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': -0.00018310546875, 'head_yaw_joint': -0.00018310546875}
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
  plan={'op': 'move', 'side': 'right', 'start': {'left_arm_gripper': 0.00743865966796875, 'left_arm_joint1': -0.0009584426879882812, 'left_arm_joint2': 0.005560874938964844, 'left_arm_joint3': -0.02320098876953125, 'left_arm_joint4': -0.00438690185546875, 'left_arm_joint5': 0.00362396240234375, 'left_arm_joint6': 0.00705718994140625, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00896453857421875, 'right_arm_joint1': -0.0005750656127929688, 'right_arm_joint2': 0.012463569641113281, 'right_arm_joint3': 0.0024929046630859375, 'right_arm_joint4': 0.01354217529296875, 'right_arm_joint5': -0.00553131103515625, 'right_arm_joint6': -0.00438690185546875, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': -0.00018310546875, 'head_yaw_joint': -0.00018310546875}, 'target_q': [-0.2, 0.012463569641113281, 0.0024929046630859375, 0.01354217529296875, -0.00553131103515625, -0.00438690185546875], 'stage': 'small_right_arm_space', 'source': 'rightpour85-stage-20261221-213953/ready1', 'distances_m': {'right_arm_link1/left_arm_link1': 0.4346585778368897, 'right_arm_link1/left_arm_link2': 0.4446160255802742, 'right_arm_link1/left_arm_link3': 0.45438818646299195, 'right_arm_link1/left_arm_link4': 0.4481871314041981, 'right_arm_link1/left_arm_link5': 0.4578668111816971, 'right_arm_link1/left_arm_link6': 0.47464936785750156, 'right_arm_link1/left_arm_gripper_base_link': 0.45781715825756203, 'right_arm_link1/left_arm_gripper_left_link': 0.5167559609716856, 'right_arm_link1/left_arm_gripper_right_link': 0.46576193816528966, 'right_arm_link1/left_arm_gripper_camera_base_link': 0.5004689842218214, 'right_arm_link1/head_yaw_link': 0.3110103474434605, 'right_arm_link1/head_pitch_link': 0.3293773832728162, 'right_arm_link2/left_arm_link1': 0.4349351500103112, 'right_arm_link2/left_arm_link2': 0.40168675876018844, 'right_arm_link2/left_arm_link3': 0.3976660510339813, 'right_arm_link2/left_arm_link4': 0.4448244463792663, 'right_arm_link2/left_arm_link5': 0.46267022047395057, 'right_arm_link2/left_arm_link6': 0.4803343937204077, 'right_arm_link2/left_arm_gripper_base_link': 0.4647824093127575, 'right_arm_link2/left_arm_gripper_left_link': 0.5234729546538046, 'right_arm_link2/left_arm_gripper_right_link': 0.4728237398492765, 'right_arm_link2/left_arm_gripper_camera_base_link': 0.5071239343145494, 'right_arm_link2/lift_link': 0.016992083157979326, 'right_arm_link2/head_yaw_link': 0.29529084866926525, 'right_arm_link2/head_pitch_link': 0.3135433664158877, 'right_arm_link3/left_arm_link1': 0.43532933767773385, 'right_arm_link3/left_arm_link2': 0.3948802195719796, 'right_arm_link3/left_arm_link3': 0.3909595235122244, 'right_arm_link3/left_arm_link4': 0.43765574310534333, 'right_arm_link3/left_arm_link5': 0.46537763438807955, 'right_arm_link3/left_arm_link6': 0.4869892388956423, 'right_arm_link3/left_arm_gripper_base_link': 0.47503443479466556, 'right_arm_link3/left_arm_gripper_left_link': 0.5327278521605496, 'right_arm_link3/left_arm_gripper_right_link': 0.4823489491878285, 'right_arm_link3/left_arm_gripper_camera_base_link': 0.5138217562052934, 'right_arm_link3/lift_link': 0.062119491398402525, 'right_arm_link3/head_yaw_link': 0.24522721649282472, 'right_arm_link3/head_pitch_link': 0.2595581279103545, 'right_arm_link3/right_arm_link1': 0.022946882147019402, 'right_arm_link4/left_arm_link1': 0.44319063577688544, 'right_arm_link4/left_arm_link2': 0.45004386663746976, 'right_arm_link4/left_arm_link3': 0.4480659348543558, 'right_arm_link4/left_arm_link4': 0.4453967168452613, 'right_arm_link4/left_arm_link5': 0.45584681312822817, 'right_arm_link4/left_arm_link6': 0.4744493303289114, 'right_arm_link4/left_arm_gripper_base_link': 0.46060099842829616, 'right_arm_link4/left_arm_gripper_left_link': 0.5186955298956486, 'right_arm_link4/left_arm_gripper_right_link': 0.4677604259542038, 'right_arm_link4/left_arm_gripper_camera_base_link': 0.49738613389864933, 'right_arm_link4/lift_link': 0.09111830833521968, 'right_arm_link4/head_yaw_link': 0.25768306100641925, 'right_arm_link4/head_pitch_link': 0.2655315431216347, 'right_arm_link4/right_arm_link1': 0.013571120652258184, 'right_arm_link5/left_arm_link1': 0.4622826808117739, 'right_arm_link5/left_arm_link2': 0.4690531025164837, 'right_arm_link5/left_arm_link3': 0.47153452314649946, 'right_arm_link5/left_arm_link4': 0.46323852509778285, 'right_arm_link5/left_arm_link5': 0.4665416598717011, 'right_arm_link5/left_arm_link6': 0.4824483509920871, 'right_arm_link5/left_arm_gripper_base_link': 0.4598904471674554, 'right_arm_link5/left_arm_gripper_left_link': 0.5194626423759209, 'right_arm_link5/left_arm_gripper_right_link': 0.4663945920860201, 'right_arm_link5/left_arm_gripper_camera_base_link': 0.494903350710197, 'right_arm_link5/lift_link': 0.09437375138458769, 'right_arm_link5/head_yaw_link': 0.26799984979236663, 'right_arm_link5/head_pitch_link': 0.2748817770295575, 'right_arm_link5/right_arm_link1': 0.0325640558594782, 'right_arm_link5/right_arm_link2': 0.01130395922079859, 'right_arm_link5/right_arm_link3': 0.020869152922005984, 'right_arm_link6/left_arm_link1': 0.4785554823367214, 'right_arm_link6/left_arm_link2': 0.4845692778984982, 'right_arm_link6/left_arm_link3': 0.4916673256819426, 'right_arm_link6/left_arm_link4': 0.4823235571029635, 'right_arm_link6/left_arm_link5': 0.4837326933657847, 'right_arm_link6/left_arm_link6': 0.4949534575614871, 'right_arm_link6/left_arm_gripper_base_link': 0.47072418402979554, 'right_arm_link6/left_arm_gripper_left_link': 0.5303546323113997, 'right_arm_link6/left_arm_gripper_right_link': 0.47722182466850444, 'right_arm_link6/left_arm_gripper_camera_base_link': 0.5056620438621378, 'right_arm_link6/lift_link': 0.11956237523386488, 'right_arm_link6/head_yaw_link': 0.3382933710429986, 'right_arm_link6/head_pitch_link': 0.35152441673625445, 'right_arm_link6/right_arm_link1': 0.07855070886828132, 'right_arm_link6/right_arm_link2': 0.06218231829842145, 'right_arm_link6/right_arm_link3': 0.09166354804695427, 'right_arm_link6/right_arm_link4': 0.029264618597866585, 'table': 0.16911924300968784, 'right_arm_gripper_base_link/left_arm_link1': 0.4618533837759761, 'right_arm_gripper_base_link/left_arm_link2': 0.4667369353372684, 'right_arm_gripper_base_link/left_arm_link3': 0.4798052122000611, 'right_arm_gripper_base_link/left_arm_link4': 0.46761100500843844, 'right_arm_gripper_base_link/left_arm_link5': 0.4608866818651878, 'right_arm_gripper_base_link/left_arm_link6': 0.4715880350437174, 'right_arm_gripper_base_link/left_arm_gripper_base_link': 0.4395344588263698, 'right_arm_gripper_base_link/left_arm_gripper_left_link': 0.4951320746135377, 'right_arm_gripper_base_link/left_arm_gripper_right_link': 0.44625515938305776, 'right_arm_gripper_base_link/left_arm_gripper_camera_base_link': 0.47186917673296125, 'right_arm_gripper_base_link/lift_link': 0.11180803741726585, 'right_arm_gripper_base_link/head_yaw_link': 0.3236968827548441, 'right_arm_gripper_base_link/head_pitch_link': 0.3336210360719332, 'right_arm_gripper_base_link/right_arm_link1': 0.07411815960591485, 'right_arm_gripper_base_link/right_arm_link2': 0.0622270390489701, 'right_arm_gripper_base_link/right_arm_link3': 0.09635118801317008, 'right_arm_gripper_base_link/right_arm_link4': 0.0205948873268898, 'right_arm_gripper_base_link/right_arm_link5': 0.0017812275774776102, 'right_arm_gripper_left_link/left_arm_link1': 0.4685887943410844, 'right_arm_gripper_left_link/left_arm_link2': 0.4732713017710975, 'right_arm_gripper_left_link/left_arm_link3': 0.4863706619666821, 'right_arm_gripper_left_link/left_arm_link4': 0.4738903985527706, 'right_arm_gripper_left_link/left_arm_link5': 0.4663872252809052, 'right_arm_gripper_left_link/left_arm_link6': 0.4770461765227005, 'right_arm_gripper_left_link/left_arm_gripper_base_link': 0.4448222045118323, 'right_arm_gripper_left_link/left_arm_gripper_left_link': 0.5007143171047944, 'right_arm_gripper_left_link/left_arm_gripper_right_link': 0.4515801771887442, 'right_arm_gripper_left_link/left_arm_gripper_camera_base_link': 0.4777241191528029, 'right_arm_gripper_left_link/lift_link': 0.1577298726009926, 'right_arm_gripper_left_link/head_yaw_link': 0.3684548426101073, 'right_arm_gripper_left_link/head_pitch_link': 0.3828393651042731, 'right_arm_gripper_left_link/right_arm_link1': 0.12642758469352045, 'right_arm_gripper_left_link/right_arm_link2': 0.11515307574909384, 'right_arm_gripper_left_link/right_arm_link3': 0.14774950413440882, 'right_arm_gripper_left_link/right_arm_link4': 0.08350846382050746, 'right_arm_gripper_left_link/right_arm_link5': 0.055010390820905586, 'right_arm_gripper_right_link/left_arm_link1': 0.5192964197176124, 'right_arm_gripper_right_link/left_arm_link2': 0.5243934547302719, 'right_arm_gripper_right_link/left_arm_link3': 0.5363153111793804, 'right_arm_gripper_right_link/left_arm_link4': 0.5252419415472945, 'right_arm_gripper_right_link/left_arm_link5': 0.5189631627060077, 'right_arm_gripper_right_link/left_arm_link6': 0.5297122029235103, 'right_arm_gripper_right_link/left_arm_gripper_base_link': 0.49549138057301684, 'right_arm_gripper_right_link/left_arm_gripper_left_link': 0.5335783576267934, 'right_arm_gripper_right_link/left_arm_gripper_right_link': 0.5026096070971106, 'right_arm_gripper_right_link/left_arm_gripper_camera_base_link': 0.5255146269487401, 'right_arm_gripper_right_link/lift_link': 0.1565528922818529, 'right_arm_gripper_right_link/head_yaw_link': 0.3982337376662077, 'right_arm_gripper_right_link/head_pitch_link': 0.41043212618873376, 'right_arm_gripper_right_link/right_arm_link1': 0.12617454310332432, 'right_arm_gripper_right_link/right_arm_link2': 0.11496711069006937, 'right_arm_gripper_right_link/right_arm_link3': 0.14742898674436875, 'right_arm_gripper_right_link/right_arm_link4': 0.08381447330510658, 'right_arm_gripper_right_link/right_arm_link5': 0.055002551727405063, 'right_arm_gripper_camera_base_link/left_arm_link1': 0.5040111004519271, 'right_arm_gripper_camera_base_link/left_arm_link2': 0.5079861851503493, 'right_arm_gripper_camera_base_link/left_arm_link3': 0.5176679663544377, 'right_arm_gripper_camera_base_link/left_arm_link4': 0.5015649029796102, 'right_arm_gripper_camera_base_link/left_arm_link5': 0.4953224193884728, 'right_arm_gripper_camera_base_link/left_arm_link6': 0.5058948010211882, 'right_arm_gripper_camera_base_link/left_arm_gripper_base_link': 0.47090175177778343, 'right_arm_gripper_camera_base_link/left_arm_gripper_left_link': 0.5242155553744567, 'right_arm_gripper_camera_base_link/left_arm_gripper_right_link': 0.4780036787842513, 'right_arm_gripper_camera_base_link/left_arm_gripper_camera_base_link': 0.5007335553355053, 'right_arm_gripper_camera_base_link/lift_link': 0.19233544532668437, 'right_arm_gripper_camera_base_link/head_yaw_link': 0.3784362399009435, 'right_arm_gripper_camera_base_link/head_pitch_link': 0.3873370666350447, 'right_arm_gripper_camera_base_link/right_arm_link1': 0.15898870554038705, 'right_arm_gripper_camera_base_link/right_arm_link2': 0.14589134421365724, 'right_arm_gripper_camera_base_link/right_arm_link3': 0.16672425430928214, 'right_arm_gripper_camera_base_link/right_arm_link4': 0.08405030512580274, 'right_arm_gripper_camera_base_link/right_arm_link5': 0.07181948426600758}, 'rigid_relative_baseline_pairs_m': {'right_arm_link4/right_arm_link2': 0.0}, 'continuous': True, 'rate_step_rad': 0.0024}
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
  actual_reference=obs()['joints']
  differences={n:actual_reference[n]-v for n,v in expected.items()}
  max_change=max(map(abs,differences.values()))
  if max_change>=.012:
      log('reference_mismatch',deltas={n:d for n,d in differences.items() if abs(d)>.004})
  assert max_change<.012,'reference changed'
  capture('premotion')
  enable_session(r,protect)
  start=obs()['joints']
  log('verified_start',joints=start)
  assert max(abs(start[n]-v) for n,v in expected.items())<.012,'pose changed at activation'
  side=plan.get('side','left')
  assert side in ('left','right')
  names=[side+'_arm_joint'+str(i) for i in range(1,7)]
  arm=r.left_arm if side=='left' else r.right_arm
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
          def smooth_rows():
              import bisect,math
              distances=[0.]
              for a,b in zip(nodes,nodes[1:]):
                  distances.append(distances[-1]+max(abs(x-y) for x,y in zip(a,b)))
              count=max(40,math.ceil(distances[-1]*1.875/plan.get('rate_step_rad',.002)))
              for i in range(1,count+1):
                  x=i/count
                  distance=distances[-1]*x**3*(10-15*x+6*x*x)
                  k=min(len(nodes)-2,max(0,bisect.bisect_right(distances,distance)-1))
                  size=distances[k+1]-distances[k]
                  f=(distance-distances[k])/size if size else 1.
                  yield k,i,[a+f*(b-a) for a,b in zip(nodes[k],nodes[k+1])]
          if plan.get('continuous'):
              path=smooth_rows()
          else:
              def segment_rows():
                  for segment,(a,b) in enumerate(zip(nodes,nodes[1:])):
                      delta=[x-y for x,y in zip(b,a)]
                      steps=max(8,int(max(map(abs,delta))/.0015)+1)
                      for i in range(1,steps+1):
                          x=i/steps
                          u=x**3*(10-15*x+6*x*x)
                          yield segment,i,[v+u*d for v,d in zip(a,delta)]
              path=segment_rows()
          for segment,i,row in path:
                  tick=time.monotonic()
                  guard()
                  reply=arm.set_joint_positions(JointPositions(positions=row),timeout=.6)
                  assert reply.is_success,'joint command refused'
                  if i%4==0:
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
