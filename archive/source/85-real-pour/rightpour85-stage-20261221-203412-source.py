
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
 take='rightpour85-stage-20261221-203412'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.1025838851928711, 'left_arm_joint2': 1.9494695663452148, 'left_arm_joint3': -0.7878799438476562, 'left_arm_joint4': -0.7063016891479492, 'left_arm_joint5': 0.08754825592041016, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4005546569824219, 'right_arm_joint2': 0.03355598449707031, 'right_arm_joint3': -0.02128314971923828, 'right_arm_joint4': 0.12607765197753906, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}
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
  plan={'op': 'close', 'target_q': [-0.1025838851928711, 1.9494695663452148, -0.7878799438476562, -0.7063016891479492, 0.08754825592041016, -0.01735687255859375], 'start': {'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.1025838851928711, 'left_arm_joint2': 1.9494695663452148, 'left_arm_joint3': -0.7878799438476562, 'left_arm_joint4': -0.7063016891479492, 'left_arm_joint5': 0.08754825592041016, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4005546569824219, 'right_arm_joint2': 0.03355598449707031, 'right_arm_joint3': -0.02128314971923828, 'right_arm_joint4': 0.12607765197753906, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}, 'source': 'rightpour85-stage-20261221-203326', 'distances_m': {'left_arm_link1/head_yaw_link': 0.3052898588118079, 'left_arm_link1/head_pitch_link': 0.3302054331223851, 'left_arm_link1/right_arm_link1': 0.43196684822450665, 'left_arm_link1/right_arm_link2': 0.4012816608709453, 'left_arm_link1/right_arm_link3': 0.39378434382797645, 'left_arm_link1/right_arm_link4': 0.43965299304634275, 'left_arm_link1/right_arm_link5': 0.4837416527430053, 'left_arm_link1/right_arm_link6': 0.5182147465740601, 'left_arm_link1/right_arm_gripper_base_link': 0.5084067348926968, 'left_arm_link1/right_arm_gripper_left_link': 0.5303750262153547, 'left_arm_link1/right_arm_gripper_right_link': 0.5727353761210086, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5667815332806753, 'left_arm_link2/lift_link': 0.01932247865046656, 'left_arm_link2/head_yaw_link': 0.23371949505482667, 'left_arm_link2/head_pitch_link': 0.22225186990113388, 'left_arm_link2/right_arm_link1': 0.4396485562605978, 'left_arm_link2/right_arm_link2': 0.4147453975323908, 'left_arm_link2/right_arm_link3': 0.4072056611896936, 'left_arm_link2/right_arm_link4': 0.4442341553920834, 'left_arm_link2/right_arm_link5': 0.484620516253736, 'left_arm_link2/right_arm_link6': 0.518030018999031, 'left_arm_link2/right_arm_gripper_base_link': 0.5104250204125488, 'left_arm_link2/right_arm_gripper_left_link': 0.5287425920368715, 'left_arm_link2/right_arm_gripper_right_link': 0.5729795614322574, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.559476253907163, 'left_arm_link3/lift_link': 0.18935102183654048, 'left_arm_link3/head_yaw_link': 0.23012349124386494, 'left_arm_link3/head_pitch_link': 0.22103175942602063, 'left_arm_link3/left_arm_link1': 0.19532422875797795, 'left_arm_link3/right_arm_link1': 0.4843267554402587, 'left_arm_link3/right_arm_link2': 0.4824506107778234, 'left_arm_link3/right_arm_link3': 0.4592063585235141, 'left_arm_link3/right_arm_link4': 0.45687053801513866, 'left_arm_link3/right_arm_link5': 0.48681781106371086, 'left_arm_link3/right_arm_link6': 0.5177909367283303, 'left_arm_link3/right_arm_gripper_base_link': 0.501745786625428, 'left_arm_link3/right_arm_gripper_left_link': 0.5077102351143814, 'left_arm_link3/right_arm_gripper_right_link': 0.5589574208260563, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5379856513060143, 'left_arm_link4/lift_link': 0.2262036770396984, 'left_arm_link4/head_yaw_link': 0.39104946452934436, 'left_arm_link4/head_pitch_link': 0.4109902914116569, 'left_arm_link4/left_arm_link1': 0.20874255588442522, 'left_arm_link4/left_arm_link2': 0.16602202190745216, 'left_arm_link4/right_arm_link1': 0.4839873631022945, 'left_arm_link4/right_arm_link2': 0.4895961761340973, 'left_arm_link4/right_arm_link3': 0.4948407558823112, 'left_arm_link4/right_arm_link4': 0.4854125949200458, 'left_arm_link4/right_arm_link5': 0.4994419076232878, 'left_arm_link4/right_arm_link6': 0.5150579971355783, 'left_arm_link4/right_arm_gripper_base_link': 0.49777745685469454, 'left_arm_link4/right_arm_gripper_left_link': 0.5033128607986094, 'left_arm_link4/right_arm_gripper_right_link': 0.5549224336026789, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5352004854074515, 'left_arm_link5/lift_link': 0.2666169748364782, 'left_arm_link5/head_yaw_link': 0.462986614829093, 'left_arm_link5/head_pitch_link': 0.4810179003508691, 'left_arm_link5/left_arm_link1': 0.2717864821093376, 'left_arm_link5/left_arm_link2': 0.2379907009564043, 'left_arm_link5/left_arm_link3': 0.020828327029898498, 'left_arm_link5/right_arm_link1': 0.5169907800179958, 'left_arm_link5/right_arm_link2': 0.5236059264246087, 'left_arm_link5/right_arm_link3': 0.5347129527675661, 'left_arm_link5/right_arm_link4': 0.5223539599054731, 'left_arm_link5/right_arm_link5': 0.5292450064593127, 'left_arm_link5/right_arm_link6': 0.5402866599547678, 'left_arm_link5/right_arm_gripper_base_link': 0.5131402696735694, 'left_arm_link5/right_arm_gripper_left_link': 0.5184480936818384, 'left_arm_link5/right_arm_gripper_right_link': 0.5716010992805647, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5480147911596154, 'left_arm_link6/lift_link': 0.3159109442106865, 'left_arm_link6/head_yaw_link': 0.5286993383646292, 'left_arm_link6/head_pitch_link': 0.5510761944227478, 'left_arm_link6/left_arm_link1': 0.3251389239257518, 'left_arm_link6/left_arm_link2': 0.3088562222722988, 'left_arm_link6/left_arm_link3': 0.0901096615881919, 'left_arm_link6/left_arm_link4': 0.029249477325229707, 'left_arm_link6/right_arm_link1': 0.5534314269173654, 'left_arm_link6/right_arm_link2': 0.5608350318467223, 'left_arm_link6/right_arm_link3': 0.5763493000254237, 'left_arm_link6/right_arm_link4': 0.562584336105145, 'left_arm_link6/right_arm_link5': 0.5641254580721349, 'left_arm_link6/right_arm_link6': 0.5746522711882535, 'left_arm_link6/right_arm_gripper_base_link': 0.5417009050135665, 'left_arm_link6/right_arm_gripper_left_link': 0.5474440985484904, 'left_arm_link6/right_arm_gripper_right_link': 0.596868174259658, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.575930477837483, 'left_arm_gripper_base_link/lift_link': 0.3131435598095687, 'left_arm_gripper_base_link/head_yaw_link': 0.5291056881673569, 'left_arm_gripper_base_link/head_pitch_link': 0.5518180773011128, 'left_arm_gripper_base_link/left_arm_link1': 0.3228658741400728, 'left_arm_gripper_base_link/left_arm_link2': 0.31165303799962835, 'left_arm_gripper_base_link/left_arm_link3': 0.09394750907224912, 'left_arm_gripper_base_link/left_arm_link4': 0.02048796660766879, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774777698, 'left_arm_gripper_base_link/right_arm_link1': 0.5428091237770483, 'left_arm_gripper_base_link/right_arm_link2': 0.5503667886116899, 'left_arm_gripper_base_link/right_arm_link3': 0.5683879586762102, 'left_arm_gripper_base_link/right_arm_link4': 0.5540976704870038, 'left_arm_gripper_base_link/right_arm_link5': 0.5554613270423799, 'left_arm_gripper_base_link/right_arm_link6': 0.5657730502260849, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5316622597447137, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5378717869583304, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5865275308340682, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5671988815028955, 'left_arm_gripper_left_link/lift_link': 0.3645321493459091, 'left_arm_gripper_left_link/head_yaw_link': 0.5951769047906275, 'left_arm_gripper_left_link/head_pitch_link': 0.6173101919033169, 'left_arm_gripper_left_link/left_arm_link1': 0.374963077998195, 'left_arm_gripper_left_link/left_arm_link2': 0.36241585153542727, 'left_arm_gripper_left_link/left_arm_link3': 0.14504011295756292, 'left_arm_gripper_left_link/left_arm_link4': 0.08363211028894124, 'left_arm_gripper_left_link/left_arm_link5': 0.055000024832075556, 'left_arm_gripper_left_link/right_arm_link1': 0.6066165463575871, 'left_arm_gripper_left_link/right_arm_link2': 0.6147682163106465, 'left_arm_gripper_left_link/right_arm_link3': 0.6342405656949623, 'left_arm_gripper_left_link/right_arm_link4': 0.6193814312369149, 'left_arm_gripper_left_link/right_arm_link5': 0.6170534994474374, 'left_arm_gripper_left_link/right_arm_link6': 0.6270799455460642, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.5893383459727092, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.595610656270124, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6399348721869264, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.6233229575226787, 'left_arm_gripper_right_link/lift_link': 0.3679086912284191, 'left_arm_gripper_right_link/head_yaw_link': 0.577343802434583, 'left_arm_gripper_right_link/head_pitch_link': 0.6017220503472388, 'left_arm_gripper_right_link/left_arm_link1': 0.37995639939843384, 'left_arm_gripper_right_link/left_arm_link2': 0.36683808025541054, 'left_arm_gripper_right_link/left_arm_link3': 0.14932293281471862, 'left_arm_gripper_right_link/left_arm_link4': 0.08319800751234227, 'left_arm_gripper_right_link/left_arm_link5': 0.05500007094005236, 'left_arm_gripper_right_link/right_arm_link1': 0.5700290930106572, 'left_arm_gripper_right_link/right_arm_link2': 0.5785103191904732, 'left_arm_gripper_right_link/right_arm_link3': 0.5988794668663349, 'left_arm_gripper_right_link/right_arm_link4': 0.5835026915454236, 'left_arm_gripper_right_link/right_arm_link5': 0.5786107732587826, 'left_arm_gripper_right_link/right_arm_link6': 0.5884724212730351, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5492473383951373, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.555534985532574, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.5980181531553775, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5827541693661547, 'left_arm_gripper_camera_base_link/lift_link': 0.3983291812051067, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.6034645218960201, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.6250309461814146, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.40681015434189666, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.38578206581733776, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.16536705387538447, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.084079758152498, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182268678388587, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.6097782155051784, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.6178567776491302, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.6373295704654808, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.6219869933761876, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.6141749217922813, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.6240578234162281, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.5829423938606515, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.5892588180303334, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6263615565941716, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.6141103647459375, 'table': 0.026448587125899703, 'bottle_depth': 0.023130640352567854}, 'grip_target': 0.5}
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
