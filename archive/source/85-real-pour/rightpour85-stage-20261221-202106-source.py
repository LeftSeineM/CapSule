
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
 take='rightpour85-stage-20261221-202106'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.04966259002685547, 'left_arm_joint2': 1.8436269760131836, 'left_arm_joint3': -0.3775453567504883, 'left_arm_joint4': -1.1110477447509766, 'left_arm_joint5': 0.053978919982910156, 'left_arm_joint6': -0.01316070556640625, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4009380340576172, 'right_arm_joint2': 0.022049903869628906, 'right_arm_joint3': -0.020516395568847656, 'right_arm_joint4': 0.12378883361816406, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}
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
  plan={'op': 'move', 'stage': 'left_level_forward', 'nodes': [[-0.04966259002685547, 1.8436269760131836, -0.3775453567504883, -1.1110477447509766, 0.053978919982910156, -0.01316070556640625], [-0.05200359869757846, 1.8485927968265783, -0.38608344704881603, -1.1074306067164894, 0.0561739128423888, -0.013975776971725503], [-0.05430956826384179, 1.85355127562639, -0.3946428866177654, -1.1037836913766514, 0.05833601568252786, -0.01477884547569019], [-0.05658125557244766, 1.8585030414424992, -0.40322372749285335, -1.1001076382830657, 0.06046593838845193, -0.015570173262634232], [-0.058819396548562185, 1.8634487014233612, -0.4118260314595501, -1.0964030524349289, 0.06256437127808175, -0.016350014965190684], [-0.06102470688663923, 1.868388842158983, -0.4204498698475741, -1.092670505950838, 0.06463198574471446, -0.017118617933209516], [-0.0631978827152962, 1.8733240309236112, -0.4290953233421339, -1.088910539635755, 0.06666943487561244, -0.017876222491280232], [-0.06533960123739271, 1.8782548168441884, -0.4377624818113696, -1.0851236644503937, 0.06867735404773945, -0.018623062185480637], [-0.06745052134616128, 1.8831817319996957, -0.446451444149398, -1.0813103628890497, 0.07065636150140624, -0.019359364019817884], [-0.06953128421842401, 1.888105292456558, -0.4551623181340625, -1.0774710902724263, 0.07260705889276638, -0.020085348682874437], [-0.0715825138858506, 1.8930259992444656, -0.46389522029875235, -1.0736062759607943, 0.07453003182603558, -0.020801230765135806], [-0.07360481778516849, 1.89794433927704, -0.4726502758178484, -1.069716324492651, 0.07642585036625688, -0.021507218967447464], [-0.07559878728809778, 1.9028607862211178, -0.4814276184052648, -1.0658016166535853, 0.07829506953332292, -0.0222035163009926], [-0.07756499821190935, 1.9077758013184565, -0.4902273902252885, -1.0618625104801749, 0.08013822977806619, -0.022890320279210126], [-0.07950401131136649, 1.9126898341628913, -0.49904974181578554, -1.0578993422022234, 0.08195585744112516, -0.023567823102028318], [-0.08141637275280454, 1.9176033234364454, -0.5078948320228771, -1.0539124271279834, 0.083748465195261, -0.024236211832762197], [-0.08330261457102409, 1.9225166976071237, -0.5167628279470484, -1.049902060475327, 0.08551655247175431, -0.024895668568003734], [-0.08516325510978418, 1.9274303755909339, -0.52565390490023, -1.0458685181522354, 0.08726060587159726, -0.025546370600855482], [-0.08699879944643141, 1.9323447673807186, -0.5345682463734938, -1.0418120574895966, 0.08898109956197262, -0.026188490577770368], [-0.08880973980138465, 1.9372602746444625, -0.5435060440154708, -1.03773291792926, 0.09067849565868358, -0.026822196649313318], [-0.09059655593305999, 1.9421772912945339, -0.5524674976205437, -1.0336313216697677, 0.09235324459506518, -0.02744765261511618]], 'target_q': [-0.09059655593305999, 1.9421772912945339, -0.5524674976205437, -1.0336313216697677, 0.09235324459506518, -0.02744765261511618], 'goal': [0.7366401115776487, 0.24, 0.7874910286566197], 'start': {'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.04966259002685547, 'left_arm_joint2': 1.8436269760131836, 'left_arm_joint3': -0.3775453567504883, 'left_arm_joint4': -1.1110477447509766, 'left_arm_joint5': 0.053978919982910156, 'left_arm_joint6': -0.01316070556640625, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4009380340576172, 'right_arm_joint2': 0.022049903869628906, 'right_arm_joint3': -0.020516395568847656, 'right_arm_joint4': 0.12378883361816406, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}, 'source': 'postdocker85-20261221-201820', 'distances_m': {'left_arm_link1/head_yaw_link': 0.3055321702050981, 'left_arm_link1/head_pitch_link': 0.3304246676433156, 'left_arm_link1/right_arm_link1': 0.4323278736923552, 'left_arm_link1/right_arm_link2': 0.40022140335967693, 'left_arm_link1/right_arm_link3': 0.3927161265686048, 'left_arm_link1/right_arm_link4': 0.4396535901247883, 'left_arm_link1/right_arm_link5': 0.48395590421179596, 'left_arm_link1/right_arm_link6': 0.5185499509975988, 'left_arm_link1/right_arm_gripper_base_link': 0.5088522990875134, 'left_arm_link1/right_arm_gripper_left_link': 0.5307720070719791, 'left_arm_link1/right_arm_gripper_right_link': 0.5731636075581744, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5670320063605087, 'left_arm_link2/lift_link': 0.01934443303909198, 'left_arm_link2/head_yaw_link': 0.22372516842606083, 'left_arm_link2/head_pitch_link': 0.20984804177021985, 'left_arm_link2/right_arm_link1': 0.4399662675617429, 'left_arm_link2/right_arm_link2': 0.41464356903740385, 'left_arm_link2/right_arm_link3': 0.40708074560411056, 'left_arm_link2/right_arm_link4': 0.4444505898998842, 'left_arm_link2/right_arm_link5': 0.48537922698093067, 'left_arm_link2/right_arm_link6': 0.5188235359640553, 'left_arm_link2/right_arm_gripper_base_link': 0.5112234552102828, 'left_arm_link2/right_arm_gripper_left_link': 0.5295723001255315, 'left_arm_link2/right_arm_gripper_right_link': 0.5737897939893578, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.560288166446055, 'left_arm_link3/lift_link': 0.13147029309500424, 'left_arm_link3/head_yaw_link': 0.22005095601433128, 'left_arm_link3/head_pitch_link': 0.20794895473953842, 'left_arm_link3/left_arm_link1': 0.11379050653239763, 'left_arm_link3/right_arm_link1': 0.47204895789521745, 'left_arm_link3/right_arm_link2': 0.4782382994088791, 'left_arm_link3/right_arm_link3': 0.45885994665755936, 'left_arm_link3/right_arm_link4': 0.45809592024274004, 'left_arm_link3/right_arm_link5': 0.4869927021935039, 'left_arm_link3/right_arm_link6': 0.5145862003230502, 'left_arm_link3/right_arm_gripper_base_link': 0.5017141453520169, 'left_arm_link3/right_arm_gripper_left_link': 0.5077120603908777, 'left_arm_link3/right_arm_gripper_right_link': 0.558220428790455, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.540042231946511, 'left_arm_link4/lift_link': 0.13607000637187233, 'left_arm_link4/head_yaw_link': 0.3610009700938543, 'left_arm_link4/head_pitch_link': 0.3817911391817758, 'left_arm_link4/left_arm_link1': 0.1161506773521528, 'left_arm_link4/left_arm_link2': 0.10409059504333791, 'left_arm_link4/right_arm_link1': 0.46749728189753975, 'left_arm_link4/right_arm_link2': 0.4734975525700773, 'left_arm_link4/right_arm_link3': 0.4766565640397752, 'left_arm_link4/right_arm_link4': 0.4699173132311101, 'left_arm_link4/right_arm_link5': 0.4932691056572786, 'left_arm_link4/right_arm_link6': 0.5120822757481771, 'left_arm_link4/right_arm_gripper_base_link': 0.49876379488475364, 'left_arm_link4/right_arm_gripper_left_link': 0.505118028631757, 'left_arm_link4/right_arm_gripper_right_link': 0.5554938142126227, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5381545880546824, 'left_arm_link5/lift_link': 0.18052967429136044, 'left_arm_link5/head_yaw_link': 0.4180297689110358, 'left_arm_link5/head_pitch_link': 0.4346613610493239, 'left_arm_link5/left_arm_link1': 0.19188056140589613, 'left_arm_link5/left_arm_link2': 0.17696501215816168, 'left_arm_link5/left_arm_link3': 0.020816956853557462, 'left_arm_link5/right_arm_link1': 0.4996602324784669, 'left_arm_link5/right_arm_link2': 0.5041660001687358, 'left_arm_link5/right_arm_link3': 0.5157165424556737, 'left_arm_link5/right_arm_link4': 0.5050555907613462, 'left_arm_link5/right_arm_link5': 0.5216707910491726, 'left_arm_link5/right_arm_link6': 0.5337653942435324, 'left_arm_link5/right_arm_gripper_base_link': 0.5099784708950709, 'left_arm_link5/right_arm_gripper_left_link': 0.5160699078465911, 'left_arm_link5/right_arm_gripper_right_link': 0.5684255566438016, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5483882900546803, 'left_arm_link6/lift_link': 0.2330003444782318, 'left_arm_link6/head_yaw_link': 0.488298100201021, 'left_arm_link6/head_pitch_link': 0.5110421619605078, 'left_arm_link6/left_arm_link1': 0.24722291265182306, 'left_arm_link6/left_arm_link2': 0.2366271694306963, 'left_arm_link6/left_arm_link3': 0.09001180096519813, 'left_arm_link6/left_arm_link4': 0.029238203811986378, 'left_arm_link6/right_arm_link1': 0.5325929087342686, 'left_arm_link6/right_arm_link2': 0.5382064328928141, 'left_arm_link6/right_arm_link3': 0.5539628544504599, 'left_arm_link6/right_arm_link4': 0.5417034032124094, 'left_arm_link6/right_arm_link5': 0.5546851576664829, 'left_arm_link6/right_arm_link6': 0.5657759305765976, 'left_arm_link6/right_arm_gripper_base_link': 0.5372278493251815, 'left_arm_link6/right_arm_gripper_left_link': 0.5435498168746545, 'left_arm_link6/right_arm_gripper_right_link': 0.5949653823209382, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5750063232063023, 'left_arm_gripper_base_link/lift_link': 0.23270223155010722, 'left_arm_gripper_base_link/head_yaw_link': 0.48682701190219113, 'left_arm_gripper_base_link/head_pitch_link': 0.5098533357791366, 'left_arm_gripper_base_link/left_arm_link1': 0.24767214801145432, 'left_arm_gripper_base_link/left_arm_link2': 0.2384054992446061, 'left_arm_gripper_base_link/left_arm_link3': 0.09375333001162078, 'left_arm_gripper_base_link/left_arm_link4': 0.020458178486339382, 'left_arm_gripper_base_link/left_arm_link5': 0.001781227577477587, 'left_arm_gripper_base_link/right_arm_link1': 0.522699741574983, 'left_arm_gripper_base_link/right_arm_link2': 0.5286654017472991, 'left_arm_gripper_base_link/right_arm_link3': 0.5472434338251052, 'left_arm_gripper_base_link/right_arm_link4': 0.5345412478500392, 'left_arm_gripper_base_link/right_arm_link5': 0.5465190359297808, 'left_arm_gripper_base_link/right_arm_link6': 0.5574546381153013, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5283660144110491, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5348459998929055, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5855839549291223, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5660648489189608, 'left_arm_gripper_left_link/lift_link': 0.28548614116798504, 'left_arm_gripper_left_link/head_yaw_link': 0.5555467208379773, 'left_arm_gripper_left_link/head_pitch_link': 0.5781808547842422, 'left_arm_gripper_left_link/left_arm_link1': 0.29951965160043226, 'left_arm_gripper_left_link/left_arm_link2': 0.2903822144382723, 'left_arm_gripper_left_link/left_arm_link3': 0.14502064071573784, 'left_arm_gripper_left_link/left_arm_link4': 0.08363216154693232, 'left_arm_gripper_left_link/left_arm_link5': 0.05500165485648909, 'left_arm_gripper_left_link/right_arm_link1': 0.583707217160516, 'left_arm_gripper_left_link/right_arm_link2': 0.5903581476472196, 'left_arm_gripper_left_link/right_arm_link3': 0.6101654020692994, 'left_arm_gripper_left_link/right_arm_link4': 0.5966185369668197, 'left_arm_gripper_left_link/right_arm_link5': 0.6044946963061002, 'left_arm_gripper_left_link/right_arm_link6': 0.6149779141037405, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.5836846832502077, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.5904003097143633, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6383923150382396, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.6210354081786063, 'left_arm_gripper_right_link/lift_link': 0.2872649513979613, 'left_arm_gripper_right_link/head_yaw_link': 0.5349562992044224, 'left_arm_gripper_right_link/head_pitch_link': 0.5600846884197159, 'left_arm_gripper_right_link/left_arm_link1': 0.30264880993276494, 'left_arm_gripper_right_link/left_arm_link2': 0.2931367615796621, 'left_arm_gripper_right_link/left_arm_link3': 0.14872364033759178, 'left_arm_gripper_right_link/left_arm_link4': 0.0831161653341292, 'left_arm_gripper_right_link/left_arm_link5': 0.055037411006267405, 'left_arm_gripper_right_link/right_arm_link1': 0.547047723678921, 'left_arm_gripper_right_link/right_arm_link2': 0.55401379142198, 'left_arm_gripper_right_link/right_arm_link3': 0.5745452851157605, 'left_arm_gripper_right_link/right_arm_link4': 0.5605472574741637, 'left_arm_gripper_right_link/right_arm_link5': 0.566789820883708, 'left_arm_gripper_right_link/right_arm_link6': 0.5771531157243047, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5451051287453732, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5518804428786152, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.5995808711430763, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5826446656906243, 'left_arm_gripper_camera_base_link/lift_link': 0.3164761408324567, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.5567920510918478, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.5788559449780853, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.3273112048147995, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.3176198516639538, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.16522742597282808, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.08406551516454679, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182166376714645, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.5812239272177654, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.5885688650697938, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.6071752820381784, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.5930530052219437, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.595742295847626, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.6060435279771992, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.5720297698672692, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.5784002507206462, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6257343854777095, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.6081699489529218, 'table': 0.026700090859921755, 'bottle_depth': 0.030940405558290092}, 'fk_chain': [{'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'chassis_base_joint'}, {'local': [[1.0, 0.0, 0.0, -0.0385], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.7800001525878906], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'lift_joint'}, {'local': [[1.0, 0.0, 0.0, 0.2305], [0.0, 1.0, 0.0, 0.266], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_frame_joint'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_connector'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0613], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint1'}, {'local': [[1.0, 0.0, 0.0, 0.025], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0542], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint2'}, {'local': [[1.0, 0.0, 0.0, -0.26], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint3'}, {'local': [[1.0, 0.0, 0.0, 0.2315], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.075], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint4'}, {'local': [[1.0, 0.0, 0.0, 0.0825], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.085], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint5'}, {'local': [[1.0, 0.0, 0.0, 0.0395], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, -0.0945], [0.0, 0.0, 0.0, 1.0]], 'axis': [1.0, 0.0, 0.0], 'joint': 'left_arm_joint6'}, {'local': [[1.0, 8.673617379884035e-19, -9.337691210531407e-18, 0.0], [-1.734723475976807e-18, 1.0, -8.673617379884035e-19, 1.3010426069826053e-18], [-2.0857339293189892e-17, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_gripper_connector'}], 'tip_offset': [0.217, 0.0, -0.01], 'measured_start_tcp': [0.6966401115776487, 0.2546420207345486, 0.7874910286566197]}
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
