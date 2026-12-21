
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
 take='rightpour85-stage-20261221-201701'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.04966259002685547, 'left_arm_joint2': 1.8405590057373047, 'left_arm_joint3': -0.38291454315185547, 'left_arm_joint4': -1.132791519165039, 'left_arm_joint5': 0.053978919982910156, 'left_arm_joint6': -0.01316070556640625, 'lift_joint': 0.42000000000000004, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4009380340576172, 'right_arm_joint2': 0.020133018493652344, 'right_arm_joint3': -0.020133018493652344, 'right_arm_joint4': 0.12302589416503906, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00054931640625}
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
  plan={'op': 'move', 'stage': 'left_align_near_bottle', 'nodes': [[-0.04966259002685547, 1.8405590057373047, -0.38291454315185547, -1.132791519165039, 0.053978919982910156, -0.01316070556640625], [-0.05191888422172703, 1.8469085161965713, -0.39235857189578754, -1.131047820997773, 0.05579290310610696, -0.013943214679661186], [-0.054137074705626696, 1.8532312740435268, -0.401832417158624, -1.1292474989215346, 0.057572793984399934, -0.014708277349198043], [-0.056318087802953866, 1.8595287903863125, -0.4113361206591715, -1.1273920720093351, 0.059319411237330824, -0.015456327095159482], [-0.05846282079584278, 1.865802515582592, -0.42086974230074004, -1.1254829771092443, 0.06103354791039801, -0.016187783595716824], [-0.06057214302335199, 1.8720538429085383, -0.4304333596589372, -1.1235215732232002, 0.06271597243716896, -0.016903053232763674], [-0.06264689693259756, 1.8782841119944735, -0.4400270675145065, -1.121509145594715, 0.06436742955975992, -0.017602529612144265], [-0.0646878990841901, 1.884494612045061, -0.449650977429178, -1.1194469095266746, 0.06598864120969804, -0.018286594059779514], [-0.0666959411141858, 1.8906865848595025, -0.45930521736141605, -1.1173360139484487, 0.06758030735104747, -0.018955616094969385], [-0.0686717906546963, 1.8968612276667578, -0.46898993132020095, -1.115177544749948, 0.06914310678764007, -0.01960995388209596], [-0.07061619221503859, 1.9030196957893688, -0.47870527905486826, -1.1129725278988343, 0.07067769793600416, -0.02024995466182755], [-0.0725298680254666, 1.9091631051482383, -0.4884514357790592, -1.1107219323558366, 0.07218471956576099, -0.020875955162940045], [-0.07441351884515232, 1.9152925346201617, -0.4982285919272617, -1.1084266728020191, 0.07366479150890429, -0.021488281995723963], [-0.07626782473616502, 1.9214090282582845, -0.5080369529423603, -1.1060876121903205, 0.07511851533946932, -0.022087252027941137], [-0.07809344580507181, 1.9275135973860564, -0.5178767390929299, -1.1037055641336606, 0.07654647502499143, -0.02267317274422584], [-0.07989102291363792, 1.9336072225730787, -0.5277481853189719, -1.1012812951398478, 0.07794923755102054, -0.023246342589758887], [-0.08166117836010901, 1.9396908555018746, -0.5376515411051213, -1.098815526703611, 0.07932735351996732, -0.023807051299015898], [-0.08340451653244828, 1.9457654207330524, -0.5475870703803599, -1.0963089372647041, 0.08068135772547674, -0.024355580210338516], [-0.08512162453481069, 1.9518318173760694, -0.5575550514431376, -1.0937621640406494, 0.08201176970342149, -0.024892202567028628], [-0.08681307278849572, 1.9578909206728412, -0.5675557769116086, -1.0911758047421, 0.08331909426059568, -0.025417183805630357], [-0.08847941560857156, 1.9639435834998, -0.5775895536977936, -1.088550419177898, 0.08460382198213973, -0.025930781832035146]], 'target_q': [-0.08847941560857156, 1.9639435834998, -0.5775895536977936, -1.088550419177898, 0.08460382198213973, -0.025930781832035146], 'goal': [0.75, 0.238, 0.804], 'start': {'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.04966259002685547, 'left_arm_joint2': 1.8405590057373047, 'left_arm_joint3': -0.38291454315185547, 'left_arm_joint4': -1.132791519165039, 'left_arm_joint5': 0.053978919982910156, 'left_arm_joint6': -0.01316070556640625, 'lift_joint': 0.42000000000000004, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4009380340576172, 'right_arm_joint2': 0.020133018493652344, 'right_arm_joint3': -0.020133018493652344, 'right_arm_joint4': 0.12302589416503906, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00054931640625}, 'source': 'rightpour85-stage-20261221-201553', 'distances_m': {'left_arm_link1/head_yaw_link': 0.3055723381317427, 'left_arm_link1/head_pitch_link': 0.33046296141987525, 'left_arm_link1/right_arm_link1': 0.4323934065936531, 'left_arm_link1/right_arm_link2': 0.4001790424086452, 'left_arm_link1/right_arm_link3': 0.39267577123912745, 'left_arm_link1/right_arm_link4': 0.43965819169929116, 'left_arm_link1/right_arm_link5': 0.48399354180798865, 'left_arm_link1/right_arm_link6': 0.5186114848095981, 'left_arm_link1/right_arm_gripper_base_link': 0.5089349658009327, 'left_arm_link1/right_arm_gripper_left_link': 0.5308446970164786, 'left_arm_link1/right_arm_gripper_right_link': 0.5732425513176491, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5670764135940505, 'left_arm_link2/lift_link': 0.019352060719285632, 'left_arm_link2/head_yaw_link': 0.22332260151945577, 'left_arm_link2/head_pitch_link': 0.2093870758011167, 'left_arm_link2/right_arm_link1': 0.4400286390278553, 'left_arm_link2/right_arm_link2': 0.41463345163695814, 'left_arm_link2/right_arm_link3': 0.40705665497874705, 'left_arm_link2/right_arm_link4': 0.44446559545597536, 'left_arm_link2/right_arm_link5': 0.4853799629738004, 'left_arm_link2/right_arm_link6': 0.5185869623661719, 'left_arm_link2/right_arm_gripper_base_link': 0.5109376240282083, 'left_arm_link2/right_arm_gripper_left_link': 0.5290012609653199, 'left_arm_link2/right_arm_gripper_right_link': 0.5733781371211085, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5595926925961815, 'left_arm_link3/lift_link': 0.13298444204703747, 'left_arm_link3/head_yaw_link': 0.21961544914322387, 'left_arm_link3/head_pitch_link': 0.2074462850167721, 'left_arm_link3/left_arm_link1': 0.11505565870297878, 'left_arm_link3/right_arm_link1': 0.47240843023046, 'left_arm_link3/right_arm_link2': 0.47854253690539483, 'left_arm_link3/right_arm_link3': 0.4587628116952355, 'left_arm_link3/right_arm_link4': 0.45854373227201384, 'left_arm_link3/right_arm_link5': 0.48731213108811555, 'left_arm_link3/right_arm_link6': 0.5155822299414382, 'left_arm_link3/right_arm_gripper_base_link': 0.5021910886221868, 'left_arm_link3/right_arm_gripper_left_link': 0.5081386506936536, 'left_arm_link3/right_arm_gripper_right_link': 0.558813993819109, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5404566447730481, 'left_arm_link4/lift_link': 0.13757983663337753, 'left_arm_link4/head_yaw_link': 0.3610128435321963, 'left_arm_link4/head_pitch_link': 0.3817148220375767, 'left_arm_link4/left_arm_link1': 0.11742796034256495, 'left_arm_link4/left_arm_link2': 0.10509032482289107, 'left_arm_link4/right_arm_link1': 0.4678618218371252, 'left_arm_link4/right_arm_link2': 0.4738197535310259, 'left_arm_link4/right_arm_link3': 0.4769069484749527, 'left_arm_link4/right_arm_link4': 0.47018396729410394, 'left_arm_link4/right_arm_link5': 0.49391510401589, 'left_arm_link4/right_arm_link6': 0.5132113604510319, 'left_arm_link4/right_arm_gripper_base_link': 0.4992260675003617, 'left_arm_link4/right_arm_gripper_left_link': 0.5055897268056943, 'left_arm_link4/right_arm_gripper_right_link': 0.5560273015221535, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.538703524710796, 'left_arm_link5/lift_link': 0.18384051931803339, 'left_arm_link5/head_yaw_link': 0.4160854999943148, 'left_arm_link5/head_pitch_link': 0.4324122538007701, 'left_arm_link5/left_arm_link1': 0.19423402220109953, 'left_arm_link5/left_arm_link2': 0.1775404531083827, 'left_arm_link5/left_arm_link3': 0.02085219797906927, 'left_arm_link5/right_arm_link1': 0.5003253807074398, 'left_arm_link5/right_arm_link2': 0.5048447212952532, 'left_arm_link5/right_arm_link3': 0.5160928182179206, 'left_arm_link5/right_arm_link4': 0.505440435797781, 'left_arm_link5/right_arm_link5': 0.5219172989873136, 'left_arm_link5/right_arm_link6': 0.5356183635816117, 'left_arm_link5/right_arm_gripper_base_link': 0.5117389288791201, 'left_arm_link5/right_arm_gripper_left_link': 0.5177256956271058, 'left_arm_link5/right_arm_gripper_right_link': 0.570230924706146, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5496683804851628, 'left_arm_link6/lift_link': 0.23660922771844994, 'left_arm_link6/head_yaw_link': 0.48736004322042886, 'left_arm_link6/head_pitch_link': 0.5098099877294948, 'left_arm_link6/left_arm_link1': 0.2496300984997302, 'left_arm_link6/left_arm_link2': 0.23915313013292794, 'left_arm_link6/left_arm_link3': 0.09016986886487975, 'left_arm_link6/left_arm_link4': 0.029238372660252004, 'left_arm_link6/right_arm_link1': 0.5335553152080327, 'left_arm_link6/right_arm_link2': 0.5391879332765498, 'left_arm_link6/right_arm_link3': 0.5544474676949791, 'left_arm_link6/right_arm_link4': 0.5422113440003692, 'left_arm_link6/right_arm_link5': 0.5548810715695488, 'left_arm_link6/right_arm_link6': 0.5659690549760936, 'left_arm_link6/right_arm_gripper_base_link': 0.5391818978718461, 'left_arm_link6/right_arm_gripper_left_link': 0.5453987404235353, 'left_arm_link6/right_arm_gripper_right_link': 0.5965351846388088, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5763138153883294, 'left_arm_gripper_base_link/lift_link': 0.23646963815262517, 'left_arm_gripper_base_link/head_yaw_link': 0.4857584398032551, 'left_arm_gripper_base_link/head_pitch_link': 0.508442372870316, 'left_arm_gripper_base_link/left_arm_link1': 0.2503559929913743, 'left_arm_gripper_base_link/left_arm_link2': 0.24106706851198223, 'left_arm_gripper_base_link/left_arm_link3': 0.09403577362257842, 'left_arm_gripper_base_link/left_arm_link4': 0.020458178486339473, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774776007, 'left_arm_gripper_base_link/right_arm_link1': 0.5238351812488045, 'left_arm_gripper_base_link/right_arm_link2': 0.5297912973642137, 'left_arm_gripper_base_link/right_arm_link3': 0.5477864360052058, 'left_arm_gripper_base_link/right_arm_link4': 0.5351347557461638, 'left_arm_gripper_base_link/right_arm_link5': 0.5467006263920463, 'left_arm_gripper_base_link/right_arm_link6': 0.557653608699973, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5302470973404537, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5365628512475981, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.58718782406628, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5673808299683805, 'left_arm_gripper_left_link/lift_link': 0.2893731735445462, 'left_arm_gripper_left_link/head_yaw_link': 0.5545620577554302, 'left_arm_gripper_left_link/head_pitch_link': 0.5768954793195797, 'left_arm_gripper_left_link/left_arm_link1': 0.3021304549113446, 'left_arm_gripper_left_link/left_arm_link2': 0.2929273242599461, 'left_arm_gripper_left_link/left_arm_link3': 0.14519847795067772, 'left_arm_gripper_left_link/left_arm_link4': 0.08363216154693255, 'left_arm_gripper_left_link/left_arm_link5': 0.055001654856489154, 'left_arm_gripper_left_link/right_arm_link1': 0.5849479040156436, 'left_arm_gripper_left_link/right_arm_link2': 0.5916024626434062, 'left_arm_gripper_left_link/right_arm_link3': 0.6107463706980921, 'left_arm_gripper_left_link/right_arm_link4': 0.5972609381563107, 'left_arm_gripper_left_link/right_arm_link5': 0.6047055831103421, 'left_arm_gripper_left_link/right_arm_link6': 0.6152143176810434, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.5841203431806948, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.5907673010195034, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6400371320854853, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.6219897072654406, 'left_arm_gripper_right_link/lift_link': 0.2911732183494604, 'left_arm_gripper_right_link/head_yaw_link': 0.5339202850995771, 'left_arm_gripper_right_link/head_pitch_link': 0.558743354097996, 'left_arm_gripper_right_link/left_arm_link1': 0.30520732293808195, 'left_arm_gripper_right_link/left_arm_link2': 0.29572238654607896, 'left_arm_gripper_right_link/left_arm_link3': 0.14872313120221353, 'left_arm_gripper_right_link/left_arm_link4': 0.08311823452600121, 'left_arm_gripper_right_link/left_arm_link5': 0.05503741100626737, 'left_arm_gripper_right_link/right_arm_link1': 0.5483288675530283, 'left_arm_gripper_right_link/right_arm_link2': 0.5552902947671666, 'left_arm_gripper_right_link/right_arm_link3': 0.5751515589517204, 'left_arm_gripper_right_link/right_arm_link4': 0.5612177852492749, 'left_arm_gripper_right_link/right_arm_link5': 0.567010614546938, 'left_arm_gripper_right_link/right_arm_link6': 0.577400172342556, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.545402545781754, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5520862704025254, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.6011675033621222, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5833955912142677, 'left_arm_gripper_camera_base_link/lift_link': 0.32007777083572153, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.5552796718357278, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.5769310076402825, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.3295530317328056, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.3198868769735212, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.16543521654229731, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.08406551516454688, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182166376714644, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.5824374877450463, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.5898024810934044, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.6076778005234104, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.5936283698958251, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.5959417604788766, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.6062882446240596, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.5723365939288423, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.5785618954678861, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6267217997551803, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.6080241441346763, 'table': 0.037123393790292725, 'bottle_depth': 0.02178198250240784}}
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
