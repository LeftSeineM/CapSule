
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
 take='rightpour85-stage-20261221-204631'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.4682607650756836, 'left_arm_joint1': -0.09376239776611328, 'left_arm_joint2': 1.9939546585083008, 'left_arm_joint3': -1.0524873733520508, 'left_arm_joint4': -0.4365987777709961, 'left_arm_joint5': 0.08564090728759766, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.4199996948242188, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.04544353485107422, 'right_arm_joint3': -0.022049903869628906, 'right_arm_joint4': 0.12874794006347656, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}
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
  plan={'op': 'move', 'stage': 'left_lift_held_bottle_clear', 'nodes': [[-0.09376239776611328, 1.9939546585083008, -1.0524873733520508, -0.4365987777709961, 0.08564090728759766, -0.01735687255859375], [-0.09388913864249487, 1.9857044859956974, -1.054280978395883, -0.42654973379598865, 0.08575183556791839, -0.017418402238582587], [-0.0940162216085997, 1.9775373570699641, -1.0562102596420901, -0.41644803606168357, 0.08586306293347488, -0.017480099173228642], [-0.09414364804708919, 1.9694546485645963, -1.0582750635709532, -0.40629521480751996, 0.08597459059126883, -0.01754196404489049], [-0.09427141934821631, 1.9614577148838879, -1.0604752289308677, -0.3960927855747204, 0.08608641975500984, -0.017603997539729327], [-0.09439953690964603, 1.9535478870528422, -1.0628105873612421, -0.3858422476332462, 0.08619855164486284, -0.017666200347606385], [-0.09452800213662005, 1.9457264718292437, -1.0652809640524536, -0.37554508243425255, 0.08631098748759873, -0.017728573162170726], [-0.09465681644196575, 1.9379947508848216, -1.0678861784385103, -0.3652027520983366, 0.08642372851659673, -0.01779111668085778], [-0.09478598124615355, 1.930353980054514, -1.070626044926331, -0.3548166979355946, 0.08653677597189899, -0.01785383160492073], [-0.09491549797734493, 1.9228053886570855, -1.0735003736564876, -0.3443883390055229, 0.08665013110024608, -0.017916718639453277], [-0.09504536807145783, 1.915350178885802, -1.0765089712977172, -0.3339190707131521, 0.08676379515513684, -0.0179797784934301], [-0.0951755929721695, 1.9079895252728098, -1.0796516418703803, -0.32341026344994966, 0.08687776939683549, -0.018043011879695647], [-0.09530617413107477, 1.9007245742259495, -1.0829281876039067, -0.31286326127316294, 0.08699205509249502, -0.018106419515053686], [-0.09543711300761785, 1.8935564436399073, -1.0863384098214286, -0.3022793806324006, 0.08710665351612329, -0.01817000212022874], [-0.09556841106920952, 1.886486222580777, -1.0898821098550668, -0.29165990913879636, 0.08722156594865407, -0.018233760419934183], [-0.09570006979129445, 1.8795149710459396, -1.0935590899887082, -0.28100610438210627, 0.0873367936780285, -0.018297695142895632], [-0.09583209065737665, 1.872643719797438, -1.0973691544294335, -0.2703191927929091, 0.08745233799920858, -0.018361807021863918], [-0.0959644751590413, 1.8658734702695532, -1.10131211030565, -0.2596003685516366, 0.0875682002141985, -0.018426096793632732], [-0.09609722479614914, 1.8592051945502102, -1.1053877686927602, -0.24885079254459566, 0.08768438163220661, -0.018490565199137183], [-0.09623034107668013, 1.8526398354352562, -1.1095959456635227, -0.2380715913677593, 0.08780088356952062, -0.01855521298336547], [-0.0963638255169783, 1.8461783065563795, -1.1139364633677262, -0.2272638563750815, 0.08791770734971502, -0.018620040895495172], [-0.09649767964171044, 1.8398214925781629, -1.118409151134021, -0.2164286427735962, 0.08803485430361169, -0.018685049688858556], [-0.09663190498391823, 1.8335702494690194, -1.12301384660022, -0.20556696876420014, 0.08815232576933027, -0.018750240120986875], [-0.09676650308520171, 1.8274254048400373, -1.1277503968686573, -0.19467981472496884, 0.08827012309244384, -0.018815612953683437], [-0.09690147549554455, 1.821387758352372, -1.1326186596874446, -0.18376812243730678, 0.08838824762583654, -0.018881168952955697], [-0.09703682377361064, 1.8154580821932615, -1.1376185046587324, -0.17283279435394247, 0.08850670072994084, -0.01894690888914299], [-0.09717254948666683, 1.8096371216172393, -1.1427498144724773, -0.16187469290595582, 0.08862548377270082, -0.019012833536900895], [-0.09730865421068172, 1.803925595553249, -1.1480124861689376, -0.15089463984777296, 0.08874459812962189, -0.019078943675231233], [-0.09744513953036152, 1.798324197274736, -1.153406432429526, -0.1398934156361201, 0.08886404518383538, -0.01914524008751271]], 'target_q': [-0.09744513953036152, 1.798324197274736, -1.153406432429526, -0.1398934156361201, 0.08886404518383538, -0.01914524008751271], 'goal': [0.7914608407215379, 0.23008040853889528, 0.8889721305976525], 'start': {'left_arm_gripper': 0.4682607650756836, 'left_arm_joint1': -0.09376239776611328, 'left_arm_joint2': 1.9939546585083008, 'left_arm_joint3': -1.0524873733520508, 'left_arm_joint4': -0.4365987777709961, 'left_arm_joint5': 0.08564090728759766, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.4199996948242188, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.04544353485107422, 'right_arm_joint3': -0.022049903869628906, 'right_arm_joint4': 0.12874794006347656, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}, 'source': 'rightpour85-stage-20261221-204137', 'distances_m': {'left_arm_link1/head_yaw_link': 0.3053932629039069, 'left_arm_link1/head_pitch_link': 0.33029902783912773, 'left_arm_link1/right_arm_link1': 0.4321296329295884, 'left_arm_link1/right_arm_link2': 0.4015372195383801, 'left_arm_link1/right_arm_link3': 0.3939975621734685, 'left_arm_link1/right_arm_link4': 0.44015886429213325, 'left_arm_link1/right_arm_link5': 0.4841991814092472, 'left_arm_link1/right_arm_link6': 0.5185345991278208, 'left_arm_link1/right_arm_gripper_base_link': 0.5086139770008227, 'left_arm_link1/right_arm_gripper_left_link': 0.5305268755836103, 'left_arm_link1/right_arm_gripper_right_link': 0.572914906124125, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5670741682269073, 'left_arm_link2/lift_link': 0.019272957323976922, 'left_arm_link2/head_yaw_link': 0.2153603399327346, 'left_arm_link2/head_pitch_link': 0.20048932945814904, 'left_arm_link2/right_arm_link1': 0.439749343991508, 'left_arm_link2/right_arm_link2': 0.41484399263887356, 'left_arm_link2/right_arm_link3': 0.4073066365169456, 'left_arm_link2/right_arm_link4': 0.44472057693952155, 'left_arm_link2/right_arm_link5': 0.4852832037761557, 'left_arm_link2/right_arm_link6': 0.5182215352640364, 'left_arm_link2/right_arm_gripper_base_link': 0.5105216105978673, 'left_arm_link2/right_arm_gripper_left_link': 0.5282865628119557, 'left_arm_link2/right_arm_gripper_right_link': 0.5728029282747561, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5590917790921561, 'left_arm_link3/lift_link': 0.17443349065138408, 'left_arm_link3/head_yaw_link': 0.21069609648622184, 'left_arm_link3/head_pitch_link': 0.19783641230825974, 'left_arm_link3/left_arm_link1': 0.1953156768744891, 'left_arm_link3/right_arm_link1': 0.4845552191498694, 'left_arm_link3/right_arm_link2': 0.4762024220641405, 'left_arm_link3/right_arm_link3': 0.45159323925654854, 'left_arm_link3/right_arm_link4': 0.4570557580339838, 'left_arm_link3/right_arm_link5': 0.4888586795085056, 'left_arm_link3/right_arm_link6': 0.5253830190241315, 'left_arm_link3/right_arm_gripper_base_link': 0.5100373463007577, 'left_arm_link3/right_arm_gripper_left_link': 0.517126918724516, 'left_arm_link3/right_arm_gripper_right_link': 0.5689853300592839, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5447226435803652, 'left_arm_link4/lift_link': 0.28417033708823136, 'left_arm_link4/head_yaw_link': 0.37558716274798243, 'left_arm_link4/head_pitch_link': 0.38465343146818526, 'left_arm_link4/left_arm_link1': 0.26292194104220856, 'left_arm_link4/left_arm_link2': 0.17935004677041305, 'left_arm_link4/right_arm_link1': 0.5066273642730332, 'left_arm_link4/right_arm_link2': 0.5135282874866588, 'left_arm_link4/right_arm_link3': 0.5131042575779832, 'left_arm_link4/right_arm_link4': 0.501865218584201, 'left_arm_link4/right_arm_link5': 0.511388570684555, 'left_arm_link4/right_arm_link6': 0.52887476588244, 'left_arm_link4/right_arm_gripper_base_link': 0.507005757415219, 'left_arm_link4/right_arm_gripper_left_link': 0.5126457166878619, 'left_arm_link4/right_arm_gripper_right_link': 0.5650984493049859, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5410456711734069, 'left_arm_link5/lift_link': 0.31737880431263477, 'left_arm_link5/head_yaw_link': 0.4517270252225461, 'left_arm_link5/head_pitch_link': 0.4624290104919618, 'left_arm_link5/left_arm_link1': 0.31491635898947634, 'left_arm_link5/left_arm_link2': 0.24901365697541508, 'left_arm_link5/left_arm_link3': 0.020821035069252057, 'left_arm_link5/right_arm_link1': 0.542494181839861, 'left_arm_link5/right_arm_link2': 0.5503035269771169, 'left_arm_link5/right_arm_link3': 0.5508623036891406, 'left_arm_link5/right_arm_link4': 0.537389962656895, 'left_arm_link5/right_arm_link5': 0.5413950562492525, 'left_arm_link5/right_arm_link6': 0.5560824285548709, 'left_arm_link5/right_arm_gripper_base_link': 0.5268918024721466, 'left_arm_link5/right_arm_gripper_left_link': 0.5324967130326538, 'left_arm_link5/right_arm_gripper_right_link': 0.582972415126079, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5567614048575042, 'left_arm_link6/lift_link': 0.3634507165552341, 'left_arm_link6/head_yaw_link': 0.5081248546062689, 'left_arm_link6/head_pitch_link': 0.5235531013543934, 'left_arm_link6/left_arm_link1': 0.3627731582070371, 'left_arm_link6/left_arm_link2': 0.3211444605260915, 'left_arm_link6/left_arm_link3': 0.09007863282859929, 'left_arm_link6/left_arm_link4': 0.029247480408564435, 'left_arm_link6/right_arm_link1': 0.5766205115551807, 'left_arm_link6/right_arm_link2': 0.5849559924996047, 'left_arm_link6/right_arm_link3': 0.5884989499277933, 'left_arm_link6/right_arm_link4': 0.5741991723591118, 'left_arm_link6/right_arm_link5': 0.575720062135252, 'left_arm_link6/right_arm_link6': 0.5866677526562656, 'left_arm_link6/right_arm_gripper_base_link': 0.554313056493266, 'left_arm_link6/right_arm_gripper_left_link': 0.5601506012498083, 'left_arm_link6/right_arm_gripper_right_link': 0.6078831225736198, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5818896874923228, 'left_arm_gripper_base_link/lift_link': 0.35932701988365956, 'left_arm_gripper_base_link/head_yaw_link': 0.5062770744433156, 'left_arm_gripper_base_link/head_pitch_link': 0.5235323250630982, 'left_arm_gripper_base_link/left_arm_link1': 0.35686276663352323, 'left_arm_gripper_base_link/left_arm_link2': 0.3242544208721903, 'left_arm_gripper_base_link/left_arm_link3': 0.09388314617694186, 'left_arm_gripper_base_link/left_arm_link4': 0.020486822481198062, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774774994, 'left_arm_gripper_base_link/right_arm_link1': 0.5632536758786211, 'left_arm_gripper_base_link/right_arm_link2': 0.571636382517459, 'left_arm_gripper_base_link/right_arm_link3': 0.5773201173674204, 'left_arm_gripper_base_link/right_arm_link4': 0.5630049152069183, 'left_arm_gripper_base_link/right_arm_link5': 0.5628412287864172, 'left_arm_gripper_base_link/right_arm_link6': 0.573694647650006, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5409776728082558, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5467966823979235, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5923106077947831, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5696771717342423, 'left_arm_gripper_left_link/lift_link': 0.40866565086380735, 'left_arm_gripper_left_link/head_yaw_link': 0.5724005420009481, 'left_arm_gripper_left_link/head_pitch_link': 0.5881160137392942, 'left_arm_gripper_left_link/left_arm_link1': 0.40572229366933266, 'left_arm_gripper_left_link/left_arm_link2': 0.3748383804143443, 'left_arm_gripper_left_link/left_arm_link3': 0.14508585134263224, 'left_arm_gripper_left_link/left_arm_link4': 0.08363591118756679, 'left_arm_gripper_left_link/left_arm_link5': 0.055002338883633685, 'left_arm_gripper_left_link/right_arm_link1': 0.6255138887426696, 'left_arm_gripper_left_link/right_arm_link2': 0.6339419847652039, 'left_arm_gripper_left_link/right_arm_link3': 0.6423492318122405, 'left_arm_gripper_left_link/right_arm_link4': 0.6279940595243453, 'left_arm_gripper_left_link/right_arm_link5': 0.6240590955200921, 'left_arm_gripper_left_link/right_arm_link6': 0.6346966591474873, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.5985726698919691, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.6045290954286703, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6482772093405145, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.6265230383049764, 'left_arm_gripper_right_link/lift_link': 0.4117946920715526, 'left_arm_gripper_right_link/head_yaw_link': 0.5539624896541954, 'left_arm_gripper_right_link/head_pitch_link': 0.5718501425945905, 'left_arm_gripper_right_link/left_arm_link1': 0.41037781736994444, 'left_arm_gripper_right_link/left_arm_link2': 0.3792390025310118, 'left_arm_gripper_right_link/left_arm_link3': 0.1492521057299234, 'left_arm_gripper_right_link/left_arm_link4': 0.08322714044095256, 'left_arm_gripper_right_link/left_arm_link5': 0.055050346879342876, 'left_arm_gripper_right_link/right_arm_link1': 0.5895349398226608, 'left_arm_gripper_right_link/right_arm_link2': 0.5973573032588502, 'left_arm_gripper_right_link/right_arm_link3': 0.607189060873037, 'left_arm_gripper_right_link/right_arm_link4': 0.5899625296718352, 'left_arm_gripper_right_link/right_arm_link5': 0.585126287846266, 'left_arm_gripper_right_link/right_arm_link6': 0.5956398186246339, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5575477766980048, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5637239786396538, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.6047283710004162, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5844492508301182, 'left_arm_gripper_camera_base_link/lift_link': 0.4442966522510953, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.5872419773711148, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.6020413141392854, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.44247087686642117, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.39763208454939225, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.16532358611504036, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.08407775436492619, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182268678388601, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.6324067856155531, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.6398030175644859, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.6495285362201821, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.6295509318412658, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.6250333769746145, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.635464218186587, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.5952408153448459, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.6017713582681695, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6364637349333714, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.619593233994868, 'table': 0.04707979369244475, 'bottle_depth': 0.015748347622746253}, 'fk_chain': [{'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'chassis_base_joint'}, {'local': [[1.0, 0.0, 0.0, -0.0385], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.7799996948242187], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'lift_joint'}, {'local': [[1.0, 0.0, 0.0, 0.2305], [0.0, 1.0, 0.0, 0.266], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_frame_joint'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_connector'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0613], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint1'}, {'local': [[1.0, 0.0, 0.0, 0.025], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0542], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint2'}, {'local': [[1.0, 0.0, 0.0, -0.26], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint3'}, {'local': [[1.0, 0.0, 0.0, 0.2315], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.075], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint4'}, {'local': [[1.0, 0.0, 0.0, 0.0825], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.085], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint5'}, {'local': [[1.0, 0.0, 0.0, 0.0395], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, -0.0945], [0.0, 0.0, 0.0, 1.0]], 'axis': [1.0, 0.0, 0.0], 'joint': 'left_arm_joint6'}, {'local': [[1.0000000000000002, 3.469446951953614e-18, 5.102526474259905e-17, 1.457167719820518e-16], [0.0, 1.0, 0.0, 6.938893903907228e-18], [-3.389487041732808e-17, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_gripper_connector'}], 'tip_offset': [0.217, 0.0, -0.01], 'measured_start_tcp': [0.8064608407215379, 0.23008040853889528, 0.8089721305976525]}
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
