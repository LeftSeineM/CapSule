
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
 take='rightpour85-stage-20261221-202916'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.0707540512084961, 'left_arm_joint2': 1.9180240631103516, 'left_arm_joint3': -0.6574935913085938, 'left_arm_joint4': -0.8638515472412109, 'left_arm_joint5': 0.07839298248291016, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000000000000004, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4005546569824219, 'right_arm_joint2': 0.028186798095703125, 'right_arm_joint3': -0.02089977264404297, 'right_arm_joint4': 0.12493324279785156, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': -0.00018310546875, 'head_yaw_joint': -0.00018310546875}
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
  plan={'op': 'move', 'stage': 'left_final_level_approach', 'nodes': [[-0.0707540512084961, 1.9180240631103516, -0.6574935913085938, -0.8638515472412109, 0.07839298248291016, -0.01735687255859375], [-0.07181533727818847, 1.9205410807820529, -0.6615980213135348, -0.8622317237967472, 0.07937185204923501, -0.017768202316173574], [-0.07287065587888805, 1.923057639121792, -0.6657091693906446, -0.8606045001665082, 0.0803452044618524, -0.018177283501175666], [-0.07392005481427305, 1.9255737802696453, -0.6698270466127847, -0.8589699145597269, 0.08131308371017669, -0.018584133587554726], [-0.07496358146140616, 1.9280895532097357, -0.6739516720572785, -0.857328001954626, 0.08227553355303273, -0.018988770644294585], [-0.07600128271901567, 1.9306050066585614, -0.6780830652853821, -0.8556787964860488, 0.08323259731001047, -0.019391212547369512], [-0.0770332050165998, 1.9331201890415153, -0.6822212464174967, -0.8540223313480869, 0.08418431786894746, -0.01979147698265124], [-0.07805939431286486, 1.93563514852148, -0.6863662360839445, -0.8523586388817533, 0.08513073768566115, -0.020189581446757834], [-0.0790798961106755, 1.9381499329734653, -0.6905180554377591, -0.8506877505230973, 0.08607189879680013, -0.020585543252522938], [-0.08009475545079033, 1.940664590047718, -0.694676726174694, -0.849009696861168, 0.08700784281361583, -0.020979379526937528], [-0.08110401693196219, 1.9431791671303777, -0.6988422704865974, -0.8473245076398226, 0.08793861094172249, -0.02137110721977486], [-0.08210772469963959, 1.945693711383087, -0.7030147111465024, -0.8456322117254937, 0.08886424396942669, -0.021760743098724323], [-0.08310592246401027, 1.9482082697402374, -0.7071940714062572, -0.8439328371907239, 0.08978478228505632, -0.02214830375754495], [-0.08409865350278978, 1.950722888907823, -0.7113803750789838, -0.8422264112370225, 0.09070026587877134, -0.022533805616870104], [-0.08508596065820315, 1.953237615379279, -0.7155736464989958, -0.8405129602698778, 0.09161073434059842, -0.022917264923418803], [-0.08606788635250558, 1.9557524954699745, -0.7197739105495073, -0.8387925098752452, 0.0925162268736513, -0.02329869775670145], [-0.08704447258517425, 1.958267575278107, -0.7239811926568079, -0.8370650848165588, 0.09341678229247666, -0.023678120027601456], [-0.08801576094286556, 1.960782900717226, -0.7281955187617836, -0.8353307090842832, 0.09431243903146322, -0.02405554748292198], [-0.08898179260135508, 1.9632985175391877, -0.7324169153724495, -0.8335894058677962, 0.09520323514696175, -0.024430995706108797], [-0.08994260833439673, 1.965814471302555, -0.7366454095151543, -0.8318411975714306, 0.09608920832548705, -0.024804480121266466], [-0.09089824850915529, 1.9683308074278842, -0.7408810287894154, -0.8300861058252076, 0.09697039587891834, -0.02517601599135047]], 'target_q': [-0.09089824850915529, 1.9683308074278842, -0.7408810287894154, -0.8300861058252076, 0.09697039587891834, -0.02517601599135047], 'goal': [0.770010254996179, 0.238, 0.7937746319982317], 'start': {'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.0707540512084961, 'left_arm_joint2': 1.9180240631103516, 'left_arm_joint3': -0.6574935913085938, 'left_arm_joint4': -0.8638515472412109, 'left_arm_joint5': 0.07839298248291016, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000000000000004, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4005546569824219, 'right_arm_joint2': 0.028186798095703125, 'right_arm_joint3': -0.02089977264404297, 'right_arm_joint4': 0.12493324279785156, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': -0.00018310546875, 'head_yaw_joint': -0.00018310546875}, 'source': 'rightpour85-stage-20261221-202828', 'distances_m': {'left_arm_link1/head_yaw_link': 0.3055260247887966, 'left_arm_link1/head_pitch_link': 0.3304193258627127, 'left_arm_link1/right_arm_link1': 0.43232474674612276, 'left_arm_link1/right_arm_link2': 0.4007127342557123, 'left_arm_link1/right_arm_link3': 0.39320892354187265, 'left_arm_link1/right_arm_link4': 0.4398281853592799, 'left_arm_link1/right_arm_link5': 0.4840693008963668, 'left_arm_link1/right_arm_link6': 0.5185896448469549, 'left_arm_link1/right_arm_gripper_base_link': 0.5088337176316816, 'left_arm_link1/right_arm_gripper_left_link': 0.530736365396353, 'left_arm_link1/right_arm_gripper_right_link': 0.5731362591399864, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5670700141437791, 'left_arm_link2/lift_link': 0.019338055024348696, 'left_arm_link2/head_yaw_link': 0.23213610048064698, 'left_arm_link2/head_pitch_link': 0.21977529574112276, 'left_arm_link2/right_arm_link1': 0.4399716756169273, 'left_arm_link2/right_arm_link2': 0.4147277092578012, 'left_arm_link2/right_arm_link3': 0.40716871394356846, 'left_arm_link2/right_arm_link4': 0.44458331778221066, 'left_arm_link2/right_arm_link5': 0.4853103616245883, 'left_arm_link2/right_arm_link6': 0.5184816252032766, 'left_arm_link2/right_arm_gripper_base_link': 0.5108264758691005, 'left_arm_link2/right_arm_gripper_left_link': 0.528856052790446, 'left_arm_link2/right_arm_gripper_right_link': 0.5732445913787002, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5595343694163811, 'left_arm_link3/lift_link': 0.1888870655017264, 'left_arm_link3/head_yaw_link': 0.22884486164344783, 'left_arm_link3/head_pitch_link': 0.21846602338878318, 'left_arm_link3/left_arm_link1': 0.1767311976258423, 'left_arm_link3/right_arm_link1': 0.48518635956156864, 'left_arm_link3/right_arm_link2': 0.484483601528342, 'left_arm_link3/right_arm_link3': 0.46107379421743766, 'left_arm_link3/right_arm_link4': 0.4582907465763301, 'left_arm_link3/right_arm_link5': 0.48797836024569025, 'left_arm_link3/right_arm_link6': 0.5191792479341486, 'left_arm_link3/right_arm_gripper_base_link': 0.5036090350425024, 'left_arm_link3/right_arm_gripper_left_link': 0.5094635850076482, 'left_arm_link3/right_arm_gripper_right_link': 0.5607064289713944, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5404212093918556, 'left_arm_link4/lift_link': 0.19775988512714746, 'left_arm_link4/head_yaw_link': 0.3846048574423133, 'left_arm_link4/head_pitch_link': 0.4047605534689679, 'left_arm_link4/left_arm_link1': 0.18032342409950763, 'left_arm_link4/left_arm_link2': 0.14986363652881102, 'left_arm_link4/right_arm_link1': 0.48262893189156847, 'left_arm_link4/right_arm_link2': 0.4878044087785361, 'left_arm_link4/right_arm_link3': 0.49334348094072183, 'left_arm_link4/right_arm_link4': 0.48484837439124323, 'left_arm_link4/right_arm_link5': 0.5013218177692448, 'left_arm_link4/right_arm_link6': 0.5167522238131251, 'left_arm_link4/right_arm_gripper_base_link': 0.49992243951973836, 'left_arm_link4/right_arm_gripper_left_link': 0.505636733361385, 'left_arm_link4/right_arm_gripper_right_link': 0.5570299214614026, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5380822068427255, 'left_arm_link5/lift_link': 0.24207575168506412, 'left_arm_link5/head_yaw_link': 0.4524333726863453, 'left_arm_link5/head_pitch_link': 0.47066162986855814, 'left_arm_link5/left_arm_link1': 0.24918517516781274, 'left_arm_link5/left_arm_link2': 0.2222326226356728, 'left_arm_link5/left_arm_link3': 0.0208169593990851, 'left_arm_link5/right_arm_link1': 0.5162574192273018, 'left_arm_link5/right_arm_link2': 0.5222103843488834, 'left_arm_link5/right_arm_link3': 0.533616657687092, 'left_arm_link5/right_arm_link4': 0.5217016964908481, 'left_arm_link5/right_arm_link5': 0.5317215687600271, 'left_arm_link5/right_arm_link6': 0.5427426664343197, 'left_arm_link5/right_arm_gripper_base_link': 0.5157738594329749, 'left_arm_link5/right_arm_gripper_left_link': 0.5212821109810809, 'left_arm_link5/right_arm_gripper_right_link': 0.5743479015876044, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5515785382211384, 'left_arm_link6/lift_link': 0.29312333419999975, 'left_arm_link6/head_yaw_link': 0.5198261619004457, 'left_arm_link6/head_pitch_link': 0.5419920751241977, 'left_arm_link6/left_arm_link1': 0.3035997325785947, 'left_arm_link6/left_arm_link2': 0.29331938096256993, 'left_arm_link6/left_arm_link3': 0.08994086842855524, 'left_arm_link6/left_arm_link4': 0.02924157239961449, 'left_arm_link6/right_arm_link1': 0.5529547178388327, 'left_arm_link6/right_arm_link2': 0.5597626891457382, 'left_arm_link6/right_arm_link3': 0.5752339166151191, 'left_arm_link6/right_arm_link4': 0.5619132979728384, 'left_arm_link6/right_arm_link5': 0.5670196479491273, 'left_arm_link6/right_arm_link6': 0.577678798121043, 'left_arm_link6/right_arm_gripper_base_link': 0.5455859975499493, 'left_arm_link6/right_arm_gripper_left_link': 0.5514581616609582, 'left_arm_link6/right_arm_gripper_right_link': 0.6010320278142833, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5804783514817283, 'left_arm_gripper_base_link/lift_link': 0.29149526473101595, 'left_arm_gripper_base_link/head_yaw_link': 0.519696235549731, 'left_arm_gripper_base_link/head_pitch_link': 0.5420874161195766, 'left_arm_gripper_base_link/left_arm_link1': 0.3025198857959096, 'left_arm_gripper_base_link/left_arm_link2': 0.29325712975973184, 'left_arm_gripper_base_link/left_arm_link3': 0.09360516217803402, 'left_arm_gripper_base_link/left_arm_link4': 0.020481744384710766, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774774647, 'left_arm_gripper_base_link/right_arm_link1': 0.542842194193722, 'left_arm_gripper_base_link/right_arm_link2': 0.5498540797628865, 'left_arm_gripper_base_link/right_arm_link3': 0.5680255180740802, 'left_arm_gripper_base_link/right_arm_link4': 0.5541722284759799, 'left_arm_gripper_base_link/right_arm_link5': 0.5589503879705193, 'left_arm_gripper_base_link/right_arm_link6': 0.5694104532884187, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.536121386165508, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.542458899096337, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5911754656477276, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5719794962165193, 'left_arm_gripper_left_link/lift_link': 0.34359510553050343, 'left_arm_gripper_left_link/head_yaw_link': 0.5868433685983773, 'left_arm_gripper_left_link/head_pitch_link': 0.6087449717643164, 'left_arm_gripper_left_link/left_arm_link1': 0.35471293925829517, 'left_arm_gripper_left_link/left_arm_link2': 0.3456559654358111, 'left_arm_gripper_left_link/left_arm_link3': 0.14488584231924378, 'left_arm_gripper_left_link/left_arm_link4': 0.08365283093345098, 'left_arm_gripper_left_link/left_arm_link5': 0.055001654856489085, 'left_arm_gripper_left_link/right_arm_link1': 0.6064396677172721, 'left_arm_gripper_left_link/right_arm_link2': 0.6140876987338096, 'left_arm_gripper_left_link/right_arm_link3': 0.6333990886348412, 'left_arm_gripper_left_link/right_arm_link4': 0.618972304832742, 'left_arm_gripper_left_link/right_arm_link5': 0.6198634776948301, 'left_arm_gripper_left_link/right_arm_link6': 0.6300298319962953, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.5942522621965128, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.600632912366676, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6456480146625168, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.6287105173235626, 'left_arm_gripper_right_link/lift_link': 0.34650042723014984, 'left_arm_gripper_right_link/head_yaw_link': 0.5682671276610044, 'left_arm_gripper_right_link/head_pitch_link': 0.592468879660508, 'left_arm_gripper_right_link/left_arm_link1': 0.35918111758198323, 'left_arm_gripper_right_link/left_arm_link2': 0.3495748800325669, 'left_arm_gripper_right_link/left_arm_link3': 0.14917599409950538, 'left_arm_gripper_right_link/left_arm_link4': 0.08315194403396499, 'left_arm_gripper_right_link/left_arm_link5': 0.05503741100626743, 'left_arm_gripper_right_link/right_arm_link1': 0.5712427668114989, 'left_arm_gripper_right_link/right_arm_link2': 0.5792766898863655, 'left_arm_gripper_right_link/right_arm_link3': 0.5992315088727064, 'left_arm_gripper_right_link/right_arm_link4': 0.5843545646896344, 'left_arm_gripper_right_link/right_arm_link5': 0.5831768813287869, 'left_arm_gripper_right_link/right_arm_link6': 0.59321482191493, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5563409878810264, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5627658519080536, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.6065867425908109, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5906915381883262, 'left_arm_gripper_camera_base_link/lift_link': 0.3761678673416156, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.592641652230008, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.6138915962139041, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.3848600424183804, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.3698787531941152, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.1651373270932472, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.08405976268076, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182268678388568, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.6082472011581057, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.6166757888051617, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.6349217675046716, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.620017360102403, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.6155548226153359, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.6256003838317228, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.5869103717576275, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.5930380788535163, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6325328877564536, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.6193261812563242, 'table': 0.03277856717192429, 'bottle_depth': 0.012422639809369435}, 'fk_chain': [{'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'chassis_base_joint'}, {'local': [[1.0, 0.0, 0.0, -0.0385], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.78], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'lift_joint'}, {'local': [[1.0, 0.0, 0.0, 0.2305], [0.0, 1.0, 0.0, 0.266], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_frame_joint'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_connector'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0613], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint1'}, {'local': [[1.0, 0.0, 0.0, 0.025], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0542], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint2'}, {'local': [[1.0, 0.0, 0.0, -0.26], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint3'}, {'local': [[1.0, 0.0, 0.0, 0.2315], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.075], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint4'}, {'local': [[1.0, 0.0, 0.0, 0.0825], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.085], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint5'}, {'local': [[1.0, 0.0, 0.0, 0.0395], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, -0.0945], [0.0, 0.0, 0.0, 1.0]], 'axis': [1.0, 0.0, 0.0], 'joint': 'left_arm_joint6'}, {'local': [[1.0, 1.734723475976807e-18, -5.3396956994911093e-17, -2.7755575615628914e-17], [1.734723475976807e-18, 1.0, -1.734723475976807e-18, -6.938893903907228e-18], [1.973247953923618e-17, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_gripper_connector'}], 'tip_offset': [0.217, 0.0, -0.01], 'measured_start_tcp': [0.752010254996179, 0.24627488852346338, 0.7937746319982317]}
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
