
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
 take='rightpour85-stage-20261221-204740'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.469024658203125, 'left_arm_joint1': -0.09376239776611328, 'left_arm_joint2': 2.0031585693359375, 'left_arm_joint3': -1.0478858947753906, 'left_arm_joint4': -0.4190511703491211, 'left_arm_joint5': 0.08564090728759766, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00896453857421875, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.048511505126953125, 'right_arm_joint3': -0.022049903869628906, 'right_arm_joint4': 0.12912940979003906, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}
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
  plan={'op': 'move', 'stage': 'left_lift_held_bottle_clear', 'nodes': [[-0.09376239776611328, 2.0031585693359375, -1.0478858947753906, -0.4190511703491211, 0.08564090728759766, -0.01735687255859375], [-0.09388957581521931, 1.994791871566172, -1.0495091386669668, -0.4090556469920089, 0.08575023510754967, -0.01742208635525111], [-0.09401709831964013, 1.9865065528833854, -1.0512683062110433, -0.39900555671364085, 0.08585985867207174, -0.01748747801093456], [-0.09414496667647447, 1.9783040226932174, -1.0531632524386034, -0.38890245376820826, 0.08596977917864737, -0.017553048253661257], [-0.09427318229042121, 1.9701856690609456, -1.0551938237687866, -0.378747879680577, 0.08607999783134322, -0.01761879781546556], [-0.09440174657376396, 1.9621528576711422, -1.0573598585884962, -0.36854336162615187, 0.08619051584071165, -0.017684727432374273], [-0.09453066094638941, 1.9542069308508256, -1.059661187867709, -0.3582904108389617, 0.08630133442380786, -0.01775083784442987], [-0.094659926835951, 1.9463492066585117, -1.0620976358127252, -0.3479905210473689, 0.08641245480432794, -0.01781712979576511], [-0.09478954567781923, 1.9385809780404786, -1.064669020553639, -0.3376451669427541, 0.08652387821257634, -0.017883604034582116], [-0.09491951891516236, 1.9309035120555662, -1.067375154866401, -0.3272558026825476, 0.08663560588552009, -0.017950261313197553], [-0.09504984799903038, 1.9233180491717756, -1.0702158469281602, -0.3168238604312053, 0.08674763906687195, -0.018017102388078444], [-0.09518053438831973, 1.9158258026333466, -1.0731909011056682, -0.30635074893886044, 0.0868599790070529, -0.018084128019836707], [-0.09531157954994107, 1.9084279579006147, -1.0763001187739494, -0.2958378521626929, 0.08697262696333992, -0.018151338973308215], [-0.0954429849588436, 1.9011256721652572, -1.0795432991680822, -0.2852865279302814, 0.0870855841998849, -0.018218736017574188], [-0.09557475209794589, 1.8939200739375368, -1.082920240262596, -0.2746981066473799, 0.08719885198765487, -0.01828631992591605], [-0.09570688245843001, 1.8868122627093604, -1.0864307396817796, -0.2640738900508466, 0.08731243160468342, -0.018354091475974624], [-0.09583937753952357, 1.8798033086923267, -1.0900745956379565, -0.2534151500082425, 0.08742632433589041, -0.018422051449635997], [-0.09597223884881033, 1.8728942526298487, -1.0938516078977032, -0.24272312736374324, 0.08754053147333193, -0.01849020063320127], [-0.09610546790206431, 1.8660861056843736, -1.0977615787752002, -0.23199903083217743, 0.0876550543160797, -0.018558539817286317], [-0.09623906622348372, 1.8593798493991187, -1.1018043141525287, -0.22124403594011394, 0.08776989417040118, -0.01862706979696113], [-0.09637303534565946, 1.8527764357328993, -1.1059796245266553, -0.21045928401410324, 0.0878850523497452, -0.01869579137171973], [-0.096507376809605, 1.8462767871686712, -1.110287326081596, -0.19964588121669813, 0.0880005301747626, -0.0187647053455064], [-0.09664209216492387, 1.8398817968946268, -1.1147272417872294, -0.18880489762895197, 0.08811632897344696, -0.018833812526799568], [-0.09677718296975182, 1.833592329055965, -1.1192992025231279, -0.17793736637827642, 0.08823245008109411, -0.01890311372858306], [-0.09691265079088496, 1.8274092190773572, -1.1240030482285606, -0.16704428281089487, 0.08834889484039651, -0.018972609768415406], [-0.09704849720383471, 1.8213332740554646, -1.1288386290773413, -0.1561266037095051, 0.08846566460150851, -0.019042301468457017], [-0.097184723792848, 1.8153652732182959, -1.1338058066797454, -0.1451852465506688, 0.08858276072204664, -0.019112189655479485], [-0.09732133215101722, 1.8095059684525643, -1.1389044553099708, -0.13422108880481176, 0.08870018456719568, -0.019182275160933612], [-0.09745832388031317, 1.8037560848957188, -1.1441344631608168, -0.12323496727347735, 0.08881793750972855, -0.019252558820952965]], 'target_q': [-0.09745832388031317, 1.8037560848957188, -1.1441344631608168, -0.12323496727347735, 0.08881793750972855, -0.019252558820952965], 'goal': [0.7858680740399037, 0.23060634188507273, 0.8763841136644523], 'start': {'left_arm_gripper': 0.469024658203125, 'left_arm_joint1': -0.09376239776611328, 'left_arm_joint2': 2.0031585693359375, 'left_arm_joint3': -1.0478858947753906, 'left_arm_joint4': -0.4190511703491211, 'left_arm_joint5': 0.08564090728759766, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00896453857421875, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.048511505126953125, 'right_arm_joint3': -0.022049903869628906, 'right_arm_joint4': 0.12912940979003906, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}, 'source': 'postdocker85-20261221-204652', 'distances_m': {'left_arm_link1/head_yaw_link': 0.305392996697594, 'left_arm_link1/head_pitch_link': 0.33029878696129045, 'left_arm_link1/right_arm_link1': 0.4321292295412413, 'left_arm_link1/right_arm_link2': 0.4016170031076982, 'left_arm_link1/right_arm_link3': 0.3940650757098304, 'left_arm_link1/right_arm_link4': 0.44025010043438434, 'left_arm_link1/right_arm_link5': 0.48427248341388673, 'left_arm_link1/right_arm_link6': 0.5185813198930767, 'left_arm_link1/right_arm_gripper_base_link': 0.508634634386966, 'left_arm_link1/right_arm_gripper_left_link': 0.5305478595736125, 'left_arm_link1/right_arm_gripper_right_link': 0.5729323785341971, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5671281021470399, 'left_arm_link2/lift_link': 0.019272678802684667, 'left_arm_link2/head_yaw_link': 0.21594952416943478, 'left_arm_link2/head_pitch_link': 0.2011666188841474, 'left_arm_link2/right_arm_link1': 0.43974981624032383, 'left_arm_link2/right_arm_link2': 0.4148524686807091, 'left_arm_link2/right_arm_link3': 0.4073202091323654, 'left_arm_link2/right_arm_link4': 0.44479366617660565, 'left_arm_link2/right_arm_link5': 0.485302326252185, 'left_arm_link2/right_arm_link6': 0.5181525048491531, 'left_arm_link2/right_arm_gripper_base_link': 0.5104349427356778, 'left_arm_link2/right_arm_gripper_left_link': 0.5280962483486814, 'left_arm_link2/right_arm_gripper_right_link': 0.5726634707131912, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5589034784362291, 'left_arm_link3/lift_link': 0.17496330464393092, 'left_arm_link3/head_yaw_link': 0.21134904603494195, 'left_arm_link3/head_pitch_link': 0.1985894112475794, 'left_arm_link3/left_arm_link1': 0.19531661719471125, 'left_arm_link3/right_arm_link1': 0.4843894665623984, 'left_arm_link3/right_arm_link2': 0.4762568502644819, 'left_arm_link3/right_arm_link3': 0.451758222258918, 'left_arm_link3/right_arm_link4': 0.45708656778844414, 'left_arm_link3/right_arm_link5': 0.4889021253596724, 'left_arm_link3/right_arm_link6': 0.525110011009374, 'left_arm_link3/right_arm_gripper_base_link': 0.5097743602955863, 'left_arm_link3/right_arm_gripper_left_link': 0.5168198120091675, 'left_arm_link3/right_arm_gripper_right_link': 0.568717476526145, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5445996749295535, 'left_arm_link4/lift_link': 0.2824452911650285, 'left_arm_link4/head_yaw_link': 0.3765305838783282, 'left_arm_link4/head_pitch_link': 0.3859951048708508, 'left_arm_link4/left_arm_link1': 0.26203514684687296, 'left_arm_link4/left_arm_link2': 0.17934659598219616, 'left_arm_link4/right_arm_link1': 0.5062323773463439, 'left_arm_link4/right_arm_link2': 0.5130748855768023, 'left_arm_link4/right_arm_link3': 0.5128217129532561, 'left_arm_link4/right_arm_link4': 0.5016144542897598, 'left_arm_link4/right_arm_link5': 0.5112067715041952, 'left_arm_link4/right_arm_link6': 0.5287160509310512, 'left_arm_link4/right_arm_gripper_base_link': 0.5068106819022659, 'left_arm_link4/right_arm_gripper_left_link': 0.5124182664194509, 'left_arm_link4/right_arm_gripper_right_link': 0.5648883387511764, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5409604714839361, 'left_arm_link5/lift_link': 0.314141264761185, 'left_arm_link5/head_yaw_link': 0.45238843250476296, 'left_arm_link5/head_pitch_link': 0.4640243148678039, 'left_arm_link5/left_arm_link1': 0.3122224623342594, 'left_arm_link5/left_arm_link2': 0.24950225641060128, 'left_arm_link5/left_arm_link3': 0.020820754508903642, 'left_arm_link5/right_arm_link1': 0.541375860304133, 'left_arm_link5/right_arm_link2': 0.5490231088758062, 'left_arm_link5/right_arm_link3': 0.5498798801238558, 'left_arm_link5/right_arm_link4': 0.5364654560369744, 'left_arm_link5/right_arm_link5': 0.5406625979186042, 'left_arm_link5/right_arm_link6': 0.5552590217293486, 'left_arm_link5/right_arm_gripper_base_link': 0.5262868300686735, 'left_arm_link5/right_arm_gripper_left_link': 0.5318804887211135, 'left_arm_link5/right_arm_gripper_right_link': 0.5825128549746116, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5563303260736034, 'left_arm_link6/lift_link': 0.35969615629168034, 'left_arm_link6/head_yaw_link': 0.5085188639819631, 'left_arm_link6/head_pitch_link': 0.524465371751225, 'left_arm_link6/left_arm_link1': 0.35918627832303057, 'left_arm_link6/left_arm_link2': 0.32065029205302464, 'left_arm_link6/left_arm_link3': 0.09008369414105405, 'left_arm_link6/left_arm_link4': 0.029247333932513702, 'left_arm_link6/right_arm_link1': 0.5747041390015555, 'left_arm_link6/right_arm_link2': 0.5829801069720878, 'left_arm_link6/right_arm_link3': 0.5871685752465888, 'left_arm_link6/right_arm_link4': 0.5729670002691668, 'left_arm_link6/right_arm_link5': 0.574342642233376, 'left_arm_link6/right_arm_link6': 0.5852735219376465, 'left_arm_link6/right_arm_gripper_base_link': 0.5531529244256825, 'left_arm_link6/right_arm_gripper_left_link': 0.5589594811589059, 'left_arm_link6/right_arm_gripper_right_link': 0.6069913533432395, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.581182434199926, 'left_arm_gripper_base_link/lift_link': 0.35538168249832675, 'left_arm_gripper_base_link/head_yaw_link': 0.506424734024717, 'left_arm_gripper_base_link/head_pitch_link': 0.5242229255717687, 'left_arm_gripper_base_link/left_arm_link1': 0.3529124323808994, 'left_arm_gripper_base_link/left_arm_link2': 0.32248336399901156, 'left_arm_gripper_base_link/left_arm_link3': 0.09388964542428703, 'left_arm_gripper_base_link/left_arm_link4': 0.020486822481198087, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774775478, 'left_arm_gripper_base_link/right_arm_link1': 0.5610202073811397, 'left_arm_gripper_base_link/right_arm_link2': 0.5693381458512482, 'left_arm_gripper_base_link/right_arm_link3': 0.5758620101730646, 'left_arm_gripper_base_link/right_arm_link4': 0.5616608092299006, 'left_arm_gripper_base_link/right_arm_link5': 0.5614020428199115, 'left_arm_gripper_base_link/right_arm_link6': 0.5722483099715944, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5396752660333394, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5454340687067847, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5912816670508888, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5689444223945745, 'left_arm_gripper_left_link/lift_link': 0.40412708241820083, 'left_arm_gripper_left_link/head_yaw_link': 0.572595326206978, 'left_arm_gripper_left_link/head_pitch_link': 0.5888519684657411, 'left_arm_gripper_left_link/left_arm_link1': 0.40139762867438344, 'left_arm_gripper_left_link/left_arm_link2': 0.3743485699677375, 'left_arm_gripper_left_link/left_arm_link3': 0.14509337880128337, 'left_arm_gripper_left_link/left_arm_link4': 0.083635917217228, 'left_arm_gripper_left_link/left_arm_link5': 0.05500221294652715, 'left_arm_gripper_left_link/right_arm_link1': 0.6229898776742269, 'left_arm_gripper_left_link/right_arm_link2': 0.6315041600379234, 'left_arm_gripper_left_link/right_arm_link3': 0.6404349575177737, 'left_arm_gripper_left_link/right_arm_link4': 0.6264568124157932, 'left_arm_gripper_left_link/right_arm_link5': 0.6224393191472681, 'left_arm_gripper_left_link/right_arm_link6': 0.6330675227824186, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.5970852171458582, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.6029518918207685, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.647247823689179, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.6256093304599252, 'left_arm_gripper_right_link/lift_link': 0.40719325661943473, 'left_arm_gripper_right_link/head_yaw_link': 0.554171295929419, 'left_arm_gripper_right_link/head_pitch_link': 0.572620816501498, 'left_arm_gripper_right_link/left_arm_link1': 0.40605971120177564, 'left_arm_gripper_right_link/left_arm_link2': 0.37871370350221273, 'left_arm_gripper_right_link/left_arm_link3': 0.14925470595498896, 'left_arm_gripper_right_link/left_arm_link4': 0.08322635736314869, 'left_arm_gripper_right_link/left_arm_link5': 0.055049758182124583, 'left_arm_gripper_right_link/right_arm_link1': 0.5868597017454643, 'left_arm_gripper_right_link/right_arm_link2': 0.5947726812110798, 'left_arm_gripper_right_link/right_arm_link3': 0.6051639095181027, 'left_arm_gripper_right_link/right_arm_link4': 0.5887605713835794, 'left_arm_gripper_right_link/right_arm_link5': 0.5834142001240374, 'left_arm_gripper_right_link/right_arm_link6': 0.5939051740122745, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5559522327394621, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5620341981162078, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.6036368027946383, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5835422242140079, 'left_arm_gripper_camera_base_link/lift_link': 0.44008504182646135, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.5877984507242268, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.6032883812806533, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.43829819759876854, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.3979374743787509, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.16532073469365388, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.0840779286090054, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182268678388579, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.6296503492294772, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.6371293370599647, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.6477150473173742, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.6283198178997191, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.6232243141265763, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.6336299394354299, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.5934606703742329, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.5999011340872625, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6352810959981803, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.6185977087291589, 'table': 0.03451421659683662, 'bottle_depth': 0.0979631879984994}, 'fk_chain': [{'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'chassis_base_joint'}, {'local': [[1.0, 0.0, 0.0, -0.0385], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.7800001525878906], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'lift_joint'}, {'local': [[1.0, 0.0, 0.0, 0.2305], [0.0, 1.0, 0.0, 0.266], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_frame_joint'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_connector'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0613], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint1'}, {'local': [[1.0, 0.0, 0.0, 0.025], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0542], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint2'}, {'local': [[1.0, 0.0, 0.0, -0.26], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint3'}, {'local': [[1.0, 0.0, 0.0, 0.2315], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.075], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint4'}, {'local': [[1.0, 0.0, 0.0, 0.0825], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.085], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint5'}, {'local': [[1.0, 0.0, 0.0, 0.0395], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, -0.0945], [0.0, 0.0, 0.0, 1.0]], 'axis': [1.0, 0.0, 0.0], 'joint': 'left_arm_joint6'}, {'local': [[1.0, 0.0, 1.179069862577986e-17, -4.683753385137379e-17], [2.6020852139652106e-18, 1.0, -6.938893903907228e-18, 6.938893903907228e-17], [5.242117503967414e-17, -3.469446951953614e-18, 0.9999999999999999, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_gripper_connector'}], 'tip_offset': [0.217, 0.0, -0.01], 'measured_start_tcp': [0.8008680740399037, 0.23060634188507273, 0.7963841136644524]}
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
