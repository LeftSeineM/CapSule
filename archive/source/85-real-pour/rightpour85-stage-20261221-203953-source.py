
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
 take='rightpour85-stage-20261221-203953'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.5006866455078125, 'left_arm_joint1': -0.09376239776611328, 'left_arm_joint2': 2.0863752365112305, 'left_arm_joint3': -1.012221336364746, 'left_arm_joint4': -0.6147480010986328, 'left_arm_joint5': 0.08564090728759766, 'left_arm_joint6': -0.01773834228515625, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00896453857421875, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.04084205627441406, 'right_arm_joint3': -0.022049903869628906, 'right_arm_joint4': 0.12798500061035156, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}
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
  plan={'op': 'move', 'stage': 'left_proof_lift_22mm', 'nodes': [[-0.09376239776611328, 2.0863752365112305, -1.012221336364746, -0.6147480010986328, 0.08564090728759766, -0.01773834228515625], [-0.09376239776593963, 2.0788997094947197, -1.0148989515501827, -0.6045948588974345, 0.08564090728717275, -0.017738342285037456], [-0.09376239776595031, 2.0715102519083355, -1.017697843849093, -0.5944065090121993, 0.08564090728718231, -0.017738342285041817], [-0.09376239776593301, 2.0642079502803266, -1.0206177849968843, -0.5841842662363916, 0.08564090728716663, -0.017738342285030288], [-0.09376239776593343, 2.0569938638181315, -1.0236585425868567, -0.5739294221841891, 0.08564090728717054, -0.017738342285030705], [-0.09376239776594819, 2.0498690240123993, -1.0268198807776103, -0.5636432441877565, 0.08564090728718442, -0.01773834228503556], [-0.09376239776594006, 2.0428344343020357, -1.0301015610217328, -0.5533269742332451, 0.08564090728718154, -0.017738342285030777], [-0.09376239776593312, 2.0358910698060293, -1.0335033428161087, -0.5429818279429018, 0.08564090728717882, -0.01773834228502612], [-0.0937623977659144, 2.029039877117623, -1.0370249844700463, -0.5326089936005592, 0.08564090728716388, -0.01773834228501943]], 'target_q': [-0.0937623977659144, 2.029039877117623, -1.0370249844700463, -0.5326089936005592, 0.08564090728716388, -0.01773834228501943], 'goal': [0.815107125340626, 0.22926351116473068, 0.808521384210532], 'start': {'left_arm_gripper': 0.5006866455078125, 'left_arm_joint1': -0.09376239776611328, 'left_arm_joint2': 2.0863752365112305, 'left_arm_joint3': -1.012221336364746, 'left_arm_joint4': -0.6147480010986328, 'left_arm_joint5': 0.08564090728759766, 'left_arm_joint6': -0.01773834228515625, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00896453857421875, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.04084205627441406, 'right_arm_joint3': -0.022049903869628906, 'right_arm_joint4': 0.12798500061035156, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}, 'source': 'rightpour85-stage-20261221-203909', 'distances_m': {'left_arm_link1/head_yaw_link': 0.30546780323186057, 'left_arm_link1/head_pitch_link': 0.3303664611025101, 'left_arm_link1/right_arm_link1': 0.43224263102526467, 'left_arm_link1/right_arm_link2': 0.40142033273884575, 'left_arm_link1/right_arm_link3': 0.39389687153159325, 'left_arm_link1/right_arm_link4': 0.44012613861255695, 'left_arm_link1/right_arm_link5': 0.48423435249112456, 'left_arm_link1/right_arm_link6': 0.5186103826876667, 'left_arm_link1/right_arm_gripper_base_link': 0.5087311348467434, 'left_arm_link1/right_arm_gripper_left_link': 0.5306252592099148, 'left_arm_link1/right_arm_gripper_right_link': 0.5730236006989322, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5671166358111867, 'left_arm_link2/lift_link': 0.019279093410808888, 'left_arm_link2/head_yaw_link': 0.24532233388309893, 'left_arm_link2/head_pitch_link': 0.23691556401628813, 'left_arm_link2/right_arm_link1': 0.43992950595814784, 'left_arm_link2/right_arm_link2': 0.41484022720812813, 'left_arm_link2/right_arm_link3': 0.4072873450591073, 'left_arm_link2/right_arm_link4': 0.4447585283756271, 'left_arm_link2/right_arm_link5': 0.484679186107731, 'left_arm_link2/right_arm_link6': 0.51652566402628, 'left_arm_link2/right_arm_gripper_base_link': 0.5085985602976935, 'left_arm_link2/right_arm_gripper_left_link': 0.5249960015932497, 'left_arm_link2/right_arm_gripper_right_link': 0.5702452347570567, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5553225588316527, 'left_arm_link3/lift_link': 0.19936839417244986, 'left_arm_link3/head_yaw_link': 0.24189071756626032, 'left_arm_link3/head_pitch_link': 0.23641950702149395, 'left_arm_link3/left_arm_link1': 0.19537546189467336, 'left_arm_link3/right_arm_link1': 0.4829795084254219, 'left_arm_link3/right_arm_link2': 0.4853333820026241, 'left_arm_link3/right_arm_link3': 0.46338090581179864, 'left_arm_link3/right_arm_link4': 0.45850835415436697, 'left_arm_link3/right_arm_link5': 0.4875163363396965, 'left_arm_link3/right_arm_link6': 0.5213503208664333, 'left_arm_link3/right_arm_gripper_base_link': 0.5055603810669719, 'left_arm_link3/right_arm_gripper_left_link': 0.5139313045177271, 'left_arm_link3/right_arm_gripper_right_link': 0.5662046642876012, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5428517139819347, 'left_arm_link4/lift_link': 0.2680837001543289, 'left_arm_link4/head_yaw_link': 0.4173116900534215, 'left_arm_link4/head_pitch_link': 0.4352086680533711, 'left_arm_link4/left_arm_link1': 0.25501532447948294, 'left_arm_link4/left_arm_link2': 0.17939562492236633, 'left_arm_link4/right_arm_link1': 0.5032610337233004, 'left_arm_link4/right_arm_link2': 0.5095649441986196, 'left_arm_link4/right_arm_link3': 0.5160497735300487, 'left_arm_link4/right_arm_link4': 0.5047659288905502, 'left_arm_link4/right_arm_link5': 0.5141965851133737, 'left_arm_link4/right_arm_link6': 0.5278174175652871, 'left_arm_link4/right_arm_gripper_base_link': 0.5052770938840297, 'left_arm_link4/right_arm_gripper_left_link': 0.5105780862903787, 'left_arm_link4/right_arm_gripper_right_link': 0.563210937025466, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5402449805327079, 'left_arm_link5/lift_link': 0.312400543551457, 'left_arm_link5/head_yaw_link': 0.4930568282713806, 'left_arm_link5/head_pitch_link': 0.5096634844291477, 'left_arm_link5/left_arm_link1': 0.318739109967212, 'left_arm_link5/left_arm_link2': 0.2420628244856385, 'left_arm_link5/left_arm_link3': 0.020829230109850112, 'left_arm_link5/right_arm_link1': 0.5418728543456635, 'left_arm_link5/right_arm_link2': 0.5494861179465795, 'left_arm_link5/right_arm_link3': 0.5603287510458155, 'left_arm_link5/right_arm_link4': 0.5474832113293742, 'left_arm_link5/right_arm_link5': 0.5481892711600197, 'left_arm_link5/right_arm_link6': 0.5590233523011405, 'left_arm_link5/right_arm_gripper_base_link': 0.5278547079381166, 'left_arm_link5/right_arm_gripper_left_link': 0.5331109057983456, 'left_arm_link5/right_arm_gripper_right_link': 0.5834304675931753, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5594028226852429, 'left_arm_link6/lift_link': 0.36234937856594474, 'left_arm_link6/head_yaw_link': 0.557096098621888, 'left_arm_link6/head_pitch_link': 0.5777776891488948, 'left_arm_link6/left_arm_link1': 0.3716413943838217, 'left_arm_link6/left_arm_link2': 0.3197416693076039, 'left_arm_link6/left_arm_link3': 0.09014536188897751, 'left_arm_link6/left_arm_link4': 0.029248523061278404, 'left_arm_link6/right_arm_link1': 0.5808319596111449, 'left_arm_link6/right_arm_link2': 0.5891163116710095, 'left_arm_link6/right_arm_link3': 0.6031346877108348, 'left_arm_link6/right_arm_link4': 0.5890822937632756, 'left_arm_link6/right_arm_link5': 0.585040490990406, 'left_arm_link6/right_arm_link6': 0.5955116110665644, 'left_arm_link6/right_arm_gripper_base_link': 0.5592355173252977, 'left_arm_link6/right_arm_gripper_left_link': 0.5648118468266209, 'left_arm_link6/right_arm_gripper_right_link': 0.6108164319272366, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5899237904713219, 'left_arm_gripper_base_link/lift_link': 0.3597172488121571, 'left_arm_gripper_base_link/head_yaw_link': 0.5579804889381502, 'left_arm_gripper_base_link/head_pitch_link': 0.5791102259486955, 'left_arm_gripper_base_link/left_arm_link1': 0.3686755201753833, 'left_arm_gripper_base_link/left_arm_link2': 0.3224539043789113, 'left_arm_gripper_base_link/left_arm_link3': 0.09396607830807975, 'left_arm_gripper_base_link/left_arm_link4': 0.02048647859969251, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774775552, 'left_arm_gripper_base_link/right_arm_link1': 0.5700399651447291, 'left_arm_gripper_base_link/right_arm_link2': 0.5784325117688144, 'left_arm_gripper_base_link/right_arm_link3': 0.5945498108105994, 'left_arm_gripper_base_link/right_arm_link4': 0.5799810949481898, 'left_arm_gripper_base_link/right_arm_link5': 0.5755417899424786, 'left_arm_gripper_base_link/right_arm_link6': 0.5857958226406196, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.548456509135809, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5542962303746848, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.598101321761558, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5803123851258845, 'left_arm_gripper_left_link/lift_link': 0.41121671589821396, 'left_arm_gripper_left_link/head_yaw_link': 0.6228238607659784, 'left_arm_gripper_left_link/head_pitch_link': 0.6432278885583682, 'left_arm_gripper_left_link/left_arm_link1': 0.42057954513349094, 'left_arm_gripper_left_link/left_arm_link2': 0.37694095083170603, 'left_arm_gripper_left_link/left_arm_link3': 0.14516840320777552, 'left_arm_gripper_left_link/left_arm_link4': 0.08364372054154845, 'left_arm_gripper_left_link/left_arm_link5': 0.05500004086858599, 'left_arm_gripper_left_link/right_arm_link1': 0.6352719449664695, 'left_arm_gripper_left_link/right_arm_link2': 0.6435652044254357, 'left_arm_gripper_left_link/right_arm_link3': 0.6615036031136892, 'left_arm_gripper_left_link/right_arm_link4': 0.6465250775211772, 'left_arm_gripper_left_link/right_arm_link5': 0.6395087572614034, 'left_arm_gripper_left_link/right_arm_link6': 0.6495270223706603, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.6091318938439098, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.6153272452106254, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6529099607138902, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.6399056422678575, 'left_arm_gripper_right_link/lift_link': 0.4145494564120595, 'left_arm_gripper_right_link/head_yaw_link': 0.6060259428431201, 'left_arm_gripper_right_link/head_pitch_link': 0.6284793201597738, 'left_arm_gripper_right_link/left_arm_link1': 0.42539064923386805, 'left_arm_gripper_right_link/left_arm_link2': 0.3809895017847666, 'left_arm_gripper_right_link/left_arm_link3': 0.14924864732884663, 'left_arm_gripper_right_link/left_arm_link4': 0.08323009895147937, 'left_arm_gripper_right_link/left_arm_link5': 0.05502840023442946, 'left_arm_gripper_right_link/right_arm_link1': 0.5999016037862208, 'left_arm_gripper_right_link/right_arm_link2': 0.6076060828586024, 'left_arm_gripper_right_link/right_arm_link3': 0.6274247911212343, 'left_arm_gripper_right_link/right_arm_link4': 0.6118812022720962, 'left_arm_gripper_right_link/right_arm_link5': 0.6017150051133049, 'left_arm_gripper_right_link/right_arm_link6': 0.6115349047650276, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5690733347779896, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5754765376677847, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.6098338017877042, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5991842343509115, 'left_arm_gripper_camera_base_link/lift_link': 0.4449103259868982, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.6337273858029278, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.6535744890176183, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.45355779769192645, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.39257369688421434, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.16538975237828613, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.08408406476504482, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.0718227791448695, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.6413535808776253, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.6486376761300472, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.6676807127981012, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.6509288901942647, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.6396081421150418, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.6494701129348316, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.6053841015593521, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.6108788192591506, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6399749794398871, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.6334979351178291, 'table': 0.024629635750393564, 'bottle_depth': 0.007574727427538736}, 'fk_chain': [{'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'chassis_base_joint'}, {'local': [[1.0, 0.0, 0.0, -0.0385], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.7800001525878906], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'lift_joint'}, {'local': [[1.0, 0.0, 0.0, 0.2305], [0.0, 1.0, 0.0, 0.266], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_frame_joint'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_connector'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0613], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint1'}, {'local': [[1.0, 0.0, 0.0, 0.025], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0542], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint2'}, {'local': [[1.0, 0.0, 0.0, -0.26], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint3'}, {'local': [[1.0, 0.0, 0.0, 0.2315], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.075], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint4'}, {'local': [[1.0, 0.0, 0.0, 0.0825], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.085], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint5'}, {'local': [[1.0, 0.0, 0.0, 0.0395], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, -0.0945], [0.0, 0.0, 0.0, 1.0]], 'axis': [1.0, 0.0, 0.0], 'joint': 'left_arm_joint6'}, {'local': [[1.0, 1.3010426069826053e-18, -7.434238771461543e-17, -5.551115123125783e-17], [1.3010426069826053e-18, 1.0, 0.0, 2.42861286636753e-17], [7.926195507226841e-17, -3.469446951953614e-18, 1.0, 2.220446049250313e-16], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_gripper_connector'}], 'tip_offset': [0.217, 0.0, -0.01], 'measured_start_tcp': [0.815107125340626, 0.22926351116473068, 0.786521384210532]}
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
