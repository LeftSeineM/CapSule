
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
 take='rightpour85-stage-20261221-203127'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.09031105041503906, 'left_arm_joint2': 1.9720964431762695, 'left_arm_joint3': -0.7341909408569336, 'left_arm_joint4': -0.8226518630981445, 'left_arm_joint5': 0.08678531646728516, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4005546569824219, 'right_arm_joint2': 0.03087139129638672, 'right_arm_joint3': -0.02089977264404297, 'right_arm_joint4': 0.12531471252441406, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00054931640625, 'head_yaw_joint': -0.00018310546875}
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
  plan={'op': 'move', 'stage': 'left_raise_for_body_alignment', 'nodes': [[-0.09031105041503906, 1.9720964431762695, -0.7341909408569336, -0.8226518630981445, 0.08678531646728516, -0.01735687255859375], [-0.09031105041434113, 1.9630248547694875, -0.7363642481909034, -0.8114069673585073, 0.08678531646582134, -0.01735687255831534], [-0.0903110504144116, 1.9540432918465342, -0.7386551981121404, -0.8001344545142491, 0.08678531646591114, -0.017356872558346045], [-0.09031105041441044, 1.9451534002252084, -0.7410633406782086, -0.7888364203268021, 0.08678531646593655, -0.017356872558348124], [-0.09031105041443789, 1.9363567754371052, -0.7435882087911599, -0.7775149274256983, 0.08678531646598382, -0.017356872558358414], [-0.09031105041444552, 1.927654961554458, -0.7462293190917602, -0.7661720032424113, 0.08678531646601746, -0.017356872558361623], [-0.09031105041448681, 1.9190494501583657, -0.7489861728864777, -0.7548096380516333, 0.08678531646607847, -0.017356872558381066], [-0.09031105041451204, 1.9105416794355077, -0.7518582570904193, -0.7434297831247311, 0.08678531646612532, -0.017356872558388154]], 'target_q': [-0.09031105041451204, 1.9105416794355077, -0.7518582570904193, -0.7434297831247311, 0.08678531646612532, -0.017356872558388154], 'goal': [0.766193609105342, 0.2361523907802, 0.8043432876826162], 'start': {'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.09031105041503906, 'left_arm_joint2': 1.9720964431762695, 'left_arm_joint3': -0.7341909408569336, 'left_arm_joint4': -0.8226518630981445, 'left_arm_joint5': 0.08678531646728516, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4005546569824219, 'right_arm_joint2': 0.03087139129638672, 'right_arm_joint3': -0.02089977264404297, 'right_arm_joint4': 0.12531471252441406, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00054931640625, 'head_yaw_joint': -0.00018310546875}, 'source': 'postdocker85-20261221-203055', 'distances_m': {'left_arm_link1/head_yaw_link': 0.3055379881212544, 'left_arm_link1/head_pitch_link': 0.33042967812738416, 'left_arm_link1/right_arm_link1': 0.43234290067987186, 'left_arm_link1/right_arm_link2': 0.40104066331595006, 'left_arm_link1/right_arm_link3': 0.39354245401931853, 'left_arm_link1/right_arm_link4': 0.4399235752781306, 'left_arm_link1/right_arm_link5': 0.4841574578875479, 'left_arm_link1/right_arm_link6': 0.5186544295720728, 'left_arm_link1/right_arm_gripper_base_link': 0.5088755500347375, 'left_arm_link1/right_arm_gripper_left_link': 0.5307751117513162, 'left_arm_link1/right_arm_gripper_right_link': 0.5731761582417647, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.567138447255257, 'left_arm_link2/lift_link': 0.019331881573666568, 'left_arm_link2/head_yaw_link': 0.22949970025004263, 'left_arm_link2/head_pitch_link': 0.21700382365610055, 'left_arm_link2/right_arm_link1': 0.43997193906380466, 'left_arm_link2/right_arm_link2': 0.41473228267024836, 'left_arm_link2/right_arm_link3': 0.40717750921464224, 'left_arm_link2/right_arm_link4': 0.44466994034623347, 'left_arm_link2/right_arm_link5': 0.48540286072917, 'left_arm_link2/right_arm_link6': 0.5185457339509945, 'left_arm_link2/right_arm_gripper_base_link': 0.5108850085778596, 'left_arm_link2/right_arm_gripper_left_link': 0.5288812085503242, 'left_arm_link2/right_arm_gripper_right_link': 0.5732842596852582, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5595913675477057, 'left_arm_link3/lift_link': 0.18628357228281436, 'left_arm_link3/head_yaw_link': 0.2259832106501418, 'left_arm_link3/head_pitch_link': 0.21548543489855526, 'left_arm_link3/left_arm_link1': 0.19198644816330043, 'left_arm_link3/right_arm_link1': 0.4851613327956545, 'left_arm_link3/right_arm_link2': 0.4824827099817441, 'left_arm_link3/right_arm_link3': 0.45872694782007756, 'left_arm_link3/right_arm_link4': 0.45793689623222766, 'left_arm_link3/right_arm_link5': 0.48815436171511245, 'left_arm_link3/right_arm_link6': 0.5191671470462756, 'left_arm_link3/right_arm_gripper_base_link': 0.5036665056689759, 'left_arm_link3/right_arm_gripper_left_link': 0.5095030811001603, 'left_arm_link3/right_arm_gripper_right_link': 0.5607508996925679, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5405758200160713, 'left_arm_link4/lift_link': 0.21180607545051028, 'left_arm_link4/head_yaw_link': 0.385143482516268, 'left_arm_link4/head_pitch_link': 0.40457005717616823, 'left_arm_link4/left_arm_link1': 0.19716749452490082, 'left_arm_link4/left_arm_link2': 0.1597829463778599, 'left_arm_link4/right_arm_link1': 0.48348827093028646, 'left_arm_link4/right_arm_link2': 0.4887024247673834, 'left_arm_link4/right_arm_link3': 0.4944897794130033, 'left_arm_link4/right_arm_link4': 0.48564806764266216, 'left_arm_link4/right_arm_link5': 0.500265818661388, 'left_arm_link4/right_arm_link6': 0.5166720320599012, 'left_arm_link4/right_arm_gripper_base_link': 0.499970531177637, 'left_arm_link4/right_arm_gripper_left_link': 0.5057355478673075, 'left_arm_link4/right_arm_gripper_right_link': 0.5570941279576073, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5382446861291753, 'left_arm_link5/lift_link': 0.2575845177151591, 'left_arm_link5/head_yaw_link': 0.4556360644150884, 'left_arm_link5/head_pitch_link': 0.4729922722981983, 'left_arm_link5/left_arm_link1': 0.265268381671569, 'left_arm_link5/left_arm_link2': 0.23087289739995276, 'left_arm_link5/left_arm_link3': 0.020820794877926842, 'left_arm_link5/right_arm_link1': 0.517291624150765, 'left_arm_link5/right_arm_link2': 0.5236523699577057, 'left_arm_link5/right_arm_link3': 0.5344557430831083, 'left_arm_link5/right_arm_link4': 0.5224510490981674, 'left_arm_link5/right_arm_link5': 0.5305446364315706, 'left_arm_link5/right_arm_link6': 0.5416936742071566, 'left_arm_link5/right_arm_gripper_base_link': 0.5156916107404392, 'left_arm_link5/right_arm_gripper_left_link': 0.5209557814467235, 'left_arm_link5/right_arm_gripper_right_link': 0.5740039424524944, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5506234320531898, 'left_arm_link6/lift_link': 0.30863338766297055, 'left_arm_link6/head_yaw_link': 0.5218850730055601, 'left_arm_link6/head_pitch_link': 0.5435053716224828, 'left_arm_link6/left_arm_link1': 0.3189037391961723, 'left_arm_link6/left_arm_link2': 0.30409833960621485, 'left_arm_link6/left_arm_link3': 0.09012164326626727, 'left_arm_link6/left_arm_link4': 0.02924929525775599, 'left_arm_link6/right_arm_link1': 0.554481899918146, 'left_arm_link6/right_arm_link2': 0.5616922504909801, 'left_arm_link6/right_arm_link3': 0.5760512910978215, 'left_arm_link6/right_arm_link4': 0.5626308290281506, 'left_arm_link6/right_arm_link5': 0.565220222604601, 'left_arm_link6/right_arm_link6': 0.5758696342511649, 'left_arm_link6/right_arm_gripper_base_link': 0.5440596210582306, 'left_arm_link6/right_arm_gripper_left_link': 0.5496680382055593, 'left_arm_link6/right_arm_gripper_right_link': 0.5998617164884098, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5781801396121519, 'left_arm_gripper_base_link/lift_link': 0.30674699804090716, 'left_arm_gripper_base_link/head_yaw_link': 0.5221110715192996, 'left_arm_gripper_base_link/head_pitch_link': 0.544044678423948, 'left_arm_gripper_base_link/left_arm_link1': 0.3168422195219873, 'left_arm_gripper_base_link/left_arm_link2': 0.30761748033483277, 'left_arm_gripper_base_link/left_arm_link3': 0.09393050580835462, 'left_arm_gripper_base_link/left_arm_link4': 0.020487518575762108, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774775827, 'left_arm_gripper_base_link/right_arm_link1': 0.5439751626045783, 'left_arm_gripper_base_link/right_arm_link2': 0.5513375927893124, 'left_arm_gripper_base_link/right_arm_link3': 0.5682160821344584, 'left_arm_gripper_base_link/right_arm_link4': 0.5542446296474333, 'left_arm_gripper_base_link/right_arm_link5': 0.5565560369388881, 'left_arm_gripper_base_link/right_arm_link6': 0.566992370575546, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5339391016520072, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5400055754350426, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5894201659933181, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5693624488413521, 'left_arm_gripper_left_link/lift_link': 0.35880526827696363, 'left_arm_gripper_left_link/head_yaw_link': 0.5886121152630039, 'left_arm_gripper_left_link/head_pitch_link': 0.6099810132738824, 'left_arm_gripper_left_link/left_arm_link1': 0.3690198611371836, 'left_arm_gripper_left_link/left_arm_link2': 0.35814808891677413, 'left_arm_gripper_left_link/left_arm_link3': 0.14511514636272796, 'left_arm_gripper_left_link/left_arm_link4': 0.08363799159667965, 'left_arm_gripper_left_link/left_arm_link5': 0.055000507896111876, 'left_arm_gripper_left_link/right_arm_link1': 0.6077924580544657, 'left_arm_gripper_left_link/right_arm_link2': 0.6157452870049968, 'left_arm_gripper_left_link/right_arm_link3': 0.6339715967505378, 'left_arm_gripper_left_link/right_arm_link4': 0.6194316342642544, 'left_arm_gripper_left_link/right_arm_link5': 0.6179794836658695, 'left_arm_gripper_left_link/right_arm_link6': 0.6281457642379001, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.5914565613429461, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.5975550641124847, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6434581036711299, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.6252438223069724, 'left_arm_gripper_right_link/lift_link': 0.36207370462027555, 'left_arm_gripper_right_link/head_yaw_link': 0.5704508789120495, 'left_arm_gripper_right_link/head_pitch_link': 0.5941011346745066, 'left_arm_gripper_right_link/left_arm_link1': 0.3739884463172762, 'left_arm_gripper_right_link/left_arm_link2': 0.36245841083959796, 'left_arm_gripper_right_link/left_arm_link3': 0.14926670910418988, 'left_arm_gripper_right_link/left_arm_link4': 0.08321956382610732, 'left_arm_gripper_right_link/left_arm_link5': 0.055030767902560264, 'left_arm_gripper_right_link/right_arm_link1': 0.5728579527501139, 'left_arm_gripper_right_link/right_arm_link2': 0.58120423857024, 'left_arm_gripper_right_link/right_arm_link3': 0.5999976746081377, 'left_arm_gripper_right_link/right_arm_link4': 0.5850196729029319, 'left_arm_gripper_right_link/right_arm_link5': 0.5813722303149256, 'left_arm_gripper_right_link/right_arm_link6': 0.5914113739570855, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5535229153109451, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.559618806945848, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.6042541668153547, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.586899121770978, 'left_arm_gripper_camera_base_link/lift_link': 0.39156710620264884, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.5960356996370282, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.616780960367708, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.40051390009115834, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.3795246168369285, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.1653670131737811, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.08408142920290694, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182268678388569, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.6107418437171502, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.6190347509778857, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.6367441971666179, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.6217601684848815, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.6148778211262135, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.6249226652636289, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.5849504602755362, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.591085605187587, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.630242489113919, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.615902411320717, 'table': 0.02513641751196094, 'bottle_depth': 0.012155973925704059}, 'fk_chain': [{'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'chassis_base_joint'}, {'local': [[1.0, 0.0, 0.0, -0.0385], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.7800001525878906], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'lift_joint'}, {'local': [[1.0, 0.0, 0.0, 0.2305], [0.0, 1.0, 0.0, 0.266], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_frame_joint'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_connector'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0613], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint1'}, {'local': [[1.0, 0.0, 0.0, 0.025], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0542], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint2'}, {'local': [[1.0, 0.0, 0.0, -0.26], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint3'}, {'local': [[1.0, 0.0, 0.0, 0.2315], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.075], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint4'}, {'local': [[1.0, 0.0, 0.0, 0.0825], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.085], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint5'}, {'local': [[1.0, 0.0, 0.0, 0.0395], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, -0.0945], [0.0, 0.0, 0.0, 1.0]], 'axis': [1.0, 0.0, 0.0], 'joint': 'left_arm_joint6'}, {'local': [[0.9999999999999999, 0.0, 1.1750041044311654e-17, -1.1102230246251565e-16], [1.734723475976807e-18, 1.0, -3.469446951953614e-18, 6.938893903907228e-18], [9.283481101907132e-18, 0.0, 1.0, 2.220446049250313e-16], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_gripper_connector'}], 'tip_offset': [0.217, 0.0, -0.01], 'measured_start_tcp': [0.766193609105342, 0.2361523907802, 0.7863432876826162]}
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
