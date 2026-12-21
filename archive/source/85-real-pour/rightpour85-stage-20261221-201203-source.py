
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
 take='rightpour85-stage-20261221-201203'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.01125335693359375, 'left_arm_joint1': -0.10948657989501953, 'left_arm_joint2': 0.007477760314941406, 'left_arm_joint3': -0.033939361572265625, 'left_arm_joint4': 0.050927162170410156, 'left_arm_joint5': 0.042916297912597656, 'left_arm_joint6': 0.08411502838134766, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.42049694061279297, 'right_arm_joint2': 0.013613700866699219, 'right_arm_joint3': -0.01974964141845703, 'right_arm_joint4': 0.12150001525878906, 'right_arm_joint5': 0.01239776611328125, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': 0.00018310546875}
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
  plan={'target_q': [-0.07098552686574179, 0.8978637952133686, -0.5426505165206879, -0.0927829308818077, 0.06856288928774784, -0.018401241319984024], 'start': {'left_arm_gripper': 0.01125335693359375, 'left_arm_joint1': -0.10948657989501953, 'left_arm_joint2': 0.007477760314941406, 'left_arm_joint3': -0.033939361572265625, 'left_arm_joint4': 0.050927162170410156, 'left_arm_joint5': 0.042916297912597656, 'left_arm_joint6': 0.08411502838134766, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.42049694061279297, 'right_arm_joint2': 0.013613700866699219, 'right_arm_joint3': -0.01974964141845703, 'right_arm_joint4': 0.12150001525878906, 'right_arm_joint5': 0.01239776611328125, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': 0.00018310546875}, 'source': 'postdocker85-20261221-200931', 'goal': [0.62, 0.253, 0.982], 'distances_m': {'left_arm_link1/head_yaw_link': 0.3051550684920657, 'left_arm_link1/head_pitch_link': 0.3300815352919079, 'left_arm_link1/right_arm_link1': 0.431450216976581, 'left_arm_link1/right_arm_link2': 0.39576858244144547, 'left_arm_link1/right_arm_link3': 0.3883160535855223, 'left_arm_link1/right_arm_link4': 0.4386637621221894, 'left_arm_link1/right_arm_link5': 0.4842592399340147, 'left_arm_link1/right_arm_link6': 0.5198168944952343, 'left_arm_link1/right_arm_gripper_base_link': 0.5103571145646656, 'left_arm_link1/right_arm_gripper_left_link': 0.5333494278258557, 'left_arm_link1/right_arm_gripper_right_link': 0.575123126986846, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5694380909876076, 'left_arm_link2/lift_link': 0.01836695281551277, 'left_arm_link2/head_yaw_link': 0.20314864803842592, 'left_arm_link2/head_pitch_link': 0.21358050542481258, 'left_arm_link2/right_arm_link1': 0.4390032893564735, 'left_arm_link2/right_arm_link2': 0.3719150805049793, 'left_arm_link2/right_arm_link3': 0.3661683209140561, 'left_arm_link2/right_arm_link4': 0.4453913523592939, 'left_arm_link2/right_arm_link5': 0.4901116320927, 'left_arm_link2/right_arm_link6': 0.5249260502809461, 'left_arm_link2/right_arm_gripper_base_link': 0.515398936519459, 'left_arm_link2/right_arm_gripper_left_link': 0.5371208094331683, 'left_arm_link2/right_arm_gripper_right_link': 0.5796362258848191, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5731930391181421, 'left_arm_link3/lift_link': 0.10942583905390661, 'left_arm_link3/head_yaw_link': 0.1854735925682385, 'left_arm_link3/head_pitch_link': 0.18263218077637017, 'left_arm_link3/left_arm_link1': 0.031539111391277956, 'left_arm_link3/right_arm_link1': 0.4539778861005243, 'left_arm_link3/right_arm_link2': 0.3677144021889183, 'left_arm_link3/right_arm_link3': 0.3614844369894199, 'left_arm_link3/right_arm_link4': 0.4472321332838533, 'left_arm_link3/right_arm_link5': 0.4960046800490094, 'left_arm_link3/right_arm_link6': 0.5327921271268098, 'left_arm_link3/right_arm_gripper_base_link': 0.5249757069811106, 'left_arm_link3/right_arm_gripper_left_link': 0.5427683071478833, 'left_arm_link3/right_arm_gripper_right_link': 0.5873121240735649, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5696339088174808, 'left_arm_link4/lift_link': 0.10064555002939013, 'left_arm_link4/head_yaw_link': 0.22096274498827506, 'left_arm_link4/head_pitch_link': 0.23440379065751704, 'left_arm_link4/left_arm_link1': 0.019631212052031013, 'left_arm_link4/left_arm_link2': 0.005959907316263118, 'left_arm_link4/right_arm_link1': 0.4467607605140822, 'left_arm_link4/right_arm_link2': 0.4065794850264973, 'left_arm_link4/right_arm_link3': 0.3959627162488498, 'left_arm_link4/right_arm_link4': 0.4399786338872468, 'left_arm_link4/right_arm_link5': 0.4867608227757588, 'left_arm_link4/right_arm_link6': 0.5232873387252693, 'left_arm_link4/right_arm_gripper_base_link': 0.5155923819563705, 'left_arm_link4/right_arm_gripper_left_link': 0.5317525284513368, 'left_arm_link4/right_arm_gripper_right_link': 0.5773582827901835, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5593008923788039, 'left_arm_link5/lift_link': 0.10473578663234824, 'left_arm_link5/head_yaw_link': 0.24836955074910183, 'left_arm_link5/head_pitch_link': 0.25605465658643867, 'left_arm_link5/left_arm_link1': 0.03654852776825105, 'left_arm_link5/left_arm_link2': 0.017297177658455086, 'left_arm_link5/left_arm_link3': 0.02080892221868718, 'left_arm_link5/right_arm_link1': 0.4559412643751824, 'left_arm_link5/right_arm_link2': 0.44120228530870015, 'left_arm_link5/right_arm_link3': 0.42966036861404716, 'left_arm_link5/right_arm_link4': 0.4469898295562693, 'left_arm_link5/right_arm_link5': 0.4883949422766109, 'left_arm_link5/right_arm_link6': 0.5206470360443698, 'left_arm_link5/right_arm_gripper_base_link': 0.512575608392247, 'left_arm_link5/right_arm_gripper_left_link': 0.528492364875692, 'left_arm_link5/right_arm_gripper_right_link': 0.573850647164333, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5597860274267031, 'left_arm_link6/lift_link': 0.12764389430381035, 'left_arm_link6/head_yaw_link': 0.31271942405582465, 'left_arm_link6/head_pitch_link': 0.32558959681088295, 'left_arm_link6/left_arm_link1': 0.07944672054482915, 'left_arm_link6/left_arm_link2': 0.06497476632273073, 'left_arm_link6/left_arm_link3': 0.09054276567091045, 'left_arm_link6/left_arm_link4': 0.029196379835934923, 'left_arm_link6/right_arm_link1': 0.47219948182898347, 'left_arm_link6/right_arm_link2': 0.47124985344375786, 'left_arm_link6/right_arm_link3': 0.4659741375879955, 'left_arm_link6/right_arm_link4': 0.46616014883988344, 'left_arm_link6/right_arm_link5': 0.500866875125688, 'left_arm_link6/right_arm_link6': 0.5315910747099245, 'left_arm_link6/right_arm_gripper_base_link': 0.5234075660689008, 'left_arm_link6/right_arm_gripper_left_link': 0.5388452481490102, 'left_arm_link6/right_arm_gripper_right_link': 0.5844463946638581, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5705220915902909, 'left_arm_gripper_base_link/lift_link': 0.11864572421357134, 'left_arm_gripper_base_link/head_yaw_link': 0.29958280264919585, 'left_arm_gripper_base_link/head_pitch_link': 0.31253307123389523, 'left_arm_gripper_base_link/left_arm_link1': 0.07398817967057697, 'left_arm_gripper_base_link/left_arm_link2': 0.06424627896088687, 'left_arm_gripper_base_link/left_arm_link3': 0.09459477017831452, 'left_arm_gripper_base_link/left_arm_link4': 0.020439138774508692, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774776243, 'left_arm_gripper_base_link/right_arm_link1': 0.456021087343744, 'left_arm_gripper_base_link/right_arm_link2': 0.4623685295696516, 'left_arm_gripper_base_link/right_arm_link3': 0.4589558926023313, 'left_arm_gripper_base_link/right_arm_link4': 0.4533580481100845, 'left_arm_gripper_base_link/right_arm_link5': 0.4791100238882365, 'left_arm_gripper_base_link/right_arm_link6': 0.5035251744507114, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.4943067243809659, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5030795663697324, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5515726965652259, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5358619157712295, 'left_arm_gripper_left_link/lift_link': 0.16373664056883955, 'left_arm_gripper_left_link/head_yaw_link': 0.3738817050763, 'left_arm_gripper_left_link/head_pitch_link': 0.387947164767977, 'left_arm_gripper_left_link/left_arm_link1': 0.12583266937742163, 'left_arm_gripper_left_link/left_arm_link2': 0.11663446749247439, 'left_arm_gripper_left_link/left_arm_link3': 0.14566614566244498, 'left_arm_gripper_left_link/left_arm_link4': 0.08240571020149426, 'left_arm_gripper_left_link/left_arm_link5': 0.055009601969482236, 'left_arm_gripper_left_link/right_arm_link1': 0.5144220793442429, 'left_arm_gripper_left_link/right_arm_link2': 0.5210734385702941, 'left_arm_gripper_left_link/right_arm_link3': 0.5184739053433126, 'left_arm_gripper_left_link/right_arm_link4': 0.5120458648770231, 'left_arm_gripper_left_link/right_arm_link5': 0.5387162025746043, 'left_arm_gripper_left_link/right_arm_link6': 0.560763608896958, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.549152875596577, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.5554274515145423, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6056434571401154, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.5869727097747165, 'left_arm_gripper_right_link/lift_link': 0.1608468311960644, 'left_arm_gripper_right_link/head_yaw_link': 0.34154710526423543, 'left_arm_gripper_right_link/head_pitch_link': 0.359994491262231, 'left_arm_gripper_right_link/left_arm_link1': 0.12693550420695374, 'left_arm_gripper_right_link/left_arm_link2': 0.1169939293199949, 'left_arm_gripper_right_link/left_arm_link3': 0.14870869057766908, 'left_arm_gripper_right_link/left_arm_link4': 0.0831597137755647, 'left_arm_gripper_right_link/left_arm_link5': 0.05500296664277609, 'left_arm_gripper_right_link/right_arm_link1': 0.4628561213252643, 'left_arm_gripper_right_link/right_arm_link2': 0.4691923954991128, 'left_arm_gripper_right_link/right_arm_link3': 0.4682596121337637, 'left_arm_gripper_right_link/right_arm_link4': 0.461792338936712, 'left_arm_gripper_right_link/right_arm_link5': 0.4862166713870726, 'left_arm_gripper_right_link/right_arm_link6': 0.5105546224594499, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5012617182813708, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5104507363201152, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.5587242910567471, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5435826220706639, 'left_arm_gripper_camera_base_link/lift_link': 0.19882223114242217, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.35296035924799724, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.36736917620093656, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.1594599129140918, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.1484887349706074, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.16572590189879202, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.08396036262395459, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07179524692245653, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.49411544443413263, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.5006805752325619, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.49813262810462994, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.4915167815190494, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.512081247920933, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.5350016316491961, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.5252171137745025, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.5322435024202505, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.5815463163006405, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.5626487002614885}, 'min_arm_height': 0.8370001533731818}
  from x2robot.sdk import JointPositions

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
  goal=plan['target_q']
  delta=[end-start[n] for n,end in zip(names,goal)]
  steps=max(40, int(max(map(abs,delta))/.0024)+1)
  guard()
  log('begin',stage='left_approach_high',start=start,target=goal,steps=steps)
  for i in range(steps+1):
      tick=time.monotonic()
      guard()
      x=i/steps
      u=x**3*(10-15*x+6*x*x)
      row=[start[n]+u*d for n,d in zip(names,delta)]
      reply=r.left_arm.set_joint_positions(JointPositions(positions=row),timeout=.6)
      assert reply.is_success,'joint command refused'
      if i%4==0 or i==steps:
          state=obs()
          actual=state['joints']
          error=max(abs(actual[n]-v) for n,v in zip(names,row))
          log('move_feedback',seq=i,error=error,readback=state)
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
  assert err<.025,'approach endpoint did not settle'
  log('left_high_accepted',readback=state)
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
