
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
 take='rightpour85-stage-20261221-202637'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.08954429626464844, 'left_arm_joint2': 1.9410333633422852, 'left_arm_joint3': -0.5474319458007812, 'left_arm_joint4': -1.0297927856445312, 'left_arm_joint5': 0.08640384674072266, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4009380340576172, 'right_arm_joint2': 0.023584365844726562, 'right_arm_joint3': -0.020516395568847656, 'right_arm_joint4': 0.12417030334472656, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}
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
  plan={'op': 'move', 'stage': 'left_raise_10mm', 'nodes': [[-0.08954429626464844, 1.9410333633422852, -0.5474319458007812, -1.0297927856445312, 0.08640384674072266, -0.01735687255859375], [-0.08954429626464831, 1.9387981863293318, -0.5477234724109523, -1.0272660820214072, 0.0864038467407225, -0.01735687255859369], [-0.08954429626464835, 1.9365666064577804, -0.5480201340149117, -1.024737840545896, 0.08640384674072255, -0.017356872558593698], [-0.0895442962646482, 1.9343386476271338, -0.5483219267151935, -1.0222080890149674, 0.08640384674072239, -0.017356872558593663], [-0.08954429626464809, 1.9321143336263658, -0.5486288465533206, -1.0196768551760724, 0.08640384674072228, -0.01735687255859361], [-0.08954429626464849, 1.9298936881325428, -0.5489408895101597, -1.0171441667254106, 0.08640384674072267, -0.017356872558593764], [-0.08954429626464833, 1.9276767347094663, -0.5492580515063212, -1.0146100513061722, 0.08640384674072249, -0.017356872558593688], [-0.08954429626464831, 1.9254634968063098, -0.5495803284025071, -1.0120745365068295, 0.0864038467407225, -0.017356872558593705], [-0.08954429626464823, 1.9232539977563015, -0.5499077159999265, -1.0095376498594026, 0.08640384674072242, -0.017356872558593656], [-0.08954429626464831, 1.9210482607754, -0.5502402100406578, -1.0069994188377698, 0.0864038467407225, -0.017356872558593677], [-0.08954429626464816, 1.9188463089610133, -0.5505778062080652, -1.004459870855975, 0.08640384674072235, -0.01735687255859365], [-0.08954429626464824, 1.9166481652906946, -0.5509205001271748, -1.0019190332665473, 0.08640384674072242, -0.01735687255859367], [-0.08954429626464837, 1.9144538526209138, -0.5512682873650991, -0.999376933358842, 0.08640384674072253, -0.01735687255859371], [-0.08954429626464837, 1.9122633936857718, -0.5516211634314301, -0.996833598357369, 0.08640384674072255, -0.017356872558593715], [-0.08954429626464872, 1.9100768110958066, -0.5519791237786535, -0.9942890554201803, 0.08640384674072286, -0.017356872558593837], [-0.08954429626464826, 1.9078941273367744, -0.5523421638025738, -0.9917433316372277, 0.08640384674072246, -0.01735687255859368], [-0.08954429626464845, 1.9057153647684437, -0.5527102788427154, -0.9891964540287554, 0.08640384674072263, -0.01735687255859374], [-0.0895442962646485, 1.9035405456234404, -0.5530834641827664, -0.9866484495437013, 0.0864038467407227, -0.01735687255859378], [-0.08954429626464837, 1.9013696920060892, -0.5534617150510034, -0.984099345058113, 0.08640384674072256, -0.017356872558593726], [-0.08954429626464852, 1.899202825891264, -0.5538450266207081, -0.9815491673735829, 0.08640384674072271, -0.017356872558593774], [-0.0895442962646485, 1.897039969123283, -0.5542333940106288, -0.9789979432156815, 0.08640384674072267, -0.01735687255859377]], 'target_q': [-0.0895442962646485, 1.897039969123283, -0.5542333940106288, -0.9789979432156815, 0.08640384674072267, -0.01735687255859377], 'goal': [0.7344924589672144, 0.23934309480182095, 0.7947123929443751], 'start': {'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.08954429626464844, 'left_arm_joint2': 1.9410333633422852, 'left_arm_joint3': -0.5474319458007812, 'left_arm_joint4': -1.0297927856445312, 'left_arm_joint5': 0.08640384674072266, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4009380340576172, 'right_arm_joint2': 0.023584365844726562, 'right_arm_joint3': -0.020516395568847656, 'right_arm_joint4': 0.12417030334472656, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}, 'source': 'postdocker85-20261221-202601', 'distances_m': {'left_arm_link1/head_yaw_link': 0.3055536234403553, 'left_arm_link1/head_pitch_link': 0.33044406293236556, 'left_arm_link1/right_arm_link1': 0.43236042975090117, 'left_arm_link1/right_arm_link2': 0.40077415622061885, 'left_arm_link1/right_arm_link3': 0.39328804299593917, 'left_arm_link1/right_arm_link4': 0.4397284333746378, 'left_arm_link1/right_arm_link5': 0.4840318817314271, 'left_arm_link1/right_arm_link6': 0.5186115242576049, 'left_arm_link1/right_arm_gripper_base_link': 0.5088996594089206, 'left_arm_link1/right_arm_gripper_left_link': 0.5308127553975781, 'left_arm_link1/right_arm_gripper_right_link': 0.5732078617729223, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5670907568082708, 'left_arm_link2/lift_link': 0.019346133621304735, 'left_arm_link2/head_yaw_link': 0.22776755977803279, 'left_arm_link2/head_pitch_link': 0.2150107899569801, 'left_arm_link2/right_arm_link1': 0.439984927509018, 'left_arm_link2/right_arm_link2': 0.41464733911590185, 'left_arm_link2/right_arm_link3': 0.407088155508291, 'left_arm_link2/right_arm_link4': 0.4445252209231412, 'left_arm_link2/right_arm_link5': 0.48550790748644984, 'left_arm_link2/right_arm_link6': 0.5189697168327287, 'left_arm_link2/right_arm_gripper_base_link': 0.511373356995135, 'left_arm_link2/right_arm_gripper_left_link': 0.5297428630351503, 'left_arm_link2/right_arm_gripper_right_link': 0.573944977893084, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5605048892108294, 'left_arm_link3/lift_link': 0.16489687256648816, 'left_arm_link3/head_yaw_link': 0.22422250054792864, 'left_arm_link3/head_pitch_link': 0.21335598999672062, 'left_arm_link3/left_arm_link1': 0.15315843419113004, 'left_arm_link3/right_arm_link1': 0.47550864577781604, 'left_arm_link3/right_arm_link2': 0.48083184902178433, 'left_arm_link3/right_arm_link3': 0.4584043895177128, 'left_arm_link3/right_arm_link4': 0.4579018119458923, 'left_arm_link3/right_arm_link5': 0.4872137310075877, 'left_arm_link3/right_arm_link6': 0.5147188162688235, 'left_arm_link3/right_arm_gripper_base_link': 0.501953222498545, 'left_arm_link3/right_arm_gripper_left_link': 0.5079633631922786, 'left_arm_link3/right_arm_gripper_right_link': 0.5584443180547596, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5403243833533199, 'left_arm_link4/lift_link': 0.16896557539876353, 'left_arm_link4/head_yaw_link': 0.37293633974133433, 'left_arm_link4/head_pitch_link': 0.39400529244735655, 'left_arm_link4/left_arm_link1': 0.15557037556259148, 'left_arm_link4/left_arm_link2': 0.13353580450938163, 'left_arm_link4/right_arm_link1': 0.471270702605663, 'left_arm_link4/right_arm_link2': 0.4762204641432243, 'left_arm_link4/right_arm_link3': 0.48179252446926224, 'left_arm_link4/right_arm_link4': 0.47412044358926, 'left_arm_link4/right_arm_link5': 0.492823666330092, 'left_arm_link4/right_arm_link6': 0.5119450377816963, 'left_arm_link4/right_arm_gripper_base_link': 0.498992635453848, 'left_arm_link4/right_arm_gripper_left_link': 0.5053677063407369, 'left_arm_link4/right_arm_gripper_right_link': 0.5557158317823192, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5382340890598881, 'left_arm_link5/lift_link': 0.2191263089287273, 'left_arm_link5/head_yaw_link': 0.43655799051724187, 'left_arm_link5/head_pitch_link': 0.45315444878520883, 'left_arm_link5/left_arm_link1': 0.22957633679200656, 'left_arm_link5/left_arm_link2': 0.2048063988699992, 'left_arm_link5/left_arm_link3': 0.020820363852337646, 'left_arm_link5/right_arm_link1': 0.5025316282343434, 'left_arm_link5/right_arm_link2': 0.5079939946136972, 'left_arm_link5/right_arm_link3': 0.5198878260873123, 'left_arm_link5/right_arm_link4': 0.508233573562409, 'left_arm_link5/right_arm_link5': 0.5213826790160934, 'left_arm_link5/right_arm_link6': 0.5329502718891119, 'left_arm_link5/right_arm_gripper_base_link': 0.509823204801439, 'left_arm_link5/right_arm_gripper_left_link': 0.5157342478141097, 'left_arm_link5/right_arm_gripper_right_link': 0.5681003324281453, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5481404670708708, 'left_arm_link6/lift_link': 0.2718027836653138, 'left_arm_link6/head_yaw_link': 0.5049186404454411, 'left_arm_link6/head_pitch_link': 0.5278316633207211, 'left_arm_link6/left_arm_link1': 0.2845151221239959, 'left_arm_link6/left_arm_link2': 0.27425322226113785, 'left_arm_link6/left_arm_link3': 0.09013895149237923, 'left_arm_link6/left_arm_link4': 0.029249202793715273, 'left_arm_link6/right_arm_link1': 0.5382744214450298, 'left_arm_link6/right_arm_link2': 0.5447613940156768, 'left_arm_link6/right_arm_link3': 0.5606096637694151, 'left_arm_link6/right_arm_link4': 0.5475017207951643, 'left_arm_link6/right_arm_link5': 0.5548595994131481, 'left_arm_link6/right_arm_link6': 0.5655947419043443, 'left_arm_link6/right_arm_gripper_base_link': 0.5362778478745631, 'left_arm_link6/right_arm_gripper_left_link': 0.5424278904123293, 'left_arm_link6/right_arm_gripper_right_link': 0.5942491998998146, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5735887510030727, 'left_arm_gripper_base_link/lift_link': 0.2709814348951551, 'left_arm_gripper_base_link/head_yaw_link': 0.5043200942580847, 'left_arm_gripper_base_link/head_pitch_link': 0.5273917515002747, 'left_arm_gripper_base_link/left_arm_link1': 0.2840819996475053, 'left_arm_gripper_base_link/left_arm_link2': 0.2747357758879033, 'left_arm_gripper_base_link/left_arm_link3': 0.09394326170473823, 'left_arm_gripper_base_link/left_arm_link4': 0.02048728975013199, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774775938, 'left_arm_gripper_base_link/right_arm_link1': 0.5285685647933306, 'left_arm_gripper_base_link/right_arm_link2': 0.535280043992786, 'left_arm_gripper_base_link/right_arm_link3': 0.5539455715721611, 'left_arm_gripper_base_link/right_arm_link4': 0.5403314034819436, 'left_arm_gripper_base_link/right_arm_link5': 0.5471146623617583, 'left_arm_gripper_base_link/right_arm_link6': 0.5577043141933371, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5272021515988935, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5335850908453237, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5843864822841712, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5645392763231298, 'left_arm_gripper_left_link/lift_link': 0.3234667776672852, 'left_arm_gripper_left_link/head_yaw_link': 0.5721513071837674, 'left_arm_gripper_left_link/head_pitch_link': 0.5947741408838388, 'left_arm_gripper_left_link/left_arm_link1': 0.33599140665940036, 'left_arm_gripper_left_link/left_arm_link2': 0.32688757969177895, 'left_arm_gripper_left_link/left_arm_link3': 0.1451237148185064, 'left_arm_gripper_left_link/left_arm_link4': 0.0836366137802075, 'left_arm_gripper_left_link/left_arm_link5': 0.05500165485648909, 'left_arm_gripper_left_link/right_arm_link1': 0.5913489183865005, 'left_arm_gripper_left_link/right_arm_link2': 0.5987606828184553, 'left_arm_gripper_left_link/right_arm_link3': 0.6184593616512764, 'left_arm_gripper_left_link/right_arm_link4': 0.6041823526274863, 'left_arm_gripper_left_link/right_arm_link5': 0.6068883539049682, 'left_arm_gripper_left_link/right_arm_link6': 0.6171213961024696, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.5825675472375313, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.5890879267868813, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.637011370843857, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.6189873875114381, 'left_arm_gripper_right_link/lift_link': 0.3265609496744963, 'left_arm_gripper_right_link/head_yaw_link': 0.5532007510199226, 'left_arm_gripper_right_link/head_pitch_link': 0.5782150843746434, 'left_arm_gripper_right_link/left_arm_link1': 0.34090566314609333, 'left_arm_gripper_right_link/left_arm_link2': 0.33128003392524813, 'left_arm_gripper_right_link/left_arm_link3': 0.14926195354251484, 'left_arm_gripper_right_link/left_arm_link4': 0.08322465270427386, 'left_arm_gripper_right_link/left_arm_link5': 0.055037411006267335, 'left_arm_gripper_right_link/right_arm_link1': 0.5555918761640374, 'left_arm_gripper_right_link/right_arm_link2': 0.5633677192854368, 'left_arm_gripper_right_link/right_arm_link3': 0.583772817793302, 'left_arm_gripper_right_link/right_arm_link4': 0.569037888927654, 'left_arm_gripper_right_link/right_arm_link5': 0.5698029990848904, 'left_arm_gripper_right_link/right_arm_link6': 0.5799141234963929, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5442665811128201, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5508209505329202, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.5981322680694248, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5804961484265767, 'left_arm_gripper_camera_base_link/lift_link': 0.354933867625398, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.5759498572989115, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.5978035778132389, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.3650963168060368, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.3531066834405984, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.16537489664850358, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.08408224058855944, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182268678388577, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.5913546261368176, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.5995237965695204, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.618052189554499, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.603270902773723, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.6005842787854678, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.6106813665084053, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.5732690800672056, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.5793535917568398, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6243500843927317, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.6067321513936491, 'table': 0.02352284915399605, 'bottle_depth': 0.029535255077031038}, 'fk_chain': [{'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'chassis_base_joint'}, {'local': [[1.0, 0.0, 0.0, -0.0385], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.7800001525878906], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'lift_joint'}, {'local': [[1.0, 0.0, 0.0, 0.2305], [0.0, 1.0, 0.0, 0.266], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_frame_joint'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_connector'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0613], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint1'}, {'local': [[1.0, 0.0, 0.0, 0.025], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0542], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint2'}, {'local': [[1.0, 0.0, 0.0, -0.26], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint3'}, {'local': [[1.0, 0.0, 0.0, 0.2315], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.075], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint4'}, {'local': [[1.0, 0.0, 0.0, 0.0825], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.085], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint5'}, {'local': [[1.0, 0.0, 0.0, 0.0395], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, -0.0945], [0.0, 0.0, 0.0, 1.0]], 'axis': [1.0, 0.0, 0.0], 'joint': 'left_arm_joint6'}, {'local': [[1.0, 8.673617379884035e-19, -9.507097799982267e-18, 5.551115123125783e-17], [4.336808689942018e-19, 1.0, 3.469446951953614e-18, -5.204170427930421e-18], [2.873135757086587e-17, 0.0, 1.0, -2.220446049250313e-16], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_gripper_connector'}], 'tip_offset': [0.217, 0.0, -0.01], 'measured_start_tcp': [0.7344924589672144, 0.23934309480182095, 0.7847123929443751]}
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
