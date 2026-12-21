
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
 take='rightpour85-stage-20261221-201553'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.07842350006103516, 'left_arm_joint2': 1.4191036224365234, 'left_arm_joint3': -0.21111106872558594, 'left_arm_joint4': -0.8829250335693359, 'left_arm_joint5': 0.06885623931884766, 'left_arm_joint6': -0.01316070556640625, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4013214111328125, 'right_arm_joint2': 0.018598556518554688, 'right_arm_joint3': -0.020133018493652344, 'right_arm_joint4': 0.12264442443847656, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}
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
  plan={'op': 'move', 'stage': 'left_forward_pregrasp', 'nodes': [[-0.07842350006103516, 1.4191036224365234, -0.21111106872558594, -0.8829250335693359, 0.06885623931884766, -0.01316070556640625], [-0.07649032590638015, 1.4440855389860083, -0.2175141036430158, -0.9029220699302408, 0.0673237337232911, -0.013038877254584077], [-0.07460969778351324, 1.4686430397794155, -0.2242204828626248, -0.9221890211796147, 0.06584003415276454, -0.012938505222644265], [-0.07277955868228922, 1.492772538897013, -0.23122061466473098, -0.9407320322968817, 0.06440327001208658, -0.012858720835633808], [-0.07099795683774851, 1.516472596062409, -0.23850499659316066, -0.958559294617314, 0.06301166619403344, -0.012798700610023729], [-0.06926303912857475, 1.5397437069647046, -0.24606426042590498, -0.9756807919529525, 0.06166353710429112, -0.012757663320649808], [-0.06757304496188553, 1.5625880967057861, -0.25388921121316355, -0.9921080557469906, 0.0603572811252553, -0.01273486732331297], [-0.06592630060424864, 1.5850095193925775, -0.2619708606471171, -1.007853931977483, 0.059091375482598046, -0.012729608078099855], [-0.0643212139232513, 1.607013066425298, -0.2703004550446627, -1.022932362080974, 0.0578643714826471, -0.012741215856637358], [-0.0627562695027363, 1.6286049853440496, -0.2788694983142286, -1.0373581793958766, 0.056674890087023685, -0.012769053616705396], [-0.061230024103949204, 1.649792510552904, -0.2876697702989253, -1.051146922057785, 0.05552161780007897, -0.012812515030913527], [-0.05974110244138434, 1.6705837066985936, -0.2966933409126309, -1.0643146627121114, 0.05440330284044323, -0.012871022655648727], [-0.05828819325321011, 1.6909873251337713, -0.30593258050563027, -1.076877855039919, 0.05331875157915192, -0.012944026230279949], [-0.056870045636616115, 1.711012673484723, -0.3153801668744859, -1.0888531967091593, 0.052266825217076075, -0.013031001094070587], [-0.05548546563333001, 1.7306694980938524, -0.32502908933655034, -1.1002575081029737, 0.05124643668883204, -0.013131446713200703], [-0.0541333130405492, 1.7499678789140842, -0.33487265025220286, -1.1111076260200652, 0.05025654777040713, -0.013244885307480348], [-0.05281249843533229, 1.7689181362383226, -0.34490446437260747, -1.121420311360456, 0.04929616638018188, -0.013370860570494693], [-0.051521980391513095, 1.7875307485807033, -0.35511845633500466, -1.131212169788737, 0.048364344053979595, -0.013508936474552617], [-0.050260762878484085, 1.8058162809197067, -0.3655088566300974, -1.140499584265017, 0.04746017358496723, -0.01365869615500911], [-0.049027892823908854, 1.8237853225026435, -0.37607019631336464, -1.1492986583732865, 0.046582786811783405, -0.013819740866599158], [-0.047822457834478256, 1.8414484333978762, -0.3867973007097627, -1.1576251693856774, 0.045731352549993665, -0.013991689008241352]], 'target_q': [-0.047822457834478256, 1.8414484333978762, -0.3867973007097627, -1.1576251693856774, 0.045731352549993665, -0.013991689008241352], 'goal': [0.706, 0.253, 0.807], 'start': {'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.07842350006103516, 'left_arm_joint2': 1.4191036224365234, 'left_arm_joint3': -0.21111106872558594, 'left_arm_joint4': -0.8829250335693359, 'left_arm_joint5': 0.06885623931884766, 'left_arm_joint6': -0.01316070556640625, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4013214111328125, 'right_arm_joint2': 0.018598556518554688, 'right_arm_joint3': -0.020133018493652344, 'right_arm_joint4': 0.12264442443847656, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}, 'source': 'rightpour85-stage-20261221-201450', 'distances_m': {'left_arm_link1/head_yaw_link': 0.30578087925248687, 'left_arm_link1/head_pitch_link': 0.3306505210779995, 'left_arm_link1/right_arm_link1': 0.4326593467309828, 'left_arm_link1/right_arm_link2': 0.4000354667901749, 'left_arm_link1/right_arm_link3': 0.3925344334409234, 'left_arm_link1/right_arm_link4': 0.43988513451994354, 'left_arm_link1/right_arm_link5': 0.4843686245191305, 'left_arm_link1/right_arm_link6': 0.519023457939157, 'left_arm_link1/right_arm_gripper_base_link': 0.5093722484732045, 'left_arm_link1/right_arm_gripper_left_link': 0.5312436624002631, 'left_arm_link1/right_arm_gripper_right_link': 0.5736642260881794, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5674482392530835, 'left_arm_link2/lift_link': 0.01930933103155753, 'left_arm_link2/head_yaw_link': 0.19061692899380678, 'left_arm_link2/head_pitch_link': 0.17390377485873126, 'left_arm_link2/right_arm_link1': 0.44034713252580054, 'left_arm_link2/right_arm_link2': 0.4131057683195908, 'left_arm_link2/right_arm_link3': 0.4046383639773315, 'left_arm_link2/right_arm_link4': 0.4447427695865171, 'left_arm_link2/right_arm_link5': 0.48891695383198575, 'left_arm_link2/right_arm_link6': 0.5232444175620254, 'left_arm_link2/right_arm_gripper_base_link': 0.5148122342747197, 'left_arm_link2/right_arm_gripper_left_link': 0.5351257455565046, 'left_arm_link2/right_arm_gripper_right_link': 0.5785483285361359, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5667020444463572, 'left_arm_link3/lift_link': 0.12376348429446674, 'left_arm_link3/head_yaw_link': 0.18470190237143463, 'left_arm_link3/head_pitch_link': 0.1691084750135965, 'left_arm_link3/left_arm_link1': 0.07431028747445861, 'left_arm_link3/right_arm_link1': 0.45941564736227886, 'left_arm_link3/right_arm_link2': 0.4464487748302848, 'left_arm_link3/right_arm_link3': 0.4237971045485744, 'left_arm_link3/right_arm_link4': 0.4520016195943773, 'left_arm_link3/right_arm_link5': 0.4862690245889187, 'left_arm_link3/right_arm_link6': 0.5157510795328805, 'left_arm_link3/right_arm_gripper_base_link': 0.507185670783655, 'left_arm_link3/right_arm_gripper_left_link': 0.5170356098912751, 'left_arm_link3/right_arm_gripper_right_link': 0.5653744896536212, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5494663866686014, 'left_arm_link4/lift_link': 0.12663679907239336, 'left_arm_link4/head_yaw_link': 0.3073866909755657, 'left_arm_link4/head_pitch_link': 0.3246038079955887, 'left_arm_link4/left_arm_link1': 0.07646977267306425, 'left_arm_link4/left_arm_link2': 0.06750432905924324, 'left_arm_link4/right_arm_link1': 0.45446671047356035, 'left_arm_link4/right_arm_link2': 0.45673394474605566, 'left_arm_link4/right_arm_link3': 0.4540876485464771, 'left_arm_link4/right_arm_link4': 0.4502840452262457, 'left_arm_link4/right_arm_link5': 0.4832595522478742, 'left_arm_link4/right_arm_link6': 0.5105471770880423, 'left_arm_link4/right_arm_gripper_base_link': 0.5006788085182395, 'left_arm_link4/right_arm_gripper_left_link': 0.5090611834855973, 'left_arm_link4/right_arm_gripper_right_link': 0.5577801461456144, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5417748562727772, 'left_arm_link5/lift_link': 0.1450993257435154, 'left_arm_link5/head_yaw_link': 0.35728694897804747, 'left_arm_link5/head_pitch_link': 0.37088279905941274, 'left_arm_link5/left_arm_link1': 0.13714743665140783, 'left_arm_link5/left_arm_link2': 0.12515036375720567, 'left_arm_link5/left_arm_link3': 0.020807843924541984, 'left_arm_link5/right_arm_link1': 0.47589098794375645, 'left_arm_link5/right_arm_link2': 0.48139527471999977, 'left_arm_link5/right_arm_link3': 0.48501057988987467, 'left_arm_link5/right_arm_link4': 0.4779027409063949, 'left_arm_link5/right_arm_link5': 0.49828787440386657, 'left_arm_link5/right_arm_link6': 0.5189196223621816, 'left_arm_link5/right_arm_gripper_base_link': 0.5069900006307406, 'left_arm_link5/right_arm_gripper_left_link': 0.5130692254338082, 'left_arm_link5/right_arm_gripper_right_link': 0.5635495078193977, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5451701440799596, 'left_arm_link6/lift_link': 0.19061659448051413, 'left_arm_link6/head_yaw_link': 0.42539661692560204, 'left_arm_link6/head_pitch_link': 0.44633809820970066, 'left_arm_link6/left_arm_link1': 0.19085197926411637, 'left_arm_link6/left_arm_link2': 0.1798065545036624, 'left_arm_link6/left_arm_link3': 0.09049121168162794, 'left_arm_link6/left_arm_link4': 0.029238156975493763, 'left_arm_link6/right_arm_link1': 0.5062438686024477, 'left_arm_link6/right_arm_link2': 0.5108058301311077, 'left_arm_link6/right_arm_link3': 0.5200429027449361, 'left_arm_link6/right_arm_link4': 0.5100680437653968, 'left_arm_link6/right_arm_link5': 0.5267490265745592, 'left_arm_link6/right_arm_link6': 0.5417339831314978, 'left_arm_link6/right_arm_gripper_base_link': 0.5238887838961233, 'left_arm_link6/right_arm_gripper_left_link': 0.5300548812695105, 'left_arm_link6/right_arm_gripper_right_link': 0.5813956226299216, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5639161026397379, 'left_arm_gripper_base_link/lift_link': 0.1876175244624812, 'left_arm_gripper_base_link/head_yaw_link': 0.4230448118307599, 'left_arm_gripper_base_link/head_pitch_link': 0.4442848073271135, 'left_arm_gripper_base_link/left_arm_link1': 0.18913109919812962, 'left_arm_gripper_base_link/left_arm_link2': 0.1797833327883006, 'left_arm_gripper_base_link/left_arm_link3': 0.09450021368650514, 'left_arm_gripper_base_link/left_arm_link4': 0.02044627882227444, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774776033, 'left_arm_gripper_base_link/right_arm_link1': 0.4954826666143842, 'left_arm_gripper_base_link/right_arm_link2': 0.4999833884128697, 'left_arm_gripper_base_link/right_arm_link3': 0.5119806069394164, 'left_arm_gripper_base_link/right_arm_link4': 0.5013180993934947, 'left_arm_gripper_base_link/right_arm_link5': 0.5179845815569155, 'left_arm_gripper_base_link/right_arm_link6': 0.5323031055728151, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5078284536209086, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5139419693450271, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5664615049817446, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5464310899152007, 'left_arm_gripper_left_link/lift_link': 0.23877106971191742, 'left_arm_gripper_left_link/head_yaw_link': 0.4923278557881904, 'left_arm_gripper_left_link/head_pitch_link': 0.5133109915425531, 'left_arm_gripper_left_link/left_arm_link1': 0.2412905723048375, 'left_arm_gripper_left_link/left_arm_link2': 0.23222499587550632, 'left_arm_gripper_left_link/left_arm_link3': 0.14565573792942926, 'left_arm_gripper_left_link/left_arm_link4': 0.08361796626197412, 'left_arm_gripper_left_link/left_arm_link5': 0.055001654856489134, 'left_arm_gripper_left_link/right_arm_link1': 0.5523889329603855, 'left_arm_gripper_left_link/right_arm_link2': 0.5577303686392477, 'left_arm_gripper_left_link/right_arm_link3': 0.5715655614946387, 'left_arm_gripper_left_link/right_arm_link4': 0.5598011878453146, 'left_arm_gripper_left_link/right_arm_link5': 0.5735332318276553, 'left_arm_gripper_left_link/right_arm_link6': 0.5849437303926521, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.5606646746308365, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.5668237290198719, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6192543265035362, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.5996045438467434, 'left_arm_gripper_right_link/lift_link': 0.24095266006772914, 'left_arm_gripper_right_link/head_yaw_link': 0.4693660838134414, 'left_arm_gripper_right_link/head_pitch_link': 0.4931115912638637, 'left_arm_gripper_right_link/left_arm_link1': 0.24546642478789804, 'left_arm_gripper_right_link/left_arm_link2': 0.23576981818951898, 'left_arm_gripper_right_link/left_arm_link3': 0.14856777240130273, 'left_arm_gripper_right_link/left_arm_link4': 0.08321168591386456, 'left_arm_gripper_right_link/left_arm_link5': 0.055037411006267446, 'left_arm_gripper_right_link/right_arm_link1': 0.5145392927399343, 'left_arm_gripper_right_link/right_arm_link2': 0.5201271190997202, 'left_arm_gripper_right_link/right_arm_link3': 0.5344339493493405, 'left_arm_gripper_right_link/right_arm_link4': 0.5222965721146272, 'left_arm_gripper_right_link/right_arm_link5': 0.5349843079070336, 'left_arm_gripper_right_link/right_arm_link6': 0.5461858059510368, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5214593595961685, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5276171753919545, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.5796718884768289, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5601036707393323, 'left_arm_gripper_camera_base_link/lift_link': 0.2724865306816307, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.49172816113391415, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.5119875122434008, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.2719929131456779, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.2621930608589711, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.16573390494326878, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.0840445744642756, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182155794307896, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.5470331567946098, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.5532702664231681, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.5659249324962233, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.5535547469289234, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.5621667897894377, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.5731637871705605, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.5459116333442989, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.5515825058400722, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6045946025174552, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.5821167922140728, 'table': 0.04619039647518819, 'bottle_depth': 0.05416371085277423}}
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
