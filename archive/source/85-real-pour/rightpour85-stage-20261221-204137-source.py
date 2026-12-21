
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
 take='rightpour85-stage-20261221-204137'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.4709320068359375, 'left_arm_joint1': -0.09376239776611328, 'left_arm_joint2': 2.0392074584960938, 'left_arm_joint3': -1.0287113189697266, 'left_arm_joint4': -0.5235748291015625, 'left_arm_joint5': 0.08564090728759766, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00896453857421875, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.043143272399902344, 'right_arm_joint3': -0.022049903869628906, 'right_arm_joint4': 0.12874794006347656, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': 0.00018310546875}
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
  plan={'op': 'move', 'stage': 'left_proof_lift_22mm', 'nodes': [[-0.09376239776611328, 2.0392074584960938, -1.0287113189697266, -0.5235748291015625, 0.08564090728759766, -0.01735687255859375], [-0.09376239776596566, 2.0322806720350983, -1.0321518327930155, -0.513207528817897, 0.08564090728724023, -0.01735687255848755], [-0.09376239776598219, 2.025446510873623, -1.0357121655347121, -0.5028130349147347, 0.08564090728725887, -0.017356872558496675], [-0.09376239776597073, 2.018705886201068, -1.0393920717279586, -0.4923925040489012, 0.08564090728725318, -0.017356872558491946], [-0.09376239776597554, 2.0120596802004083, -1.043191306482015, -0.4819470632942243, 0.08564090728725843, -0.017356872558493615], [-0.093762397765988, 2.005508746048514, -1.0471096263082071, -0.47147780931612826, 0.0856409072872702, -0.017356872558498868], [-0.09376239776597481, 1.999053907976826, -1.0511467899630427, -0.46098580758963786, 0.08564090728726005, -0.017356872558491433], [-0.09376239776596881, 1.9926959613960957, -1.0553025593090013, -0.45047209166289826, 0.08564090728725252, -0.017356872558486156], [-0.09376239776596344, 1.9864356730768986, -1.0595767001883156, -0.43993766246445526, 0.08564090728725027, -0.017356872558482606]], 'target_q': [-0.09376239776596344, 1.9864356730768986, -1.0595767001883156, -0.43993766246445526, 0.08564090728725027, -0.017356872558482606], 'goal': [0.8099228120060611, 0.22975485121714626, 0.8178301370875487], 'start': {'left_arm_gripper': 0.4709320068359375, 'left_arm_joint1': -0.09376239776611328, 'left_arm_joint2': 2.0392074584960938, 'left_arm_joint3': -1.0287113189697266, 'left_arm_joint4': -0.5235748291015625, 'left_arm_joint5': 0.08564090728759766, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00896453857421875, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.043143272399902344, 'right_arm_joint3': -0.022049903869628906, 'right_arm_joint4': 0.12874794006347656, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': 0.00018310546875}, 'source': 'rightpour85-stage-20261221-204057', 'distances_m': {'left_arm_link1/head_yaw_link': 0.30547082356561417, 'left_arm_link1/head_pitch_link': 0.33036723889792396, 'left_arm_link1/right_arm_link1': 0.43224263102526467, 'left_arm_link1/right_arm_link2': 0.4014783715814653, 'left_arm_link1/right_arm_link3': 0.3939471426997608, 'left_arm_link1/right_arm_link4': 0.44019467324806766, 'left_arm_link1/right_arm_link5': 0.48428458971321353, 'left_arm_link1/right_arm_link6': 0.5186344533484333, 'left_arm_link1/right_arm_gripper_base_link': 0.5087320540343121, 'left_arm_link1/right_arm_gripper_left_link': 0.5306229982891689, 'left_arm_link1/right_arm_gripper_right_link': 0.5730222432676145, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5671440057920223, 'left_arm_link2/lift_link': 0.019279064276335516, 'left_arm_link2/head_yaw_link': 0.23954671503962552, 'left_arm_link2/head_pitch_link': 0.2293883017999501, 'left_arm_link2/right_arm_link1': 0.43990962899777303, 'left_arm_link2/right_arm_link2': 0.4148391353912151, 'left_arm_link2/right_arm_link3': 0.4072970107143338, 'left_arm_link2/right_arm_link4': 0.44481408697378416, 'left_arm_link2/right_arm_link5': 0.48496380147460083, 'left_arm_link2/right_arm_link6': 0.5173784738356225, 'left_arm_link2/right_arm_gripper_base_link': 0.5095700245613656, 'left_arm_link2/right_arm_gripper_left_link': 0.5266935637852866, 'left_arm_link2/right_arm_gripper_right_link': 0.5715584577053789, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5572494922821789, 'left_arm_link3/lift_link': 0.19441886547667128, 'left_arm_link3/head_yaw_link': 0.2360701361485682, 'left_arm_link3/head_pitch_link': 0.22845511898394258, 'left_arm_link3/left_arm_link1': 0.19533260173893724, 'left_arm_link3/right_arm_link1': 0.4837578674443116, 'left_arm_link3/right_arm_link2': 0.4840673379303967, 'left_arm_link3/right_arm_link3': 0.46147895606581557, 'left_arm_link3/right_arm_link4': 0.4581222912638072, 'left_arm_link3/right_arm_link5': 0.48814691839712326, 'left_arm_link3/right_arm_link6': 0.523302371466772, 'left_arm_link3/right_arm_gripper_base_link': 0.5076797768742741, 'left_arm_link3/right_arm_gripper_left_link': 0.5152262319967549, 'left_arm_link3/right_arm_gripper_right_link': 0.567325244204881, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5435997783959908, 'left_arm_link4/lift_link': 0.2754557674939483, 'left_arm_link4/head_yaw_link': 0.41029514986072096, 'left_arm_link4/head_pitch_link': 0.42677048468398854, 'left_arm_link4/left_arm_link1': 0.25829089277314743, 'left_arm_link4/left_arm_link2': 0.1793591921712297, 'left_arm_link4/right_arm_link1': 0.5046273048273417, 'left_arm_link4/right_arm_link2': 0.5111907994256772, 'left_arm_link4/right_arm_link3': 0.515746411742488, 'left_arm_link4/right_arm_link4': 0.50435652967685, 'left_arm_link4/right_arm_link5': 0.5137888286667563, 'left_arm_link4/right_arm_link6': 0.5280409530075308, 'left_arm_link4/right_arm_gripper_base_link': 0.5058410738296809, 'left_arm_link4/right_arm_gripper_left_link': 0.511311700462118, 'left_arm_link4/right_arm_gripper_right_link': 0.5638653398907922, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5404023637820886, 'left_arm_link5/lift_link': 0.3138777917423852, 'left_arm_link5/head_yaw_link': 0.48688190478137855, 'left_arm_link5/head_pitch_link': 0.502943091333611, 'left_arm_link5/left_arm_link1': 0.316925801951323, 'left_arm_link5/left_arm_link2': 0.24582610631250024, 'left_arm_link5/left_arm_link3': 0.020819687376992416, 'left_arm_link5/right_arm_link1': 0.5419093818883219, 'left_arm_link5/right_arm_link2': 0.5495540779253939, 'left_arm_link5/right_arm_link3': 0.5591000583808787, 'left_arm_link5/right_arm_link4': 0.546133674511849, 'left_arm_link5/right_arm_link5': 0.5475002557568875, 'left_arm_link5/right_arm_link6': 0.558374981997047, 'left_arm_link5/right_arm_gripper_base_link': 0.5274390064787315, 'left_arm_link5/right_arm_gripper_left_link': 0.5326942193442876, 'left_arm_link5/right_arm_gripper_right_link': 0.5832072016916876, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5588961623859505, 'left_arm_link6/lift_link': 0.3619306613607602, 'left_arm_link6/head_yaw_link': 0.5492048394395909, 'left_arm_link6/head_pitch_link': 0.5691905003107214, 'left_arm_link6/left_arm_link1': 0.36898737432794765, 'left_arm_link6/left_arm_link2': 0.3220480847744973, 'left_arm_link6/left_arm_link3': 0.0901454332407556, 'left_arm_link6/left_arm_link4': 0.02924901500653533, 'left_arm_link6/right_arm_link1': 0.5795484997539335, 'left_arm_link6/right_arm_link2': 0.5878070526353902, 'left_arm_link6/right_arm_link3': 0.6005796588483439, 'left_arm_link6/right_arm_link4': 0.5869027301553152, 'left_arm_link6/right_arm_link5': 0.5831327578585433, 'left_arm_link6/right_arm_link6': 0.5936795535947338, 'left_arm_link6/right_arm_gripper_base_link': 0.558198850961924, 'left_arm_link6/right_arm_gripper_left_link': 0.5636973128448334, 'left_arm_link6/right_arm_gripper_right_link': 0.6104086527255009, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5883112452345716, 'left_arm_gripper_base_link/lift_link': 0.3585217834814554, 'left_arm_gripper_base_link/head_yaw_link': 0.5499702731871535, 'left_arm_gripper_base_link/head_pitch_link': 0.5705646338170723, 'left_arm_gripper_base_link/left_arm_link1': 0.3655866533627378, 'left_arm_gripper_base_link/left_arm_link2': 0.3252477478450164, 'left_arm_gripper_base_link/left_arm_link3': 0.09397888171122865, 'left_arm_gripper_base_link/left_arm_link4': 0.020486822481197643, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774775478, 'left_arm_gripper_base_link/right_arm_link1': 0.568425779323596, 'left_arm_gripper_base_link/right_arm_link2': 0.5767688755582168, 'left_arm_gripper_base_link/right_arm_link3': 0.5912195145856047, 'left_arm_gripper_base_link/right_arm_link4': 0.5770165946089134, 'left_arm_gripper_base_link/right_arm_link5': 0.5728201084770447, 'left_arm_gripper_base_link/right_arm_link6': 0.5832337178056844, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5467964569097392, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5524359900320667, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5967538079566865, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5779573217626662, 'left_arm_gripper_left_link/lift_link': 0.40919600718623883, 'left_arm_gripper_left_link/head_yaw_link': 0.6146985377466887, 'left_arm_gripper_left_link/head_pitch_link': 0.6344125525702273, 'left_arm_gripper_left_link/left_arm_link1': 0.41711731519475787, 'left_arm_gripper_left_link/left_arm_link2': 0.3783746865247633, 'left_arm_gripper_left_link/left_arm_link3': 0.14514194840214775, 'left_arm_gripper_left_link/left_arm_link4': 0.08363594794024604, 'left_arm_gripper_left_link/left_arm_link5': 0.05500191362119369, 'left_arm_gripper_left_link/right_arm_link1': 0.6332123037823841, 'left_arm_gripper_left_link/right_arm_link2': 0.6415473934214085, 'left_arm_gripper_left_link/right_arm_link3': 0.657906639952064, 'left_arm_gripper_left_link/right_arm_link4': 0.6432346325233009, 'left_arm_gripper_left_link/right_arm_link5': 0.6365064401304135, 'left_arm_gripper_left_link/right_arm_link6': 0.6466664444362126, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.6070682185321075, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.6130927487644575, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6519620223730132, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.6373136388797035, 'left_arm_gripper_right_link/lift_link': 0.41247345743984987, 'left_arm_gripper_right_link/head_yaw_link': 0.5976504979829838, 'left_arm_gripper_right_link/head_pitch_link': 0.6194524276243826, 'left_arm_gripper_right_link/left_arm_link1': 0.4218026985534674, 'left_arm_gripper_right_link/left_arm_link2': 0.38249484329197725, 'left_arm_gripper_right_link/left_arm_link3': 0.14925119303439385, 'left_arm_gripper_right_link/left_arm_link4': 0.08324352595162474, 'left_arm_gripper_right_link/left_arm_link5': 0.05504830337069765, 'left_arm_gripper_right_link/right_arm_link1': 0.5975341165149914, 'left_arm_gripper_right_link/right_arm_link2': 0.6052632998769389, 'left_arm_gripper_right_link/right_arm_link3': 0.6234892854146069, 'left_arm_gripper_right_link/right_arm_link4': 0.6082569470099842, 'left_arm_gripper_right_link/right_arm_link5': 0.5982739757439426, 'left_arm_gripper_right_link/right_arm_link6': 0.6082525878172627, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.566588505064593, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5727839054670801, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.6084005317764773, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5960859419334816, 'left_arm_gripper_camera_base_link/lift_link': 0.44377283982837684, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.6266302804471469, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.6458244239482088, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.45087240199511636, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.395600220350688, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.16539063832562256, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.0840838150800199, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182268678388555, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.6394840845321025, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.646828052032521, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.6645004849760335, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.6472226336906499, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.6368927470303586, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.6468731144183942, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.6035360356950834, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.6096442898731608, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6391359738397627, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.6310958811667223, 'table': 0.03392763514862196, 'bottle_depth': 0.020363393429278065}, 'fk_chain': [{'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'chassis_base_joint'}, {'local': [[1.0, 0.0, 0.0, -0.0385], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.7800001525878906], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'lift_joint'}, {'local': [[1.0, 0.0, 0.0, 0.2305], [0.0, 1.0, 0.0, 0.266], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_frame_joint'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_connector'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0613], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint1'}, {'local': [[1.0, 0.0, 0.0, 0.025], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0542], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint2'}, {'local': [[1.0, 0.0, 0.0, -0.26], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint3'}, {'local': [[1.0, 0.0, 0.0, 0.2315], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.075], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint4'}, {'local': [[1.0, 0.0, 0.0, 0.0825], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.085], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint5'}, {'local': [[1.0, 0.0, 0.0, 0.0395], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, -0.0945], [0.0, 0.0, 0.0, 1.0]], 'axis': [1.0, 0.0, 0.0], 'joint': 'left_arm_joint6'}, {'local': [[0.9999999999999999, 1.734723475976807e-18, 3.0222135558033436e-17, -6.938893903907228e-17], [8.673617379884035e-19, 0.9999999999999999, 0.0, 1.3877787807814457e-17], [-2.394731548477358e-17, -3.469446951953614e-18, 0.9999999999999999, 2.220446049250313e-16], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_gripper_connector'}], 'tip_offset': [0.217, 0.0, -0.01], 'measured_start_tcp': [0.8099228120060611, 0.22975485121714626, 0.7958301370875487]}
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
