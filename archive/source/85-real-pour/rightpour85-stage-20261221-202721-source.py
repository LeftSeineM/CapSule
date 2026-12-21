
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
 take='rightpour85-stage-20261221-202721'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.08954429626464844, 'left_arm_joint2': 1.902684211730957, 'left_arm_joint3': -0.5493488311767578, 'left_arm_joint4': -0.9760055541992188, 'left_arm_joint5': 0.08640384674072266, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4009380340576172, 'right_arm_joint2': 0.024351119995117188, 'right_arm_joint3': -0.020516395568847656, 'right_arm_joint4': 0.12417030334472656, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}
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
  plan={'op': 'move', 'stage': 'left_horizontal_insert', 'nodes': [[-0.08954429626464844, 1.902684211730957, -0.5493488311767578, -0.9760055541992188, 0.08640384674072266, -0.01735687255859375], [-0.0884652730539379, 1.905831301545653, -0.5546458900332607, -0.9738898187921373, 0.085400724110986, -0.016957863744222947], [-0.08739482216761406, 1.9089764681910986, -0.5599518756503179, -0.9717625616842421, 0.08440555744396397, -0.01656209257751754], [-0.08633284427953228, 1.9121198352748134, -0.565266825046618, -0.9696238822505284, 0.08341825487334663, -0.016169519933689643], [-0.08527924155329493, 1.9152615246826281, -0.5705907764346894, -0.9674738766736283, 0.08243872590295602, -0.01578010731385526], [-0.08423391761520634, 1.9184016566382094, -0.5759237692180393, -0.9653126380130643, 0.08146688138208315, -0.015393816832607234], [-0.08319677752779682, 1.9215403497609786, -0.5812658439889051, -0.9631402562720913, 0.08050263348133789, -0.015010611205882584], [-0.08216772776389882, 1.9246777211224766, -0.5866170425265143, -0.9609568184622858, 0.07954589566899542, -0.01463045373911448], [-0.08114667618126582, 1.927813886301253, -0.591977407795909, -0.9587624086659208, 0.07859658268783289, -0.014253308315663123], [-0.08013353199772305, 1.9309489594363285, -0.5973469839473029, -0.9565571080961978, 0.07765461053244463, -0.013879139385517764], [-0.07912820576683056, 1.9340830532792774, -0.6027258163159639, -0.9543409951554122, 0.07671989642702011, -0.013507911954260517], [-0.07813060935405504, 1.937216279245002, -0.6081139514226402, -0.9521141454910919, 0.07579235880358079, -0.013139591572287732], [-0.07714065591343125, 1.940348747461231, -0.6135114369744904, -0.9498766320502076, 0.07487191728065894, -0.012774144324279273], [-0.07615825986470932, 1.9434805668168158, -0.6189183218665514, -0.9476285251314787, 0.07395849264241551, -0.012411536818911986], [-0.07518333687096712, 1.94661184500884, -0.6243346561837113, -0.9453698924358458, 0.07305200681817797, -0.012051736178807256], [-0.07421580381668678, 1.9497426885886242, -0.6297604912032028, -0.9431007991151653, 0.07215238286239777, -0.011694710030710063], [-0.07325557878627857, 1.9528732030066507, -0.6351958793975951, -0.9408213078191896, 0.07125954493501233, -0.011340426495891056], [-0.07230258104304187, 1.9560034926564476, -0.6406408744383149, -0.9385314787408384, 0.07037341828220237, -0.01098885418076601], [-0.07135673100855879, 1.9591336609174959, -0.6460955311996649, -0.9362313696598642, 0.06949392921754091, -0.010639962167728763], [-0.07041795024250191, 1.9622638101971728, -0.651559905763347, -0.9339210359849203, 0.06862100510351685, -0.010293720006188875], [-0.06948616142285409, 1.9653940419717948, -0.6570340554234964, -0.9316005307940928, 0.06775457433343196, -0.009950097703811736]], 'target_q': [-0.06948616142285409, 1.9653940419717948, -0.6570340554234964, -0.9316005307940928, 0.06775457433343196, -0.009950097703811736], 'goal': [0.7567882395860457, 0.244, 0.7887644394472126], 'start': {'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.08954429626464844, 'left_arm_joint2': 1.902684211730957, 'left_arm_joint3': -0.5493488311767578, 'left_arm_joint4': -0.9760055541992188, 'left_arm_joint5': 0.08640384674072266, 'left_arm_joint6': -0.01735687255859375, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4009380340576172, 'right_arm_joint2': 0.024351119995117188, 'right_arm_joint3': -0.020516395568847656, 'right_arm_joint4': 0.12417030334472656, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}, 'source': 'rightpour85-stage-20261221-202637', 'distances_m': {'left_arm_link1/head_yaw_link': 0.30555362344035536, 'left_arm_link1/head_pitch_link': 0.3304440629323656, 'left_arm_link1/right_arm_link1': 0.43236042975090117, 'left_arm_link1/right_arm_link2': 0.4005201313879477, 'left_arm_link1/right_arm_link3': 0.393021472052276, 'left_arm_link1/right_arm_link4': 0.4397507347012139, 'left_arm_link1/right_arm_link5': 0.4840520007962729, 'left_arm_link1/right_arm_link6': 0.5186262342051812, 'left_arm_link1/right_arm_gripper_base_link': 0.5089086094968357, 'left_arm_link1/right_arm_gripper_left_link': 0.5308225273029163, 'left_arm_link1/right_arm_gripper_right_link': 0.573217036150721, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5671081578377247, 'left_arm_link2/lift_link': 0.019363513388129996, 'left_arm_link2/head_yaw_link': 0.22851361287555788, 'left_arm_link2/head_pitch_link': 0.2158719036318181, 'left_arm_link2/right_arm_link1': 0.43998581203419207, 'left_arm_link2/right_arm_link2': 0.4146540197180271, 'left_arm_link2/right_arm_link3': 0.4070836956158905, 'left_arm_link2/right_arm_link4': 0.4445445772438575, 'left_arm_link2/right_arm_link5': 0.4857807317352933, 'left_arm_link2/right_arm_link6': 0.5196371556243528, 'left_arm_link2/right_arm_gripper_base_link': 0.5121218955757952, 'left_arm_link2/right_arm_gripper_left_link': 0.5305798840620043, 'left_arm_link2/right_arm_gripper_right_link': 0.5748852158393726, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5614418296266758, 'left_arm_link3/lift_link': 0.16836764878856053, 'left_arm_link3/head_yaw_link': 0.22500364675834564, 'left_arm_link3/head_pitch_link': 0.21427388519886353, 'left_arm_link3/left_arm_link1': 0.15358501365601235, 'left_arm_link3/right_arm_link1': 0.4755316626416537, 'left_arm_link3/right_arm_link2': 0.48095135888876284, 'left_arm_link3/right_arm_link3': 0.458659162865552, 'left_arm_link3/right_arm_link4': 0.4579410434837022, 'left_arm_link3/right_arm_link5': 0.4874305443700202, 'left_arm_link3/right_arm_link6': 0.5146676509601805, 'left_arm_link3/right_arm_gripper_base_link': 0.5021990854785879, 'left_arm_link3/right_arm_gripper_left_link': 0.5083457211335948, 'left_arm_link3/right_arm_gripper_right_link': 0.5587118121952391, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.540355960257202, 'left_arm_link4/lift_link': 0.17236028491719357, 'left_arm_link4/head_yaw_link': 0.37341694165823625, 'left_arm_link4/head_pitch_link': 0.39461857569998954, 'left_arm_link4/left_arm_link1': 0.15598610574136076, 'left_arm_link4/left_arm_link2': 0.13386104944103083, 'left_arm_link4/right_arm_link1': 0.4712135227348229, 'left_arm_link4/right_arm_link2': 0.47632276444101573, 'left_arm_link4/right_arm_link3': 0.48161881622875663, 'left_arm_link4/right_arm_link4': 0.47394139704852045, 'left_arm_link4/right_arm_link5': 0.4927571965449021, 'left_arm_link4/right_arm_link6': 0.5119167908419173, 'left_arm_link4/right_arm_gripper_base_link': 0.4989986678622653, 'left_arm_link4/right_arm_gripper_left_link': 0.5053759914932852, 'left_arm_link4/right_arm_gripper_right_link': 0.5557219980534255, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5382705625250567, 'left_arm_link5/lift_link': 0.21895068572768642, 'left_arm_link5/head_yaw_link': 0.43736444494515975, 'left_arm_link5/head_pitch_link': 0.4544644883876451, 'left_arm_link5/left_arm_link1': 0.228213793503985, 'left_arm_link5/left_arm_link2': 0.20616825815043732, 'left_arm_link5/left_arm_link3': 0.020831395283689956, 'left_arm_link5/right_arm_link1': 0.5021128733398605, 'left_arm_link5/right_arm_link2': 0.5075533493736287, 'left_arm_link5/right_arm_link3': 0.5196685539423321, 'left_arm_link5/right_arm_link4': 0.5079903496245118, 'left_arm_link5/right_arm_link5': 0.5212892488634767, 'left_arm_link5/right_arm_link6': 0.5328745360075687, 'left_arm_link5/right_arm_gripper_base_link': 0.5097411959269764, 'left_arm_link5/right_arm_gripper_left_link': 0.5157159857102124, 'left_arm_link5/right_arm_gripper_right_link': 0.5680476382167264, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5481791286563225, 'left_arm_link6/lift_link': 0.2708035007377966, 'left_arm_link6/head_yaw_link': 0.5056752808600958, 'left_arm_link6/head_pitch_link': 0.5287836939975085, 'left_arm_link6/left_arm_link1': 0.2831353101597945, 'left_arm_link6/left_arm_link2': 0.2728467233758768, 'left_arm_link6/left_arm_link3': 0.09015887016559171, 'left_arm_link6/left_arm_link4': 0.029249202793715276, 'left_arm_link6/right_arm_link1': 0.5376759512268366, 'left_arm_link6/right_arm_link2': 0.5441486512028942, 'left_arm_link6/right_arm_link3': 0.5603510778072625, 'left_arm_link6/right_arm_link4': 0.5472119318506822, 'left_arm_link6/right_arm_link5': 0.5547809501232254, 'left_arm_link6/right_arm_link6': 0.5655021821697729, 'left_arm_link6/right_arm_gripper_base_link': 0.5361780287176988, 'left_arm_link6/right_arm_gripper_left_link': 0.5423979126457569, 'left_arm_link6/right_arm_gripper_right_link': 0.5942013159029131, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.573766173276845, 'left_arm_gripper_base_link/lift_link': 0.269545903580409, 'left_arm_gripper_base_link/head_yaw_link': 0.5051202486774184, 'left_arm_gripper_base_link/head_pitch_link': 0.5284242144529353, 'left_arm_gripper_base_link/left_arm_link1': 0.28261874555567745, 'left_arm_gripper_base_link/left_arm_link2': 0.27329307785116014, 'left_arm_gripper_base_link/left_arm_link3': 0.09398267267920817, 'left_arm_gripper_base_link/left_arm_link4': 0.020477602391008164, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774775133, 'left_arm_gripper_base_link/right_arm_link1': 0.5279436571974184, 'left_arm_gripper_base_link/right_arm_link2': 0.5346435534123302, 'left_arm_gripper_base_link/right_arm_link3': 0.5536694044141907, 'left_arm_gripper_base_link/right_arm_link4': 0.5400288486852345, 'left_arm_gripper_base_link/right_arm_link5': 0.5470410642907224, 'left_arm_gripper_base_link/right_arm_link6': 0.5576211201132254, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5271441483731022, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5335635929589305, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5843561908319553, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.564722493392439, 'left_arm_gripper_left_link/lift_link': 0.32192919602634207, 'left_arm_gripper_left_link/head_yaw_link': 0.5728981803166049, 'left_arm_gripper_left_link/head_pitch_link': 0.5957050881260395, 'left_arm_gripper_left_link/left_arm_link1': 0.3345771415626899, 'left_arm_gripper_left_link/left_arm_link2': 0.3254522909942619, 'left_arm_gripper_left_link/left_arm_link3': 0.14511988884253255, 'left_arm_gripper_left_link/left_arm_link4': 0.0835796973280494, 'left_arm_gripper_left_link/left_arm_link5': 0.05500165485648909, 'left_arm_gripper_left_link/right_arm_link1': 0.590660258044117, 'left_arm_gripper_left_link/right_arm_link2': 0.598064980339519, 'left_arm_gripper_left_link/right_arm_link3': 0.6181677664895722, 'left_arm_gripper_left_link/right_arm_link4': 0.6038582258175713, 'left_arm_gripper_left_link/right_arm_link5': 0.6068064967712798, 'left_arm_gripper_left_link/right_arm_link6': 0.6170206303891701, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.5824740450355348, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.589060393259341, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6369814213182421, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.6191981249938838, 'left_arm_gripper_right_link/lift_link': 0.3251075746107077, 'left_arm_gripper_right_link/head_yaw_link': 0.5539819519662648, 'left_arm_gripper_right_link/head_pitch_link': 0.5792267488482518, 'left_arm_gripper_right_link/left_arm_link1': 0.33946485428717726, 'left_arm_gripper_right_link/left_arm_link2': 0.3298571994103145, 'left_arm_gripper_right_link/left_arm_link3': 0.1489767026583815, 'left_arm_gripper_right_link/left_arm_link4': 0.08322465270427407, 'left_arm_gripper_right_link/left_arm_link5': 0.055037411006267474, 'left_arm_gripper_right_link/right_arm_link1': 0.5548682563308551, 'left_arm_gripper_right_link/right_arm_link2': 0.5626379397256962, 'left_arm_gripper_right_link/right_arm_link3': 0.583467159347022, 'left_arm_gripper_right_link/right_arm_link4': 0.5686982959855772, 'left_arm_gripper_right_link/right_arm_link5': 0.5697186200011242, 'left_arm_gripper_right_link/right_arm_link6': 0.5798072590941374, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5441682598801297, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5507905986475946, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.5980997393449172, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.580716269456163, 'left_arm_gripper_camera_base_link/lift_link': 0.35390962881524296, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.576852432008977, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.598971437308877, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.3637323466899338, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.3537117218778472, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.16537491548379674, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.08408224058855954, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182087245938212, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.5906061376697944, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.5987670120118939, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.6177473696461813, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.6029129931182103, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.600454476219923, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.6105221751794692, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.573058255526989, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.5792344904824445, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.624342789468374, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.6068722734426706, 'table': 0.027583875393854096, 'bottle_depth': 0.02207818459157335}, 'fk_chain': [{'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'chassis_base_joint'}, {'local': [[1.0, 0.0, 0.0, -0.0385], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.7800001525878906], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'lift_joint'}, {'local': [[1.0, 0.0, 0.0, 0.2305], [0.0, 1.0, 0.0, 0.266], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_frame_joint'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_connector'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0613], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint1'}, {'local': [[1.0, 0.0, 0.0, 0.025], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0542], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint2'}, {'local': [[1.0, 0.0, 0.0, -0.26], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint3'}, {'local': [[1.0, 0.0, 0.0, 0.2315], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.075], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint4'}, {'local': [[1.0, 0.0, 0.0, 0.0825], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.085], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint5'}, {'local': [[1.0, 0.0, 0.0, 0.0395], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, -0.0945], [0.0, 0.0, 0.0, 1.0]], 'axis': [1.0, 0.0, 0.0], 'joint': 'left_arm_joint6'}, {'local': [[1.0, -1.3010426069826053e-18, -5.6785088783928295e-18, 5.551115123125783e-17], [-8.673617379884035e-19, 1.0, -1.734723475976807e-18, 2.6020852139652106e-17], [-1.1699219067476396e-16, 1.734723475976807e-18, 0.9999999999999999, -2.220446049250313e-16], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_gripper_connector'}], 'tip_offset': [0.217, 0.0, -0.01], 'measured_start_tcp': [0.7317882395860457, 0.23958589149968956, 0.7887644394472126]}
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
