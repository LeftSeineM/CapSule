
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
 take='rightpour85-stage-20261221-201450'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.07228755950927734, 'left_arm_joint2': 0.9029273986816406, 'left_arm_joint3': -0.5309419631958008, 'left_arm_joint4': -0.053978919982910156, 'left_arm_joint5': 0.061989784240722656, 'left_arm_joint6': -0.00934600830078125, 'lift_joint': 0.42000000000000004, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.40285587310791016, 'right_arm_joint2': 0.017065048217773438, 'right_arm_joint3': -0.020133018493652344, 'right_arm_joint4': 0.12226295471191406, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': 0.00018310546875}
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
  plan={'op': 'move', 'stage': 'left_descend_outside', 'nodes': [[-0.07228755950927734, 0.9029273986816406, -0.5309419631958008, -0.053978919982910156, 0.061989784240722656, -0.00934600830078125], [-0.0726943755619978, 0.913396331862547, -0.5092641661893383, -0.08714791678943186, 0.06272725605927197, -0.010067535921487446], [-0.07309503740813299, 0.9251061847703691, -0.4880213185484026, -0.12112273028469314, 0.06345974912491341, -0.010786011688015816], [-0.07348969985743446, 0.9381219208256616, -0.4672307082844588, -0.15595103679981867, 0.06418740299118193, -0.011501500784535337], [-0.07387851253972433, 0.9525111451020537, -0.44691191599631086, -0.19168086166523488, 0.06491035251976407, -0.012214066202889222], [-0.0742616201195871, 0.9683436700791178, -0.42708694826964033, -0.22836001156847724, 0.06562872807494177, -0.012923768833560167], [-0.07463916250049392, 0.9856909157623853, -0.4077803699590292, -0.26603534239635174, 0.06634265570846655, -0.013630667552151069], [-0.07501127501892103, 1.0046251107798514, -0.3890194299140045, -0.3047518346092845, 0.06705225733537241, -0.014334819301624736], [-0.07537808862907056, 1.0252182588950407, -0.37083417305576954, -0.3445514476812989, 0.0677576509012779, -0.015036279170555864], [-0.07573973007872434, 1.0475408350129423, -0.35325752977383, -0.38547172671269775, 0.06845895054166111, -0.015735100467620482], [-0.07609632207661973, 1.0716601772398415, -0.3363253714237863, -0.42754413899529137, 0.06915626673345092, -0.01643133479249948], [-0.07644798345201136, 1.0976385481889317, -0.32007651835951506, -0.47079212728876746, 0.06984970643954981, -0.017125032103456995], [-0.07679482930664688, 1.12553085099111, -0.3045526845832416, -0.5152288811841861, 0.07053937324647902, -0.01781624078171198], [-0.07713697115969462, 1.155382004918569, -0.2897983410043549, -0.5608548494713357, 0.07122536749564619, -0.018505007692817523], [-0.07747451708596874, 1.1872240134738041, -0.2758604778375764, -0.6076550458319915, 0.0719077864085402, -0.019191378245199113], [-0.07780757184775462, 1.2210727948958116, -0.26278824633867115, -0.6555962376126664, 0.07258672420613, -0.01987539644598497], [-0.07813623702072835, 1.2569248907061084, -0.2506324614808014, -0.7046241516963835, 0.07326227222291765, -0.020557104954322492], [-0.07846061111407175, 1.2947542196384279, -0.239444950974184, -0.7546608794146867, 0.07393451901573017, -0.021236545132248954], [-0.07878078968526712, 1.3345090969875848, -0.22927774283333274, -0.8056027083311389, 0.07460355046769684, -0.02191375709329458], [-0.07909686544973842, 1.3761097851103568, -0.2201820938896271, -0.8573186442313452, 0.0752694498875575, -0.02258877974891097], [-0.07940892838569376, 1.4194468690070698, -0.212207375188554, -0.9096499013089594, 0.0759322981046248, -0.02326165085285613]], 'target_q': [-0.07940892838569376, 1.4194468690070698, -0.212207375188554, -0.9096499013089594, 0.0759322981046248, -0.02326165085285613], 'goal': [0.648, 0.249, 0.845], 'start': {'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.07228755950927734, 'left_arm_joint2': 0.9029273986816406, 'left_arm_joint3': -0.5309419631958008, 'left_arm_joint4': -0.053978919982910156, 'left_arm_joint5': 0.061989784240722656, 'left_arm_joint6': -0.00934600830078125, 'lift_joint': 0.42000000000000004, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.40285587310791016, 'right_arm_joint2': 0.017065048217773438, 'right_arm_joint3': -0.020133018493652344, 'right_arm_joint4': 0.12226295471191406, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': 0.00018310546875}, 'source': 'rightpour85-stage-20261221-201341', 'distances_m': {'left_arm_link1/head_yaw_link': 0.30576405891647623, 'left_arm_link1/head_pitch_link': 0.3306327784715536, 'left_arm_link1/right_arm_link1': 0.4326317254464507, 'left_arm_link1/right_arm_link2': 0.3999531855167745, 'left_arm_link1/right_arm_link3': 0.39247212885416793, 'left_arm_link1/right_arm_link4': 0.439800241825432, 'left_arm_link1/right_arm_link5': 0.48439205810708735, 'left_arm_link1/right_arm_link6': 0.5191287037075166, 'left_arm_link1/right_arm_gripper_base_link': 0.5095036845113629, 'left_arm_link1/right_arm_gripper_left_link': 0.5314554826350358, 'left_arm_link1/right_arm_gripper_right_link': 0.5738306682778448, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5676366847440654, 'left_arm_link2/lift_link': 0.019307341385029583, 'left_arm_link2/head_yaw_link': 0.18742091590421595, 'left_arm_link2/head_pitch_link': 0.1738715247438284, 'left_arm_link2/right_arm_link1': 0.440276031149866, 'left_arm_link2/right_arm_link2': 0.3995761750332284, 'left_arm_link2/right_arm_link3': 0.3887555594497037, 'left_arm_link2/right_arm_link4': 0.4446523407052465, 'left_arm_link2/right_arm_link5': 0.4900994960712579, 'left_arm_link2/right_arm_link6': 0.5245733620782934, 'left_arm_link2/right_arm_gripper_base_link': 0.5149319999653262, 'left_arm_link2/right_arm_gripper_left_link': 0.5356042945059856, 'left_arm_link2/right_arm_gripper_right_link': 0.5787047620087964, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5717154756234826, 'left_arm_link3/lift_link': 0.1242580635141207, 'left_arm_link3/head_yaw_link': 0.18347099624253746, 'left_arm_link3/head_pitch_link': 0.16899587982771888, 'left_arm_link3/left_arm_link1': 0.07457380373250638, 'left_arm_link3/right_arm_link1': 0.4593446943937462, 'left_arm_link3/right_arm_link2': 0.399542591299395, 'left_arm_link3/right_arm_link3': 0.38732768424492087, 'left_arm_link3/right_arm_link4': 0.45112755356929685, 'left_arm_link3/right_arm_link5': 0.48622519309607326, 'left_arm_link3/right_arm_link6': 0.5158709297163557, 'left_arm_link3/right_arm_gripper_base_link': 0.5075527531051622, 'left_arm_link3/right_arm_gripper_left_link': 0.5172185014009405, 'left_arm_link3/right_arm_gripper_right_link': 0.5654167385859525, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5501119337543017, 'left_arm_link4/lift_link': 0.12695115587747452, 'left_arm_link4/head_yaw_link': 0.24127473878173955, 'left_arm_link4/head_pitch_link': 0.24644806153320614, 'left_arm_link4/left_arm_link1': 0.07673290653021755, 'left_arm_link4/left_arm_link2': 0.06778665201654546, 'left_arm_link4/right_arm_link1': 0.4543925350912222, 'left_arm_link4/right_arm_link2': 0.45657995468412677, 'left_arm_link4/right_arm_link3': 0.4511126364123312, 'left_arm_link4/right_arm_link4': 0.44902448913142223, 'left_arm_link4/right_arm_link5': 0.4832168813644625, 'left_arm_link4/right_arm_link6': 0.5104879754813194, 'left_arm_link4/right_arm_gripper_base_link': 0.5007045613763116, 'left_arm_link4/right_arm_gripper_left_link': 0.5091295208711101, 'left_arm_link4/right_arm_gripper_right_link': 0.5577964296107505, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5418221960344988, 'left_arm_link5/lift_link': 0.14741700363990853, 'left_arm_link5/head_yaw_link': 0.3002307339968355, 'left_arm_link5/head_pitch_link': 0.3016745344940865, 'left_arm_link5/left_arm_link1': 0.13665085677416336, 'left_arm_link5/left_arm_link2': 0.12412402048876889, 'left_arm_link5/left_arm_link3': 0.020807936168597673, 'left_arm_link5/right_arm_link1': 0.475942811445516, 'left_arm_link5/right_arm_link2': 0.48152126164608877, 'left_arm_link5/right_arm_link3': 0.4804982190935865, 'left_arm_link5/right_arm_link4': 0.4726068077666992, 'left_arm_link5/right_arm_link5': 0.4963020969253463, 'left_arm_link5/right_arm_link6': 0.51852677983428, 'left_arm_link5/right_arm_gripper_base_link': 0.5070958141101182, 'left_arm_link5/right_arm_gripper_left_link': 0.5132118614532412, 'left_arm_link5/right_arm_gripper_right_link': 0.5636663183908771, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5452014670303494, 'left_arm_link6/lift_link': 0.19355009723711628, 'left_arm_link6/head_yaw_link': 0.35180797400191155, 'left_arm_link6/head_pitch_link': 0.36303053862955437, 'left_arm_link6/left_arm_link1': 0.18703553432113096, 'left_arm_link6/left_arm_link2': 0.1755149564596009, 'left_arm_link6/left_arm_link3': 0.0903468103507512, 'left_arm_link6/left_arm_link4': 0.02923916562635441, 'left_arm_link6/right_arm_link1': 0.5049974810886746, 'left_arm_link6/right_arm_link2': 0.5105291878393878, 'left_arm_link6/right_arm_link3': 0.5100986652405235, 'left_arm_link6/right_arm_link4': 0.5016362933935234, 'left_arm_link6/right_arm_link5': 0.5188583801293571, 'left_arm_link6/right_arm_link6': 0.5394199908446935, 'left_arm_link6/right_arm_gripper_base_link': 0.5241847101994541, 'left_arm_link6/right_arm_gripper_left_link': 0.5300688480807475, 'left_arm_link6/right_arm_gripper_right_link': 0.5812825762397698, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5626132756446283, 'left_arm_gripper_base_link/lift_link': 0.19060662438333234, 'left_arm_gripper_base_link/head_yaw_link': 0.3489555087070733, 'left_arm_gripper_base_link/head_pitch_link': 0.3608013662488443, 'left_arm_gripper_base_link/left_arm_link1': 0.18190039299976, 'left_arm_gripper_base_link/left_arm_link2': 0.17243412367090818, 'left_arm_gripper_base_link/left_arm_link3': 0.09429203111986639, 'left_arm_gripper_base_link/left_arm_link4': 0.020471199142679492, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774776243, 'left_arm_gripper_base_link/right_arm_link1': 0.49270522862408234, 'left_arm_gripper_base_link/right_arm_link2': 0.4982279002343777, 'left_arm_gripper_base_link/right_arm_link3': 0.4979344601368228, 'left_arm_gripper_base_link/right_arm_link4': 0.4897657373742529, 'left_arm_gripper_base_link/right_arm_link5': 0.5053924650480462, 'left_arm_gripper_base_link/right_arm_link6': 0.523471007992566, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5047745830901306, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.5101810850051934, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5622874376462127, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5408133063852338, 'left_arm_gripper_left_link/lift_link': 0.24182284896913367, 'left_arm_gripper_left_link/head_yaw_link': 0.4176142313394261, 'left_arm_gripper_left_link/head_pitch_link': 0.42985238110938934, 'left_arm_gripper_left_link/left_arm_link1': 0.23249782452431786, 'left_arm_gripper_left_link/left_arm_link2': 0.22335546518872948, 'left_arm_gripper_left_link/left_arm_link3': 0.1454524954696592, 'left_arm_gripper_left_link/left_arm_link4': 0.08357924684251312, 'left_arm_gripper_left_link/left_arm_link5': 0.05500165485648908, 'left_arm_gripper_left_link/right_arm_link1': 0.5489232652327345, 'left_arm_gripper_left_link/right_arm_link2': 0.5547973402960656, 'left_arm_gripper_left_link/right_arm_link3': 0.5553369089659117, 'left_arm_gripper_left_link/right_arm_link4': 0.5458866418712127, 'left_arm_gripper_left_link/right_arm_link5': 0.558939315767827, 'left_arm_gripper_left_link/right_arm_link6': 0.5773278035084847, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.5585704302962505, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.563979939530945, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6161029380873897, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.5944638071025364, 'left_arm_gripper_right_link/lift_link': 0.24444889319386265, 'left_arm_gripper_right_link/head_yaw_link': 0.3904112681958293, 'left_arm_gripper_right_link/head_pitch_link': 0.40520081665299, 'left_arm_gripper_right_link/left_arm_link1': 0.23636496427499334, 'left_arm_gripper_right_link/left_arm_link2': 0.2265455568875866, 'left_arm_gripper_right_link/left_arm_link3': 0.14888156590877216, 'left_arm_gripper_right_link/left_arm_link4': 0.08313448492059093, 'left_arm_gripper_right_link/left_arm_link5': 0.055037411006267384, 'left_arm_gripper_right_link/right_arm_link1': 0.5113684576291837, 'left_arm_gripper_right_link/right_arm_link2': 0.51741979753999, 'left_arm_gripper_right_link/right_arm_link3': 0.5178636483804477, 'left_arm_gripper_right_link/right_arm_link4': 0.5077789594753632, 'left_arm_gripper_right_link/right_arm_link5': 0.5202189381019995, 'left_arm_gripper_right_link/right_arm_link6': 0.53852345609531, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5135288325766276, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5189956777670822, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.5702954400504024, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5451706877079592, 'left_arm_gripper_camera_base_link/lift_link': 0.2755250155792229, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.42166198991259685, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.43225627414941387, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.26777239276860465, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.25796436036286574, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.16558697337130152, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.0840794543618834, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182072275672782, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.5453568047268765, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.5519641574521007, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.5512866568912261, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.5400950615213717, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.5496526638567241, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.5674019967701839, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.5446453097937493, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.5500787620524796, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6028455777031909, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.5783765682436807, 'table': 0.08419039647098325, 'bottle_depth': 0.09877196679941853}}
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
