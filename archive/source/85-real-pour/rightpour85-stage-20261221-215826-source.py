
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
 take='rightpour85-stage-20261221-215826'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.4945831298828125, 'left_arm_joint1': -0.13824748992919922, 'left_arm_joint2': 1.996255874633789, 'left_arm_joint3': -1.5402870178222656, 'left_arm_joint4': 0.08030033111572266, 'left_arm_joint5': 0.14095497131347656, 'left_arm_joint6': -0.060463905334472656, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00896453857421875, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.061550140380859375, 'right_arm_joint3': -0.02243328094482422, 'right_arm_joint4': 0.12912940979003906, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00054931640625, 'head_yaw_joint': 0.00018310546875}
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
  plan={'op': 'move', 'stage': 'left_empty_retract_before_homing', 'nodes': [[-0.13824748992919922, 1.996255874633789, -1.5402870178222656, 0.08030033111572266, 0.14095497131347656, -0.060463905334472656], [-0.13969008394389204, 1.9650685074300789, -1.5022927307325604, 0.07359847667203562, 0.14219501671921383, -0.06120848845332325], [-0.14118497051683437, 1.9341646504693275, -1.4656563874121529, 0.06797586461360519, 0.1434799301937418, -0.06198034051102961], [-0.14273503854837896, 1.9034919599389049, -1.4302952702248062, 0.06340244831754206, 0.1448121852214358, -0.06278098704008139], [-0.14434339301852803, 1.8730042451419986, -1.3961396321135318, 0.05985502360919565, 0.14619443956683462, -0.06361206886828874], [-0.14601337568163747, 1.8426604904130812, -1.3631305836261949, 0.05731610080652907, 0.14762955311545542, -0.06447535381989644], [-0.14774858801538243, 1.8124241041785172, -1.3312184260530147, 0.05577299239443052, 0.1491206073993106, -0.06537274923797547], [-0.14955291686745764, 1.7822623419180832, -1.3003613243791263, 0.05521706712018899, 0.15067092741185414, -0.06630631600884278], [-0.15143056321751816, 1.7521458644297019, -1.270524238472285, 0.05564312756530441, 0.15228410605969034, -0.06727828432232805], [-0.1533860744526372, 1.7220484035525405, -1.2416780528938542, 0.05704887957198888, 0.15396403159177974, -0.06829107140251192], [-0.15542438071292378, 1.6919465145032473, -1.2137988609824317, 0.05943447008590669, 0.15571491847111388, -0.06934730152178047], [-0.15755083588003083, 1.6618193993355166, -1.1868673691519531, 0.06280207499182375, 0.15754134217177287, -0.07044982862905522], [-0.159771263937972, 1.6316487897699992, -1.1608683959761206, 0.06715552344362993, 0.1594482785196304, -0.0716017620185067], [-0.1620920115327748, 1.6014188800810465, -1.135790445554469, 0.07249994765559764, 0.16144114826453293, -0.0728064955126021], [-0.16452000770723205, 1.5711163028041217, -1.111625339586583, 0.07884145006654524, 0.1635258677083217, -0.07406774073293611], [-0.1670628319937611, 1.5407301411606167, -1.088367895240828, 0.08618678133578585, 0.16570890637853936, -0.07538956515180283], [-0.16972879224417056, 1.5102519730775523, -1.0660156388152418, 0.09454302462915638, 0.16799735290481244, -0.07677643573731428], [-0.17252701385242644, 1.4796759421342833, -1.0445685467182264, 0.10391728280318639, 0.1703989904823141, -0.07823326917518178], [-0.17546754235545894, 1.4489988510884708, -1.024028807122595, 0.11431636668498686, 0.17292238358233056, -0.0797654898512333], [-0.17856146180863092, 1.418220273675942, -1.004400596544255, 0.125746483642616, 0.1755769779085696, -0.08137909703465233], [-0.18182103180683873, 1.3873426802951767, -0.9856898669535875, 0.13821292719559206, 0.17837321599287403, -0.08308074299941043], [-0.18525984666236942, 1.356371573041028, -0.9679041396682652, 0.15171976942648402, 0.1813226713507776, -0.08487782422391406], [-0.18889302100348987, 1.3253156252405573, -0.9510523032539936, 0.1662695594627209, 0.18443820473611214, -0.08677858829066216], [-0.19273740701655323, 1.2941868204738751, -0.9351444133199999, 0.1818630324569974, 0.18773414682632772, -0.08879225972324253], [-0.19681184977306773, 1.2630005858064264, -0.9201914929663729, 0.19849883502185783, 0.19122651266228433, -0.0909291887938094], [-0.20113748858624975, 1.2317759139368687, -0.9062053332688628, 0.2161732742622231, 0.194933254398615, -0.09320102832666688], [-0.20573811431658484, 1.200535469068623, -0.8931982941035843, 0.2348800990671944, 0.19887456052787963, -0.09562094484084076], [-0.21064059500278143, 1.1693056717256116, -0.8811831063468469, 0.2546103235727726, 0.2030732117334744, -0.0982038720454034], [-0.21587538541807355, 1.1381167585318448, -0.8701726773944972, 0.2753521040771362, 0.2075550061316113, -0.10096681692289788], [-0.22147714030985347, 1.1070028141951431, -0.860179902884845, 0.2970906820924732, 0.2123492700074626, -0.10392923155245491], [-0.21681086695923538, 1.0609815679646408, -0.8256733037030587, 0.28678618504656694, 0.20525777369296302, -0.09609405405521314], [-0.21214459360861732, 1.0149603217341383, -0.7911667045212724, 0.27648168800066064, 0.19816627737846343, -0.08825887655797136], [-0.20747832025799923, 0.968939075503636, -0.756660105339486, 0.2661771909547544, 0.19107478106396386, -0.08042369906072959], [-0.20281204690738114, 0.9229178292731336, -0.7221535061576996, 0.2558726939088481, 0.18398328474946427, -0.07258852156348782], [-0.19814577355676305, 0.8768965830426312, -0.6876469069759132, 0.24556819686294182, 0.1768917884349647, -0.06475334406624604], [-0.193479500206145, 0.8308753368121289, -0.6531403077941269, 0.23526369981703554, 0.1698002921204651, -0.056918166569004267], [-0.1888132268555269, 0.7848540905816265, -0.6186337086123406, 0.2249592027711293, 0.16270879580596553, -0.04908298907176249], [-0.1841469535049088, 0.7388328443511241, -0.5841271094305542, 0.214654705725223, 0.15561729949146594, -0.04124781157452072], [-0.17948068015429075, 0.6928115981206217, -0.5496205102487679, 0.20435020867931675, 0.14852580317696637, -0.033412634077278944], [-0.17481440680367266, 0.6467903518901192, -0.5151139110669816, 0.19404571163341044, 0.14143430686246677, -0.02557745658003717], [-0.17014813345305457, 0.6007691056596169, -0.4806073118851952, 0.1837412145875042, 0.1343428105479672, -0.017742279082795395], [-0.16548186010243648, 0.5547478594291145, -0.44610071270340884, 0.17343671754159792, 0.12725131423346764, -0.009907101585553621], [-0.16081558675181842, 0.5087266131986121, -0.4115941135216225, 0.16313222049569165, 0.12015981791896804, -0.0020719240883118467], [-0.15614931340120033, 0.4627053669681098, -0.3770875143398361, 0.15282772344978537, 0.11306832160446846, 0.0057632534089299275], [-0.15148304005058225, 0.4166841207376074, -0.3425809151580498, 0.1425232264038791, 0.10597682528996888, 0.013598430906171702], [-0.14681676669996419, 0.370662874507105, -0.30807431597626345, 0.13221872935797283, 0.0988853289754693, 0.021433608403413476], [-0.1421504933493461, 0.3246416282766026, -0.2735677167944771, 0.12191423231206655, 0.09179383266096972, 0.02926878590065525], [-0.137484219998728, 0.2786203820461002, -0.23906111761269078, 0.11160973526616028, 0.08470233634647015, 0.037103963397897025], [-0.13281794664810992, 0.23259913581559788, -0.20455451843090444, 0.101305238220254, 0.07761084003197055, 0.0449391408951388], [-0.12815167329749183, 0.18657788958509547, -0.1700479192491181, 0.09100074117434773, 0.07051934371747098, 0.05277431839238057], [-0.12348539994687377, 0.14055664335459306, -0.13554132006733166, 0.08069624412844145, 0.06342784740297139, 0.06060949588962235], [-0.11881912659625568, 0.09453539712409076, -0.10103472088554533, 0.07039174708253518, 0.05633635108847182, 0.06844467338686412], [-0.1141528532456376, 0.04851415089358824, -0.06652812170375899, 0.0600872500366289, 0.049244854773972224, 0.0762798508841059], [-0.10948657989501953, 0.0024929046630859375, -0.032021522521972656, 0.049782752990722656, 0.042153358459472656, 0.08411502838134766]], 'target_q': [-0.10948657989501953, 0.0024929046630859375, -0.032021522521972656, 0.049782752990722656, 0.042153358459472656, 0.08411502838134766], 'goal': [0.5237407745163152, 0.24125172172512377, 0.9516294909970803], 'start': {'left_arm_gripper': 0.4945831298828125, 'left_arm_joint1': -0.13824748992919922, 'left_arm_joint2': 1.996255874633789, 'left_arm_joint3': -1.5402870178222656, 'left_arm_joint4': 0.08030033111572266, 'left_arm_joint5': 0.14095497131347656, 'left_arm_joint6': -0.060463905334472656, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00896453857421875, 'right_arm_joint1': -0.40017127990722656, 'right_arm_joint2': 0.061550140380859375, 'right_arm_joint3': -0.02243328094482422, 'right_arm_joint4': 0.12912940979003906, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00054931640625, 'head_yaw_joint': 0.00018310546875}, 'source': 'rightpour85-stage-20261221-212208/ready1', 'distances_m': {'left_arm_link1/head_yaw_link': 0.3031044675626069, 'left_arm_link1/head_pitch_link': 0.32812993319503586, 'left_arm_link1/right_arm_link1': 0.4276238809371571, 'left_arm_link1/right_arm_link2': 0.4021969594149599, 'left_arm_link1/right_arm_link3': 0.3945982317463342, 'left_arm_link1/right_arm_link4': 0.43629698933603167, 'left_arm_link1/right_arm_link5': 0.47997557784277267, 'left_arm_link1/right_arm_link6': 0.5144794418876808, 'left_arm_link1/right_arm_gripper_base_link': 0.5044347910163044, 'left_arm_link1/right_arm_gripper_left_link': 0.5270166651088779, 'left_arm_link1/right_arm_gripper_right_link': 0.5690332307280215, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5637505841015784, 'left_arm_link2/lift_link': 0.018146619127808735, 'left_arm_link2/head_yaw_link': 0.19121745662613235, 'left_arm_link2/head_pitch_link': 0.17524280440119727, 'left_arm_link2/right_arm_link1': 0.43424591118187345, 'left_arm_link2/right_arm_link2': 0.3774329465540628, 'left_arm_link2/right_arm_link3': 0.3712844580453383, 'left_arm_link2/right_arm_link4': 0.4419400709697973, 'left_arm_link2/right_arm_link5': 0.48184747052129245, 'left_arm_link2/right_arm_link6': 0.5148724198162179, 'left_arm_link2/right_arm_gripper_base_link': 0.5071950492228376, 'left_arm_link2/right_arm_gripper_left_link': 0.5250924811447598, 'left_arm_link2/right_arm_gripper_right_link': 0.5695641924004591, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.555554524329886, 'left_arm_link3/lift_link': 0.10867705179150772, 'left_arm_link3/head_yaw_link': 0.1873376993387114, 'left_arm_link3/head_pitch_link': 0.16223170476392237, 'left_arm_link3/left_arm_link1': 0.03109103151442848, 'left_arm_link3/right_arm_link1': 0.4540682125192043, 'left_arm_link3/right_arm_link2': 0.3725957261827972, 'left_arm_link3/right_arm_link3': 0.3658992727309782, 'left_arm_link3/right_arm_link4': 0.44850671173325807, 'left_arm_link3/right_arm_link5': 0.4836758728704073, 'left_arm_link3/right_arm_link6': 0.5205415886144614, 'left_arm_link3/right_arm_gripper_base_link': 0.5022340265364266, 'left_arm_link3/right_arm_gripper_left_link': 0.5188986270540471, 'left_arm_link3/right_arm_gripper_right_link': 0.5675789961195257, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5398965744721945, 'left_arm_link4/lift_link': 0.10022293946400178, 'left_arm_link4/head_yaw_link': 0.20971168968877146, 'left_arm_link4/head_pitch_link': 0.21632435616546952, 'left_arm_link4/left_arm_link1': 0.019294874976945285, 'left_arm_link4/left_arm_link2': 0.005539626546850233, 'left_arm_link4/right_arm_link1': 0.4469211534815163, 'left_arm_link4/right_arm_link2': 0.40967138618533727, 'left_arm_link4/right_arm_link3': 0.39986450864524126, 'left_arm_link4/right_arm_link4': 0.4407885549626767, 'left_arm_link4/right_arm_link5': 0.4745594764464554, 'left_arm_link4/right_arm_link6': 0.5098859416082057, 'left_arm_link4/right_arm_gripper_base_link': 0.49254863885221783, 'left_arm_link4/right_arm_gripper_left_link': 0.5084264927652289, 'left_arm_link4/right_arm_gripper_right_link': 0.5572032138255972, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5304112499189136, 'left_arm_link5/lift_link': 0.10440499520304636, 'left_arm_link5/head_yaw_link': 0.2454214902868522, 'left_arm_link5/head_pitch_link': 0.2496101559367683, 'left_arm_link5/left_arm_link1': 0.036266963670014224, 'left_arm_link5/left_arm_link2': 0.016990172638048584, 'left_arm_link5/left_arm_link3': 0.02080926368764912, 'left_arm_link5/right_arm_link1': 0.4560150878669519, 'left_arm_link5/right_arm_link2': 0.44328131579358543, 'left_arm_link5/right_arm_link3': 0.43277358692135093, 'left_arm_link5/right_arm_link4': 0.4475680858787356, 'left_arm_link5/right_arm_link5': 0.4771339665676886, 'left_arm_link5/right_arm_link6': 0.510765966446433, 'left_arm_link5/right_arm_gripper_base_link': 0.4935447900504322, 'left_arm_link5/right_arm_gripper_left_link': 0.5087610434927364, 'left_arm_link5/right_arm_gripper_right_link': 0.5577986794716631, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5322275377004277, 'left_arm_link6/lift_link': 0.12750861448380246, 'left_arm_link6/head_yaw_link': 0.3026092977275348, 'left_arm_link6/head_pitch_link': 0.31407081396002784, 'left_arm_link6/left_arm_link1': 0.07930618309550079, 'left_arm_link6/left_arm_link2': 0.06481100099661528, 'left_arm_link6/left_arm_link3': 0.08720613248533658, 'left_arm_link6/left_arm_link4': 0.02918183930918135, 'left_arm_link6/right_arm_link1': 0.4720668541246145, 'left_arm_link6/right_arm_link2': 0.4726430949012737, 'left_arm_link6/right_arm_link3': 0.46879040663729193, 'left_arm_link6/right_arm_link4': 0.4667283477028906, 'left_arm_link6/right_arm_link5': 0.4985659680337176, 'left_arm_link6/right_arm_link6': 0.5247929638748781, 'left_arm_link6/right_arm_gripper_base_link': 0.5060643040421589, 'left_arm_link6/right_arm_gripper_left_link': 0.5193816764449996, 'left_arm_link6/right_arm_gripper_right_link': 0.5687739347907224, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5437805552074402, 'left_arm_gripper_base_link/lift_link': 0.11854648366743335, 'left_arm_gripper_base_link/head_yaw_link': 0.2962953511424607, 'left_arm_gripper_base_link/head_pitch_link': 0.3080165497461267, 'left_arm_gripper_base_link/left_arm_link1': 0.07389947402476928, 'left_arm_gripper_base_link/left_arm_link2': 0.0641431989456877, 'left_arm_gripper_base_link/left_arm_link3': 0.08980217527089147, 'left_arm_gripper_base_link/left_arm_link4': 0.020406847303165325, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774775383, 'left_arm_gripper_base_link/right_arm_link1': 0.455730481969182, 'left_arm_gripper_base_link/right_arm_link2': 0.4618768520099172, 'left_arm_gripper_base_link/right_arm_link3': 0.46096036735343693, 'left_arm_gripper_base_link/right_arm_link4': 0.4536979484403343, 'left_arm_gripper_base_link/right_arm_link5': 0.4782333141382902, 'left_arm_gripper_base_link/right_arm_link6': 0.5016836075673131, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.48250490772534826, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.4897402960163795, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5412171028952665, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5158948300531372, 'left_arm_gripper_left_link/lift_link': 0.16375405780017488, 'left_arm_gripper_left_link/head_yaw_link': 0.36512540542709065, 'left_arm_gripper_left_link/head_pitch_link': 0.37852003567873393, 'left_arm_gripper_left_link/left_arm_link1': 0.12580945464368928, 'left_arm_gripper_left_link/left_arm_link2': 0.11656070144815105, 'left_arm_gripper_left_link/left_arm_link3': 0.14105786797737097, 'left_arm_gripper_left_link/left_arm_link4': 0.08241044682699354, 'left_arm_gripper_left_link/left_arm_link5': 0.05499999647442022, 'left_arm_gripper_left_link/right_arm_link1': 0.5103404288619999, 'left_arm_gripper_left_link/right_arm_link2': 0.516672558459619, 'left_arm_gripper_left_link/right_arm_link3': 0.5154425022162041, 'left_arm_gripper_left_link/right_arm_link4': 0.5089836221194095, 'left_arm_gripper_left_link/right_arm_link5': 0.5336333994657735, 'left_arm_gripper_left_link/right_arm_link6': 0.5576244117795907, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.5386785443368238, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.546350560449561, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.5977095546340404, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.5723857664666231, 'left_arm_gripper_right_link/lift_link': 0.16082101760605438, 'left_arm_gripper_right_link/head_yaw_link': 0.3340231798948706, 'left_arm_gripper_right_link/head_pitch_link': 0.3509320898527237, 'left_arm_gripper_right_link/left_arm_link1': 0.12683706436135178, 'left_arm_gripper_right_link/left_arm_link2': 0.1169332367035768, 'left_arm_gripper_right_link/left_arm_link3': 0.14870694421959282, 'left_arm_gripper_right_link/left_arm_link4': 0.08207096595115923, 'left_arm_gripper_right_link/left_arm_link5': 0.055032055022938176, 'left_arm_gripper_right_link/right_arm_link1': 0.46649042159190457, 'left_arm_gripper_right_link/right_arm_link2': 0.47271353132220906, 'left_arm_gripper_right_link/right_arm_link3': 0.4722504559795898, 'left_arm_gripper_right_link/right_arm_link4': 0.4657755034667182, 'left_arm_gripper_right_link/right_arm_link5': 0.48943619070153743, 'left_arm_gripper_right_link/right_arm_link6': 0.5116767418794944, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.4937198379766282, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.4992631488813926, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.5512634299007447, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5285795311581998, 'left_arm_gripper_camera_base_link/lift_link': 0.19882861424708537, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.35173613113754326, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.3654936687077383, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.1593403116304659, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.14835459700890147, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.16153960349777233, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.08395881865329619, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07179524692245635, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.4936392393523853, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.5000980613326086, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.49828528603404065, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.4915598007748852, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.5111102900810098, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.5333558964922704, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.5229144476453577, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.5297196067300552, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.5792823840020642, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.5567276713605532, 'table': 0.14745516820451632, 'bottle_depth': 0.04287652966200116}, 'continuous': True}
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
  actual_reference=obs()['joints']
  differences={n:actual_reference[n]-v for n,v in expected.items()}
  max_change=max(map(abs,differences.values()))
  if max_change>=.012:
      log('reference_mismatch',deltas={n:d for n,d in differences.items() if abs(d)>.004})
  assert max_change<.012,'reference changed'
  capture('premotion')
  enable_session(r,protect)
  start=obs()['joints']
  log('verified_start',joints=start)
  assert max(abs(start[n]-v) for n,v in expected.items())<.012,'pose changed at activation'
  side=plan.get('side','left')
  assert side in ('left','right')
  names=[side+'_arm_joint'+str(i) for i in range(1,7)]
  arm=r.left_arm if side=='left' else r.right_arm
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
          def smooth_rows():
              import bisect,math
              distances=[0.]
              for a,b in zip(nodes,nodes[1:]):
                  distances.append(distances[-1]+max(abs(x-y) for x,y in zip(a,b)))
              count=max(40,math.ceil(distances[-1]*1.875/plan.get('rate_step_rad',.002)))
              for i in range(1,count+1):
                  x=i/count
                  distance=distances[-1]*x**3*(10-15*x+6*x*x)
                  k=min(len(nodes)-2,max(0,bisect.bisect_right(distances,distance)-1))
                  size=distances[k+1]-distances[k]
                  f=(distance-distances[k])/size if size else 1.
                  yield k,i,[a+f*(b-a) for a,b in zip(nodes[k],nodes[k+1])]
          if plan.get('continuous'):
              path=smooth_rows()
          else:
              def segment_rows():
                  for segment,(a,b) in enumerate(zip(nodes,nodes[1:])):
                      delta=[x-y for x,y in zip(b,a)]
                      steps=max(8,int(max(map(abs,delta))/.0015)+1)
                      for i in range(1,steps+1):
                          x=i/steps
                          u=x**3*(10-15*x+6*x*x)
                          yield segment,i,[v+u*d for v,d in zip(a,delta)]
              path=segment_rows()
          for segment,i,row in path:
                  tick=time.monotonic()
                  guard()
                  reply=arm.set_joint_positions(JointPositions(positions=row),timeout=.6)
                  assert reply.is_success,'joint command refused'
                  if i%4==0:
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
