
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
 take='rightpour85-stage-20261221-215925'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.4938201904296875, 'left_arm_joint1': -0.8308305740356445, 'left_arm_joint2': 1.6664552688598633, 'left_arm_joint3': -1.1625490188598633, 'left_arm_joint4': 0.2508201599121094, 'left_arm_joint5': 0.6658658981323242, 'left_arm_joint6': -0.4846649169921875, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00896453857421875, 'right_arm_joint1': -0.1988391876220703, 'right_arm_joint2': 0.032021522521972656, 'right_arm_joint3': 0.0005750656127929688, 'right_arm_joint4': 0.02574920654296875, 'right_arm_joint5': -0.00553131103515625, 'right_arm_joint6': -0.00438690185546875, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}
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
  plan={'op': 'move', 'stage': 'left_empty_retract_before_homing', 'nodes': [[-0.8308305740356445, 1.6664552688598633, -1.1625490188598633, 0.2508201599121094, 0.6658658981323242, -0.4846649169921875], [-0.8167165259147182, 1.6411180075639968, -1.141733320011954, 0.24785612642333593, 0.6555481223713497, -0.47246719623981787], [-0.8021029715105576, 1.616000069776371, -1.1218163219143809, 0.2455349096025579, 0.6447906617805919, -0.4600407592917774], [-0.7869695006003065, 1.5911136586027115, -1.1027934244291167, 0.2438474253464403, 0.6335735876705514, -0.4473830599597653], [-0.7712951785731031, 1.5664738786990937, -1.0846614981383065, 0.24278395156477361, 0.6218763969015579, -0.43449175206311547], [-0.7550586122228785, 1.5420987447225545, -1.0674186580484177, 0.24233394343269918, 0.609678073227573, -0.4213647126242682], [-0.73823803344597, 1.5180091841564924, -1.0510640502105084, 0.24248586583102524, 0.5969571662473268, -0.4080000652966233], [-0.7208114036763501, 1.4942290307092851, -1.0355976510080738, 0.24322704696742536, 0.5836918909484939, -0.3943962047143724], [-0.702756541939769, 1.4707850036957033, -1.021020077783724, 0.24454355555816387, 0.5698602507457072, -0.3805518216777964], [-0.68405127954959, 1.4477066689503055, -1.0073324099955963, 0.24642010416972832, 0.5554401870572371, -0.36646592905888226], [-0.6646736445517157, 1.425026376970729, -0.9945360206818775, 0.2488399815663732, 0.5404097585583204, -0.35213788829254916], [-0.6446020790182763, 1.4027791742039915, -0.9826324184740326, 0.2517850169602104, 0.5247473532373023, -0.33756743629920155], [-0.6238156921191385, 1.3810026837252627, -0.9716231008150455, 0.25523557892508353, 0.5084319362215215, -0.3227547126457288], [-0.6022945515996561, 1.3597369519471123, -0.9615094193375717, 0.2591706114335061, 0.4914433360413442, -0.307700286740457], [-0.5800200157324453, 1.3390242585261873, -0.952292458648183, 0.2635677090256045, 0.47376257144291883, -0.2924051848213986], [-0.5569751070067517, 1.3189088872429668, -0.9439729299088848, 0.268403232453246, 0.4553722200603901, -0.276870916475953], [-0.5331449276753165, 1.2994368564059964, -0.9365510806969701, 0.2736524652993463, 0.4362568291235289, -0.2610995004001353], [-0.5085171157849103, 1.2806556081113327, -0.9300266226076863, 0.2792898111331848, 0.41640336687718704, -0.24509348908031237], [-0.48308233841814624, 1.2626136566911876, -0.9243986779266004, 0.2852890295993512, 0.39580171149918786, -0.22885599206294152], [-0.4568348165680929, 1.2453601977245798, -0.919665746591678, 0.29162350875604565, 0.3744451720121185, -0.21239069748033138], [-0.429772873341874, 1.228944679992038, -0.9158256940934031, 0.29826656947163804, 0.35233103293150153, -0.19570189142488337], [-0.40189949415275367, 1.2134163440684724, -0.9128757608066888, 0.305191796655459, 0.3294611113850504, -0.17879447481879376], [-0.37322288427671185, 1.198823732374918, -0.9108125925771975, 0.31237339073485076, 0.30584231214297947, -0.16167397739118194], [-0.34375700580919616, 1.1852141768480688, -0.9096322918753527, 0.31978653165863247, 0.28148716265823687, -0.14434656838461493], [-0.3135220729035577, 1.1726332715690329, -0.9093304881948565, 0.32740774681409146, 0.2564143070624812, -0.12681906362792286], [-0.2825449814760129, 1.1611243390012456, -0.9099024255893868, 0.33521527316913, 0.23064893535775846, -0.10909892859972649], [-0.25085964774833086, 1.1507278996115637, -0.9113430648491826, 0.3431894038946694, 0.20422312222996858, -0.09119427718358818], [-0.21850722938989325, 1.1414811559380538, -0.9136471973789643, 0.3513128094941343, 0.17717604931313427, -0.07311386586486879], [-0.18553620392657702, 1.1334175025265856, -0.9168095666298386, 0.3595708230683562, 0.1495540855832894, -0.0548670830535142], [-0.1823674695919288, 1.086295644282273, -0.8799433981253442, 0.3466629868151215, 0.1450790552864637, -0.04907616174372829], [-0.17919873525728056, 1.0391737860379606, -0.8430772296208497, 0.33375515056188676, 0.140604024989638, -0.04328524043394238], [-0.17603000092263232, 0.9920519277936481, -0.8062110611163553, 0.320847314308652, 0.1361289946928123, -0.03749431912415646], [-0.17286126658798412, 0.9449300695493357, -0.7693448926118609, 0.30793947805541727, 0.1316539643959866, -0.03170339781437055], [-0.1696925322533359, 0.8978082113050232, -0.7324787241073665, 0.29503164180218255, 0.1271789340991609, -0.025912476504584645], [-0.16652379791868765, 0.8506863530607107, -0.695612555602872, 0.2821238055489478, 0.1227039038023352, -0.020121555194798732], [-0.16335506358403942, 0.8035644948163982, -0.6587463870983776, 0.26921596929571306, 0.11822887350550951, -0.014330633885012822], [-0.1601863292493912, 0.7564426365720858, -0.6218802185938832, 0.25630813304247835, 0.11375384320868381, -0.008539712575226913], [-0.15701759491474296, 0.7093207783277733, -0.5850140500893888, 0.24340029678924363, 0.10927881291185812, -0.002748791265441003], [-0.15384886058009473, 0.6621989200834608, -0.5481478815848944, 0.2304924605360089, 0.10480378261503243, 0.0030421300443449067], [-0.15068012624544652, 0.6150770618391482, -0.5112817130803999, 0.21758462428277414, 0.10032875231820672, 0.008833051354130823], [-0.14751139191079826, 0.5679552035948358, -0.4744155445759056, 0.20467678802953942, 0.09585372202138102, 0.014623972663916733], [-0.14434265757615006, 0.5208333453505233, -0.4375493760714112, 0.1917689517763047, 0.09137869172455533, 0.020414893973702643], [-0.14117392324150183, 0.4737114871062108, -0.4006832075669168, 0.17886111552306996, 0.08690366142772962, 0.026205815283488552], [-0.1380051889068536, 0.42658962886189833, -0.36381703906242235, 0.16595327926983522, 0.08242863113090393, 0.03199673659327446], [-0.13483645457220536, 0.37946777061758585, -0.32695087055792793, 0.1530454430166005, 0.07795360083407823, 0.03778765790306037], [-0.13166772023755713, 0.3323459123732734, -0.2900847020534335, 0.14013760676336579, 0.07347857053725254, 0.04357857921284628], [-0.1284989859029089, 0.2852240541289609, -0.2532185335489391, 0.12722977051013104, 0.06900354024042685, 0.04936950052263219], [-0.12533025156826066, 0.23810219588464843, -0.21635236504444466, 0.1143219342568963, 0.06452850994360114, 0.0551604218324181], [-0.12216151723361245, 0.19098033764033595, -0.17948619653995024, 0.10141409800366158, 0.060053479646775446, 0.06095134314220401], [-0.11899278289896421, 0.14385847939602348, -0.14262002803545581, 0.08850626175042686, 0.05557844934994975, 0.06674226445198991], [-0.115824048564316, 0.09673662115171089, -0.10575385953096139, 0.07559842549719209, 0.051103419053124044, 0.07253318576177584], [-0.11265531422966776, 0.04961476290739841, -0.06888769102646697, 0.06269058924395737, 0.04662838875629835, 0.07832410707156173], [-0.10948657989501953, 0.0024929046630859375, -0.032021522521972656, 0.049782752990722656, 0.042153358459472656, 0.08411502838134766]], 'target_q': [-0.10948657989501953, 0.0024929046630859375, -0.032021522521972656, 0.049782752990722656, 0.042153358459472656, 0.08411502838134766], 'goal': [0.5237407745163152, 0.24125172172512377, 0.9516294909970803], 'start': {'left_arm_gripper': 0.4938201904296875, 'left_arm_joint1': -0.8308305740356445, 'left_arm_joint2': 1.6664552688598633, 'left_arm_joint3': -1.1625490188598633, 'left_arm_joint4': 0.2508201599121094, 'left_arm_joint5': 0.6658658981323242, 'left_arm_joint6': -0.4846649169921875, 'lift_joint': 0.42000015258789064, 'right_arm_gripper': 0.00896453857421875, 'right_arm_joint1': -0.1988391876220703, 'right_arm_joint2': 0.032021522521972656, 'right_arm_joint3': 0.0005750656127929688, 'right_arm_joint4': 0.02574920654296875, 'right_arm_joint5': -0.00553131103515625, 'right_arm_joint6': -0.00438690185546875, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': 0.00018310546875, 'head_yaw_joint': -0.00018310546875}, 'source': 'postdocker85-20261221-215757', 'distances_m': {'left_arm_link1/head_yaw_link': 0.2948833570532076, 'left_arm_link1/head_pitch_link': 0.3205923251704108, 'left_arm_link1/right_arm_link1': 0.4147415834844962, 'left_arm_link1/right_arm_link2': 0.4212952881776103, 'left_arm_link1/right_arm_link3': 0.42280276647446535, 'left_arm_link1/right_arm_link4': 0.4218647646867269, 'left_arm_link1/right_arm_link5': 0.4562202561843279, 'left_arm_link1/right_arm_link6': 0.4864811286735332, 'left_arm_link1/right_arm_gripper_base_link': 0.4762429605024286, 'left_arm_link1/right_arm_gripper_left_link': 0.49314702595366167, 'left_arm_link1/right_arm_gripper_right_link': 0.5382409307382424, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5292856998417689, 'left_arm_link2/lift_link': 0.018146619127808735, 'left_arm_link2/head_yaw_link': 0.16849019456164088, 'left_arm_link2/head_pitch_link': 0.15446994580373935, 'left_arm_link2/right_arm_link1': 0.4133618476590173, 'left_arm_link2/right_arm_link2': 0.42162380310783804, 'left_arm_link2/right_arm_link3': 0.42006217934070444, 'left_arm_link2/right_arm_link4': 0.4181552439537579, 'left_arm_link2/right_arm_link5': 0.4470182362074546, 'left_arm_link2/right_arm_link6': 0.482435329566725, 'left_arm_link2/right_arm_gripper_base_link': 0.4722539652377147, 'left_arm_link2/right_arm_gripper_left_link': 0.48907698234578895, 'left_arm_link2/right_arm_gripper_right_link': 0.5342399257582978, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.5234648304043185, 'left_arm_link3/lift_link': 0.10867705179150772, 'left_arm_link3/head_yaw_link': 0.15080203065619116, 'left_arm_link3/head_pitch_link': 0.13028708557254834, 'left_arm_link3/left_arm_link1': 0.03109103151442848, 'left_arm_link3/right_arm_link1': 0.32748062295868635, 'left_arm_link3/right_arm_link2': 0.3317793055699856, 'left_arm_link3/right_arm_link3': 0.3142596516286985, 'left_arm_link3/right_arm_link4': 0.2833970052862468, 'left_arm_link3/right_arm_link5': 0.28909654997392126, 'left_arm_link3/right_arm_link6': 0.32267027485974137, 'left_arm_link3/right_arm_gripper_base_link': 0.28916035270127394, 'left_arm_link3/right_arm_gripper_left_link': 0.3136812643485831, 'left_arm_link3/right_arm_gripper_right_link': 0.36026106525923884, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.32346937314668256, 'left_arm_link4/lift_link': 0.10022293946400178, 'left_arm_link4/head_yaw_link': 0.1890356169993286, 'left_arm_link4/head_pitch_link': 0.2034832108351318, 'left_arm_link4/left_arm_link1': 0.019294874976945285, 'left_arm_link4/left_arm_link2': 0.005539626546850233, 'left_arm_link4/right_arm_link1': 0.3077027252210748, 'left_arm_link4/right_arm_link2': 0.30975951400353663, 'left_arm_link4/right_arm_link3': 0.2989370785761857, 'left_arm_link4/right_arm_link4': 0.2523817964067441, 'left_arm_link4/right_arm_link5': 0.2585821555872157, 'left_arm_link4/right_arm_link6': 0.28320400552798203, 'left_arm_link4/right_arm_gripper_base_link': 0.23765686132212463, 'left_arm_link4/right_arm_gripper_left_link': 0.26042154563383635, 'left_arm_link4/right_arm_gripper_right_link': 0.29829868001838417, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.25782597527520157, 'left_arm_link5/lift_link': 0.10440499520304636, 'left_arm_link5/head_yaw_link': 0.24552678319905946, 'left_arm_link5/head_pitch_link': 0.24983745352498174, 'left_arm_link5/left_arm_link1': 0.036266963670014224, 'left_arm_link5/left_arm_link2': 0.016990172638048584, 'left_arm_link5/left_arm_link3': 0.019223885556448755, 'left_arm_link5/right_arm_link1': 0.2946544572031046, 'left_arm_link5/right_arm_link2': 0.29887917913072864, 'left_arm_link5/right_arm_link3': 0.2902627642449631, 'left_arm_link5/right_arm_link4': 0.2556653846185139, 'left_arm_link5/right_arm_link5': 0.2607179836727878, 'left_arm_link5/right_arm_link6': 0.28290554059673045, 'left_arm_link5/right_arm_gripper_base_link': 0.2408558014542449, 'left_arm_link5/right_arm_gripper_left_link': 0.26041270575143993, 'left_arm_link5/right_arm_gripper_right_link': 0.3022299289479422, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.2625380057830929, 'left_arm_link6/lift_link': 0.12750861448380246, 'left_arm_link6/head_yaw_link': 0.30196939291662883, 'left_arm_link6/head_pitch_link': 0.31304808338052786, 'left_arm_link6/left_arm_link1': 0.07930618309550079, 'left_arm_link6/left_arm_link2': 0.06481100099661528, 'left_arm_link6/left_arm_link3': 0.07279865639209207, 'left_arm_link6/left_arm_link4': 0.029184729113627263, 'left_arm_link6/right_arm_link1': 0.32071500263786346, 'left_arm_link6/right_arm_link2': 0.3249048189845539, 'left_arm_link6/right_arm_link3': 0.3274086446634475, 'left_arm_link6/right_arm_link4': 0.29638117757058674, 'left_arm_link6/right_arm_link5': 0.29620196119343445, 'left_arm_link6/right_arm_link6': 0.3066495433794635, 'left_arm_link6/right_arm_gripper_base_link': 0.27008443644139235, 'left_arm_link6/right_arm_gripper_left_link': 0.27788646786677, 'left_arm_link6/right_arm_gripper_right_link': 0.32312139263650397, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.2927963785494392, 'left_arm_gripper_base_link/lift_link': 0.11854648366743335, 'left_arm_gripper_base_link/head_yaw_link': 0.2955159912842659, 'left_arm_gripper_base_link/head_pitch_link': 0.30697598864335224, 'left_arm_gripper_base_link/left_arm_link1': 0.07389947402476928, 'left_arm_gripper_base_link/left_arm_link2': 0.0641431989456877, 'left_arm_gripper_base_link/left_arm_link3': 0.07183581508417163, 'left_arm_gripper_base_link/left_arm_link4': 0.02041583975048673, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774775547, 'left_arm_gripper_base_link/right_arm_link1': 0.304220757638311, 'left_arm_gripper_base_link/right_arm_link2': 0.3083847687015027, 'left_arm_gripper_base_link/right_arm_link3': 0.31462837030238894, 'left_arm_gripper_base_link/right_arm_link4': 0.28458873942883767, 'left_arm_gripper_base_link/right_arm_link5': 0.2808098591526993, 'left_arm_gripper_base_link/right_arm_link6': 0.2912480983813298, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.24882343739615323, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.25600634825560853, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.29607378339821966, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.27402041910279307, 'left_arm_gripper_left_link/lift_link': 0.16375392736218922, 'left_arm_gripper_left_link/head_yaw_link': 0.36417984886442856, 'left_arm_gripper_left_link/head_pitch_link': 0.37727677016161654, 'left_arm_gripper_left_link/left_arm_link1': 0.12580888449420943, 'left_arm_gripper_left_link/left_arm_link2': 0.116560663457833, 'left_arm_gripper_left_link/left_arm_link3': 0.12421876495836608, 'left_arm_gripper_left_link/left_arm_link4': 0.08241029677032204, 'left_arm_gripper_left_link/left_arm_link5': 0.05500000647750454, 'left_arm_gripper_left_link/right_arm_link1': 0.36254923816846846, 'left_arm_gripper_left_link/right_arm_link2': 0.36667445741171484, 'left_arm_gripper_left_link/right_arm_link3': 0.3794971088103028, 'left_arm_gripper_left_link/right_arm_link4': 0.34727399575812773, 'left_arm_gripper_left_link/right_arm_link5': 0.3388577316395664, 'left_arm_gripper_left_link/right_arm_link6': 0.34878094075213284, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.3045625973039858, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.31153923552288504, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.3523372426283184, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.3292847596275854, 'left_arm_gripper_right_link/lift_link': 0.1608210142330791, 'left_arm_gripper_right_link/head_yaw_link': 0.33284137173456424, 'left_arm_gripper_right_link/head_pitch_link': 0.3494679266943979, 'left_arm_gripper_right_link/left_arm_link1': 0.12683688180050182, 'left_arm_gripper_right_link/left_arm_link2': 0.116933733557866, 'left_arm_gripper_right_link/left_arm_link3': 0.13997735477785053, 'left_arm_gripper_right_link/left_arm_link4': 0.07635658429267113, 'left_arm_gripper_right_link/left_arm_link5': 0.055032527403570036, 'left_arm_gripper_right_link/right_arm_link1': 0.3300513041915559, 'left_arm_gripper_right_link/right_arm_link2': 0.3329535935311111, 'left_arm_gripper_right_link/right_arm_link3': 0.3469714829476825, 'left_arm_gripper_right_link/right_arm_link4': 0.30979529702743563, 'left_arm_gripper_right_link/right_arm_link5': 0.3002699861743545, 'left_arm_gripper_right_link/right_arm_link6': 0.30986349209368425, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.2624825102717123, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.2694103867686202, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.3020223053812617, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.28581358545826746, 'left_arm_gripper_camera_base_link/lift_link': 0.19882861424708537, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.3512700710432311, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.364743065787285, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.1593403116304659, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.14835459700890147, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.14076423819336428, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.08395881865329619, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07179524692245635, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.3748968770854562, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.37729326511243366, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.39147109492811244, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.35076595984945436, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.34141403986339863, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.3505960286892373, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.29848793622305403, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.29910308140762, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.3317014452516154, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.3174211128900745, 'table': 0.13621138149928125, 'bottle_depth': 1.0}, 'continuous': True, 'rate_step_rad': 0.00265}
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
