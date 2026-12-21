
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
 take='rightpour85-stage-20261221-202828'
 monitor='"""Extended read-only diagnostic subscription used only as a veto monitor."""\nfrom datetime import datetime, timezone\nimport json\nimport time\n\nimport rclpy\nfrom rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy\nfrom rosidl_runtime_py.convert import message_to_ordereddict\nfrom rosidl_runtime_py.utilities import get_message\n\n\nTOPICS = (\n    "/diagnostics",\n    "/application/status_code",\n    "/application/error_codes",\n    "/robot_state",\n)\nCAPTURE_SECONDS = 1800\n\n\ndef emit(event, **fields):\n    print(json.dumps({\n        "event": event,\n        "received_utc": datetime.now(timezone.utc).isoformat(),\n        **fields,\n    }), flush=True)\n\n\ndef main():\n    rclpy.init()\n    node = rclpy.create_node(\n        "ex85_readonly_passive_diagnostic_capture",\n        enable_rosout=False,\n        start_parameter_services=False,\n    )\n    try:\n        deadline = time.monotonic() + 5\n        graph = {}\n        while time.monotonic() < deadline:\n            graph = dict(node.get_topic_names_and_types())\n            if all(\n                topic in graph and node.get_publishers_info_by_topic(topic)\n                for topic in TOPICS\n            ):\n                break\n            rclpy.spin_once(node, timeout_sec=.15)\n\n        counts = dict.fromkeys(TOPICS, 0)\n        subscriptions = []\n\n        def callback(topic, msg):\n            counts[topic] += 1\n            emit(\n                "sample",\n                topic=topic,\n                sequence=counts[topic],\n                message=message_to_ordereddict(msg),\n            )\n\n        for topic in TOPICS:\n            types = graph.get(topic, [])\n            endpoints = node.get_publishers_info_by_topic(topic)\n            emit(\n                "discovery",\n                topic=topic,\n                types=types,\n                publishers=[{\n                    "node": info.node_name,\n                    "reliability": info.qos_profile.reliability.name,\n                    "durability": info.qos_profile.durability.name,\n                } for info in endpoints],\n            )\n            if len(types) != 1:\n                continue\n            durability = DurabilityPolicy.VOLATILE\n            if endpoints and all(\n                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL\n                for info in endpoints\n            ):\n                durability = DurabilityPolicy.TRANSIENT_LOCAL\n            qos = QoSProfile(\n                depth=10,\n                reliability=ReliabilityPolicy.BEST_EFFORT,\n                durability=durability,\n            )\n            subscriptions.append(node.create_subscription(\n                get_message(types[0]),\n                topic,\n                lambda msg, name=topic: callback(name, msg),\n                qos,\n            ))\n\n        emit("capture_start", requested_seconds=CAPTURE_SECONDS)\n        deadline = time.monotonic() + CAPTURE_SECONDS\n        while time.monotonic() < deadline:\n            rclpy.spin_once(node, timeout_sec=.1)\n        emit("capture_end", counts=counts)\n    finally:\n        node.destroy_node()\n        rclpy.shutdown()\n\n\nif __name__ == "__main__":\n    main()\n'
 expected={'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.07037067413330078, 'left_arm_joint2': 1.9655771255493164, 'left_arm_joint3': -0.6525077819824219, 'left_arm_joint4': -0.9294652938842773, 'left_arm_joint5': 0.07801151275634766, 'left_arm_joint6': -0.01697540283203125, 'lift_joint': 0.42000000000000004, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4009380340576172, 'right_arm_joint2': 0.026268959045410156, 'right_arm_joint3': -0.02089977264404297, 'right_arm_joint4': 0.12455177307128906, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': -0.00018310546875, 'head_yaw_joint': -0.00018310546875}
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
  plan={'op': 'move', 'stage': 'left_restore_grasp_height', 'nodes': [[-0.07037067413330078, 1.9655771255493164, -0.6525077819824219, -0.9294652938842773, 0.07801151275634766, -0.01697540283203125], [-0.07037067413330086, 1.9628447429866756, -0.6529835285304777, -0.9262571647735817, 0.07801151275634759, -0.01697540283203128], [-0.07037067413330075, 1.9601189325431656, -0.6534684037141194, -0.9230464791464296, 0.07801151275634749, -0.01697540283203124], [-0.07037067413330027, 1.9573997389092181, -0.6539623984841021, -0.9198332907424994, 0.07801151275634703, -0.01697540283203104], [-0.07037067413330075, 1.9546872064678624, -0.654465503644494, -0.9166176531407515, 0.07801151275634749, -0.01697540283203124], [-0.07037067413330084, 1.951981379291052, -0.654977709854083, -0.9133996197543525, 0.07801151275634757, -0.016975402832031253], [-0.07037067413330061, 1.9492823011360563, -0.655499007627853, -0.9101792438255866, 0.07801151275634739, -0.016975402832031205], [-0.07037067413330088, 1.9465900154419133, -0.65602938733841, -0.906956578420886, 0.07801151275634763, -0.016975402832031288], [-0.07037067413330061, 1.9439045653259577, -0.6565688392175062, -0.9037316764258343, 0.07801151275634735, -0.016975402832031174], [-0.07037067413330066, 1.9412259935804643, -0.6571173533575103, -0.9005045905403366, 0.07801151275634745, -0.016975402832031184], [-0.07037067413330055, 1.938554342669276, -0.6576749197129346, -0.8972753732737245, 0.07801151275634732, -0.016975402832031142], [-0.07037067413330048, 1.9358896547245905, -0.6582415281019849, -0.894044076939988, 0.07801151275634727, -0.016975402832031142], [-0.07037067413330073, 1.933231971543769, -0.65881716820809, -0.8908107536530617, 0.07801151275634749, -0.016975402832031215], [-0.07037067413330073, 1.9305813345862521, -0.6594018295814923, -0.8875754553221425, 0.0780115127563475, -0.01697540283203123], [-0.07037067413330127, 1.9279377849705226, -0.6599955016408162, -0.8843382336470895, 0.07801151275634799, -0.01697540283203144], [-0.0703706741333008, 1.9253013634711615, -0.6605981736746763, -0.881099140113868, 0.07801151275634756, -0.016975402832031243], [-0.0703706741333006, 1.922672110515969, -0.6612098348432901, -0.8778582259900619, 0.07801151275634736, -0.016975402832031167], [-0.07037067413330046, 1.9200500661831819, -0.6618304741801052, -0.8746155423204591, 0.07801151275634725, -0.01697540283203114], [-0.07037067413330092, 1.9174352701987165, -0.6624600805934437, -0.871371139922656, 0.07801151275634767, -0.016975402832031306], [-0.07037067413330059, 1.9148277619335767, -0.6630986428681763, -0.8681250693827831, 0.07801151275634738, -0.016975402832031205], [-0.07037067413330068, 1.9122275804012254, -0.6637461496673559, -0.8648773810512521, 0.07801151275634748, -0.016975402832031236]], 'target_q': [-0.07037067413330068, 1.9122275804012254, -0.6637461496673559, -0.8648773810512521, 0.07801151275634748, -0.016975402832031236], 'goal': [0.7548797059217643, 0.2461938728380366, 0.8], 'start': {'left_arm_gripper': 0.7795448303222656, 'left_arm_joint1': -0.07037067413330078, 'left_arm_joint2': 1.9655771255493164, 'left_arm_joint3': -0.6525077819824219, 'left_arm_joint4': -0.9294652938842773, 'left_arm_joint5': 0.07801151275634766, 'left_arm_joint6': -0.01697540283203125, 'lift_joint': 0.42000000000000004, 'right_arm_gripper': 0.00858306884765625, 'right_arm_joint1': -0.4009380340576172, 'right_arm_joint2': 0.026268959045410156, 'right_arm_joint3': -0.02089977264404297, 'right_arm_joint4': 0.12455177307128906, 'right_arm_joint5': 0.01277923583984375, 'right_arm_joint6': -0.00629425048828125, 'left_wheel_joint': 0.0, 'right_wheel_joint': 0.0, 'head_pitch_joint': -0.00018310546875, 'head_yaw_joint': -0.00018310546875}, 'source': 'rightpour85-stage-20261221-202721', 'distances_m': {'left_arm_link1/head_yaw_link': 0.30593817617764285, 'left_arm_link1/head_pitch_link': 0.3308021203467007, 'left_arm_link1/right_arm_link1': 0.4328743304294324, 'left_arm_link1/right_arm_link2': 0.40057512085685665, 'left_arm_link1/right_arm_link3': 0.39307504512216257, 'left_arm_link1/right_arm_link4': 0.4403117756550849, 'left_arm_link1/right_arm_link5': 0.48483950876990534, 'left_arm_link1/right_arm_link6': 0.5194058171781263, 'left_arm_link1/right_arm_gripper_base_link': 0.509685982574741, 'left_arm_link1/right_arm_gripper_left_link': 0.5314907375238452, 'left_arm_link1/right_arm_gripper_right_link': 0.5739479761310902, 'left_arm_link1/right_arm_gripper_camera_base_link': 0.5677857780875836, 'left_arm_link2/lift_link': 0.019381421888950166, 'left_arm_link2/head_yaw_link': 0.23136371418990898, 'left_arm_link2/head_pitch_link': 0.21887692248658336, 'left_arm_link2/right_arm_link1': 0.4404880359604209, 'left_arm_link2/right_arm_link2': 0.41465618766913975, 'left_arm_link2/right_arm_link3': 0.4070906969087163, 'left_arm_link2/right_arm_link4': 0.4451652135961513, 'left_arm_link2/right_arm_link5': 0.4869645649717686, 'left_arm_link2/right_arm_link6': 0.5201583704929561, 'left_arm_link2/right_arm_gripper_base_link': 0.5125063543373104, 'left_arm_link2/right_arm_gripper_left_link': 0.5305514803208032, 'left_arm_link2/right_arm_gripper_right_link': 0.5749040472756796, 'left_arm_link2/right_arm_gripper_camera_base_link': 0.561431508171325, 'left_arm_link3/lift_link': 0.18827187882200422, 'left_arm_link3/head_yaw_link': 0.2280615151708021, 'left_arm_link3/head_pitch_link': 0.21752438174372896, 'left_arm_link3/left_arm_link1': 0.17576488801441206, 'left_arm_link3/right_arm_link1': 0.4860472608324099, 'left_arm_link3/right_arm_link2': 0.4846085741018293, 'left_arm_link3/right_arm_link3': 0.4608374329814212, 'left_arm_link3/right_arm_link4': 0.45990914415008727, 'left_arm_link3/right_arm_link5': 0.49064289172284986, 'left_arm_link3/right_arm_link6': 0.5215273234895089, 'left_arm_link3/right_arm_gripper_base_link': 0.5073356071955395, 'left_arm_link3/right_arm_gripper_left_link': 0.5132001107522589, 'left_arm_link3/right_arm_gripper_right_link': 0.5642195652275871, 'left_arm_link3/right_arm_gripper_camera_base_link': 0.5450401024386657, 'left_arm_link4/lift_link': 0.19290630991593238, 'left_arm_link4/head_yaw_link': 0.3841436291181112, 'left_arm_link4/head_pitch_link': 0.4041457952086897, 'left_arm_link4/left_arm_link1': 0.17919836459998853, 'left_arm_link4/left_arm_link2': 0.14915681449965906, 'left_arm_link4/right_arm_link1': 0.48268578790023564, 'left_arm_link4/right_arm_link2': 0.48760517964410993, 'left_arm_link4/right_arm_link3': 0.49368676436129094, 'left_arm_link4/right_arm_link4': 0.4852258312724947, 'left_arm_link4/right_arm_link5': 0.501893775234913, 'left_arm_link4/right_arm_link6': 0.5189196811214375, 'left_arm_link4/right_arm_gripper_base_link': 0.5037538421336957, 'left_arm_link4/right_arm_gripper_left_link': 0.5099017556376435, 'left_arm_link4/right_arm_gripper_right_link': 0.5607730480767116, 'left_arm_link4/right_arm_gripper_camera_base_link': 0.5428114745062276, 'left_arm_link5/lift_link': 0.24156411797804767, 'left_arm_link5/head_yaw_link': 0.4517491591092262, 'left_arm_link5/head_pitch_link': 0.4697359917803663, 'left_arm_link5/left_arm_link1': 0.2507850025543182, 'left_arm_link5/left_arm_link2': 0.22023927414205557, 'left_arm_link5/left_arm_link3': 0.020813826730452307, 'left_arm_link5/right_arm_link1': 0.5168002015766883, 'left_arm_link5/right_arm_link2': 0.5227374275695461, 'left_arm_link5/right_arm_link3': 0.534102942832135, 'left_arm_link5/right_arm_link4': 0.522227228177285, 'left_arm_link5/right_arm_link5': 0.5328255327111352, 'left_arm_link5/right_arm_link6': 0.5440354847045836, 'left_arm_link5/right_arm_gripper_base_link': 0.5192547180137926, 'left_arm_link5/right_arm_gripper_left_link': 0.5247599413150983, 'left_arm_link5/right_arm_gripper_right_link': 0.5775522939015715, 'left_arm_link5/right_arm_gripper_camera_base_link': 0.5557969629404662, 'left_arm_link6/lift_link': 0.2936973604997735, 'left_arm_link6/head_yaw_link': 0.5192020253718448, 'left_arm_link6/head_pitch_link': 0.5411103676477185, 'left_arm_link6/left_arm_link1': 0.3052170195777698, 'left_arm_link6/left_arm_link2': 0.2939142282246118, 'left_arm_link6/left_arm_link3': 0.09030240133352933, 'left_arm_link6/left_arm_link4': 0.029247413163974376, 'left_arm_link6/right_arm_link1': 0.5538377685751806, 'left_arm_link6/right_arm_link2': 0.5606659490586965, 'left_arm_link6/right_arm_link3': 0.5757693828138328, 'left_arm_link6/right_arm_link4': 0.5624906847305171, 'left_arm_link6/right_arm_link5': 0.5674186487783612, 'left_arm_link6/right_arm_link6': 0.5780951785031578, 'left_arm_link6/right_arm_gripper_base_link': 0.5473668661518086, 'left_arm_link6/right_arm_gripper_left_link': 0.5532361159973985, 'left_arm_link6/right_arm_gripper_right_link': 0.6041356043067638, 'left_arm_link6/right_arm_gripper_camera_base_link': 0.5830181079489367, 'left_arm_gripper_base_link/lift_link': 0.2926481225550157, 'left_arm_gripper_base_link/head_yaw_link': 0.5190353486841537, 'left_arm_gripper_base_link/head_pitch_link': 0.5411621171126364, 'left_arm_gripper_base_link/left_arm_link1': 0.3041596147769342, 'left_arm_gripper_base_link/left_arm_link2': 0.2949313052642015, 'left_arm_gripper_base_link/left_arm_link3': 0.09420670508445012, 'left_arm_gripper_base_link/left_arm_link4': 0.02048174830655331, 'left_arm_gripper_base_link/left_arm_link5': 0.0017812275774775619, 'left_arm_gripper_base_link/right_arm_link1': 0.5437569965588342, 'left_arm_gripper_base_link/right_arm_link2': 0.5507839145587556, 'left_arm_gripper_base_link/right_arm_link3': 0.5685748343152354, 'left_arm_gripper_base_link/right_arm_link4': 0.5547574537155744, 'left_arm_gripper_base_link/right_arm_link5': 0.5593295678775974, 'left_arm_gripper_base_link/right_arm_link6': 0.5698079536755282, 'left_arm_gripper_base_link/right_arm_gripper_base_link': 0.5378183735730865, 'left_arm_gripper_base_link/right_arm_gripper_left_link': 0.544124420976097, 'left_arm_gripper_base_link/right_arm_gripper_right_link': 0.5942113927510446, 'left_arm_gripper_base_link/right_arm_gripper_camera_base_link': 0.5742450122060001, 'left_arm_gripper_left_link/lift_link': 0.3450103795759857, 'left_arm_gripper_left_link/head_yaw_link': 0.5862371188682609, 'left_arm_gripper_left_link/head_pitch_link': 0.6078834272456878, 'left_arm_gripper_left_link/left_arm_link1': 0.35635541173466234, 'left_arm_gripper_left_link/left_arm_link2': 0.34733053699633504, 'left_arm_gripper_left_link/left_arm_link3': 0.14536628411091038, 'left_arm_gripper_left_link/left_arm_link4': 0.08364889360886109, 'left_arm_gripper_left_link/left_arm_link5': 0.055001654856488995, 'left_arm_gripper_left_link/right_arm_link1': 0.6074117577017067, 'left_arm_gripper_left_link/right_arm_link2': 0.6150713320471645, 'left_arm_gripper_left_link/right_arm_link3': 0.633971747566285, 'left_arm_gripper_left_link/right_arm_link4': 0.6195876742479289, 'left_arm_gripper_left_link/right_arm_link5': 0.6202721255317581, 'left_arm_gripper_left_link/right_arm_link6': 0.6304640897104002, 'left_arm_gripper_left_link/right_arm_gripper_base_link': 0.5947881069861114, 'left_arm_gripper_left_link/right_arm_gripper_left_link': 0.601113808498766, 'left_arm_gripper_left_link/right_arm_gripper_right_link': 0.6479664752975391, 'left_arm_gripper_left_link/right_arm_gripper_camera_base_link': 0.6298603011295836, 'left_arm_gripper_right_link/lift_link': 0.3478491060901685, 'left_arm_gripper_right_link/head_yaw_link': 0.5676217487622125, 'left_arm_gripper_right_link/head_pitch_link': 0.5915626669092491, 'left_arm_gripper_right_link/left_arm_link1': 0.36083812028035983, 'left_arm_gripper_right_link/left_arm_link2': 0.35121596117851295, 'left_arm_gripper_right_link/left_arm_link3': 0.1491376614886306, 'left_arm_gripper_right_link/left_arm_link4': 0.08321321816870199, 'left_arm_gripper_right_link/left_arm_link5': 0.055037411006267384, 'left_arm_gripper_right_link/right_arm_link1': 0.5722516536701067, 'left_arm_gripper_right_link/right_arm_link2': 0.5802963216245678, 'left_arm_gripper_right_link/right_arm_link3': 0.5998228902007724, 'left_arm_gripper_right_link/right_arm_link4': 0.5849906780602961, 'left_arm_gripper_right_link/right_arm_link5': 0.583597649834589, 'left_arm_gripper_right_link/right_arm_link6': 0.5936620599898792, 'left_arm_gripper_right_link/right_arm_gripper_base_link': 0.5568236322328617, 'left_arm_gripper_right_link/right_arm_gripper_left_link': 0.5631636386258957, 'left_arm_gripper_right_link/right_arm_gripper_right_link': 0.6092766073263871, 'left_arm_gripper_right_link/right_arm_gripper_camera_base_link': 0.5915710233492821, 'left_arm_gripper_camera_base_link/lift_link': 0.3768958394432131, 'left_arm_gripper_camera_base_link/head_yaw_link': 0.5919037220147143, 'left_arm_gripper_camera_base_link/head_pitch_link': 0.6128708330253434, 'left_arm_gripper_camera_base_link/left_arm_link1': 0.3864786852365663, 'left_arm_gripper_camera_base_link/left_arm_link2': 0.3688429358276226, 'left_arm_gripper_camera_base_link/left_arm_link3': 0.16554591426838283, 'left_arm_gripper_camera_base_link/left_arm_link4': 0.08409463381596238, 'left_arm_gripper_camera_base_link/left_arm_link5': 0.07182259431522561, 'left_arm_gripper_camera_base_link/right_arm_link1': 0.6092763020395225, 'left_arm_gripper_camera_base_link/right_arm_link2': 0.6177240787444459, 'left_arm_gripper_camera_base_link/right_arm_link3': 0.6355191612584681, 'left_arm_gripper_camera_base_link/right_arm_link4': 0.6206749539534884, 'left_arm_gripper_camera_base_link/right_arm_link5': 0.6160222484871958, 'left_arm_gripper_camera_base_link/right_arm_link6': 0.6261011960797722, 'left_arm_gripper_camera_base_link/right_arm_gripper_base_link': 0.587436490324192, 'left_arm_gripper_camera_base_link/right_arm_gripper_left_link': 0.5935305537351161, 'left_arm_gripper_camera_base_link/right_arm_gripper_right_link': 0.6354581648279954, 'left_arm_gripper_camera_base_link/right_arm_gripper_camera_base_link': 0.6195749542337147, 'table': 0.025070149388737528, 'bottle_depth': 0.020930533484900714}, 'fk_chain': [{'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'chassis_base_joint'}, {'local': [[1.0, 0.0, 0.0, -0.0385], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.78], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'lift_joint'}, {'local': [[1.0, 0.0, 0.0, 0.2305], [0.0, 1.0, 0.0, 0.266], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_frame_joint'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_arm_connector'}, {'local': [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0613], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint1'}, {'local': [[1.0, 0.0, 0.0, 0.025], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0542], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint2'}, {'local': [[1.0, 0.0, 0.0, -0.26], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint3'}, {'local': [[1.0, 0.0, 0.0, 0.2315], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.075], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 1.0, 0.0], 'joint': 'left_arm_joint4'}, {'local': [[1.0, 0.0, 0.0, 0.0825], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.085], [0.0, 0.0, 0.0, 1.0]], 'axis': [0.0, 0.0, 1.0], 'joint': 'left_arm_joint5'}, {'local': [[1.0, 0.0, 0.0, 0.0395], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, -0.0945], [0.0, 0.0, 0.0, 1.0]], 'axis': [1.0, 0.0, 0.0], 'joint': 'left_arm_joint6'}, {'local': [[1.0, 1.734723475976807e-18, 8.277883586926826e-17, 8.326672684688674e-17], [1.734723475976807e-18, 1.0, -1.734723475976807e-18, -3.903127820947816e-17], [4.948027664680721e-17, 1.734723475976807e-18, 0.9999999999999999, 0.0], [0.0, 0.0, 0.0, 1.0]], 'axis': None, 'joint': 'left_gripper_connector'}], 'tip_offset': [0.217, 0.0, -0.01], 'measured_start_tcp': [0.7548797059217643, 0.2461938728380366, 0.7860930385280647]}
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
