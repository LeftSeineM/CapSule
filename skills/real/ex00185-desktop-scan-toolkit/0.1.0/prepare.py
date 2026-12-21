from pathlib import Path
p=Path(__file__).parent
s=(p/'live85.py').read_text()
s=s.replace(" sdk=read",''' info=get("intr", """docker exec -i ex001-tools-1 bash -lc 'source /opt/ros/jazzy/setup.bash && source /opt/xr/bot/setup.bash && python3 -Bu -' <<'PY'
import rclpy,json,time
from sensor_msgs.msg import CameraInfo
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
rclpy.init()
n=rclpy.create_node("ex85_info",enable_rosout=False,start_parameter_services=False)
a={}
for key in ("color","depth"):
 n.create_subscription(CameraInfo,"/camera_head_front/"+key+"/camera_info",lambda m,k=key:a.update({k:message_to_ordereddict(m)}),qos_profile_sensor_data)
end=time.monotonic()+5
while time.monotonic()<end and len(a)<2:rclpy.spin_once(n,timeout_sec=.1)
print(json.dumps(a))
n.destroy_node();rclpy.shutdown()
PY
""");print(info[:400])
 sdk=read''')
s=s.replace(' for obj in (r,r.head_camera,r.left_arm_camera,r.state):',''' for sub in (r.tf.subscribe_tf_static,r.tf.subscribe_tf):
  stream=sub(timeout=2)
  frames={}
  try:
   for j,batch in enumerate(stream):
    for tr in batch.transforms:
     v=tr.transform.translation;q=tr.transform.rotation;ts=tr.header.stamp
     frames[tr.child_frame_id]=[tr.header.frame_id,[v.x,v.y,v.z],[q.x,q.y,q.z,q.w],ts.sec*10**9+ts.nanosec]
    if j>=12 or (sub==r.tf.subscribe_tf_static and len(frames)>10):break
  except Exception as e:
   print("TFerror",str(e)[:200])
  finally:stream.close()
  print("TF",json.dumps(frames))
 for obj in ():''').replace("elif not l.startswith('BEFORE'):print(l)","elif l.startswith('TF '):print(list(json.loads(l[3:])))\n  elif not l.startswith('BEFORE'):print(l[:100])")
(p/'cal85.py').write_text(s)
