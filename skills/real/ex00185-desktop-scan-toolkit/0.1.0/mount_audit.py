from pathlib import Path
exec(Path(__file__).with_name('check85.py').read_text().split("try:\n save")[0])
try:
 assert run('hostname')[0].strip()==b'xr-ex001-85'
 save('static.json',"""docker exec -i ex001-tools-1 bash -lc 'source /opt/ros/jazzy/setup.bash && source /opt/xr/bot/setup.bash && python3 -Bu -' <<'PY'
import rclpy,json,time
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
rclpy.init()
n=rclpy.create_node("ex85_mount_info",enable_rosout=False,start_parameter_services=False)
a={}
def cb(m):
 for tr in m.transforms:
  v=tr.transform.translation;q=tr.transform.rotation
  row=[tr.header.frame_id,[v.x,v.y,v.z],[q.x,q.y,q.z,q.w]]
  if tr.child_frame_id in a and row!=a[tr.child_frame_id]:a["duplicate_"+tr.child_frame_id]=a[tr.child_frame_id]
  a[tr.child_frame_id]=row
n.create_subscription(TFMessage,"/tf_static",cb,QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
end=time.monotonic()+3
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
print(json.dumps(a))
n.destroy_node();rclpy.shutdown()
PY
""")
finally:t.close()


