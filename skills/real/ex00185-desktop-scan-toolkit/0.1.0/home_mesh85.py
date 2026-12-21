from pathlib import Path
import xml.etree.ElementTree as ET,re
exec(Path(__file__).with_name('check85.py').read_text().split("try:\n save")[0])
try:
 assert run('hostname')[0].strip()==b'xr-ex001-85'
 data,rc=run("""docker exec -i ex001-tools-1 bash -lc 'source /opt/ros/jazzy/setup.bash && source /opt/xr/bot/setup.bash && python3 -Bu -' <<'PY'
import rclpy,time
from std_msgs.msg import String
from rclpy.qos import QoSProfile,DurabilityPolicy
rclpy.init()
n=rclpy.create_node("ex85_description_read",enable_rosout=False,start_parameter_services=False)
a=[]
n.create_subscription(String,"/robot_description",lambda m:a.append(m.data),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
end=time.monotonic()+5
while time.monotonic()<end and not a:rclpy.spin_once(n,timeout_sec=.1)
print(a[0]);n.destroy_node();rclpy.shutdown()
PY
""")
 assert rc==0,data[:200]
 root=ET.fromstring(data)
 assert (out/'live85.urdf').read_bytes()==data
 done=set()
 for l in root.findall('link'):
  if l.get('name') not in ['left_arm_link2','left_arm_link4']:continue
  for m in l.findall('collision/geometry/mesh'):
   path=m.get('filename');print(l.get('name'),path,m.get('scale'))
   if path in done:continue
   done.add(path)
   if not re.fullmatch('package://[a-zA-Z0-9_./-]+',path) or '..' in path:continue
   src=path[10:];file='/opt/xr/bot/'+src.split('/')[0]+'/share/'+src
   b,rc=run('docker exec ex001-tools-1 cat '+file);assert rc==0,b[:100]
   (out/('collision_'+Path(src).name)).write_bytes(b)
finally:t.close()


