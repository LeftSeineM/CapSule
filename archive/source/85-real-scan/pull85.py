from pathlib import Path
import hashlib,json,sys,subprocess
exec(Path(__file__).with_name('check85.py').read_text().split("try:\n save")[0])
id='run85-20261219-034502'
folder='CONFIGURE_LOCAL_PATH'+id+'/'
assert run('hostname')[0].strip()==b'xr-ex001-85'
try:
 for cam in ['head','left','right']:
  path=out/(id+'-'+cam+'.mjpg');src=folder+cam+'.mjpg'
  if not path.exists():
   c=t.open_session();c.exec_command('cat '+src);c.shutdown_write()
   with path.open('xb') as f:
    while True:
     b=c.recv(1048576)
     if not b:break
     f.write(b)
   assert c.recv_exit_status()==0;c.close()
  h=hashlib.file_digest(path.open('rb'),'sha256').hexdigest()
  assert h==run('sha256sum '+src)[0].split()[0].decode()
  print(cam,path.stat().st_size,h,flush=True)
finally:t.close()
