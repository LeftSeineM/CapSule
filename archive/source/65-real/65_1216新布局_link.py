"""Local client for a single serialized Sol SDK session with a fixed set of operations."""
from pathlib import Path
import sys,time,json,hashlib,base64,re,shlex,contextlib
from newscene import m,d,revision,load
sys.path.insert(0,str(m/'ds'))
import run_init65 as channel
class Link:
 def __init__(self,run,arm):
  assert re.fullmatch('[a-z0-9-]{5,48}',run) and arm in ('left','right')
  self.root=m/'post-runs'/run;self.root.mkdir(parents=True,exist_ok=False)
  self.run=run;self.arm=arm;self.log=(self.root/'client.jsonl').open('x',encoding='utf8',buffering=1);self.rev=revision(); self.seq=0
 def note(self,kind,**fields):
  self.log.write(json.dumps(dict(kind=kind,time=time.time(),**fields),ensure_ascii=False,allow_nan=False)+'\n')
 def start(self):
  self.ssh=channel.connect_robot(); stage=channel.REMOTE_BASE+'/post-'+self.run
  with self.ssh.open_sftp() as s:
   s.mkdir(stage);files=channel.upload_bundle(s,stage)
   for f in [m/'station_sdk.py',*[d/x for x in ('sdk65_lean.py','sdk65_runtime.py','sdk65_recording.py','calibration.json')]]:
    raw=f.read_bytes();dest=stage+'/'+f.name
    with s.open(dest,'wb') as w:w.write(raw)
    with s.open(dest,'rb') as r:assert r.read()==raw
    files[f.name]=dict(bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest())
   monitor=(m/'monitor_post.py').read_bytes()
   with s.open(stage+'/passive_monitor.py','wb') as w:w.write(monitor)
   files['passive_monitor.py']=dict(bytes=len(monitor),sha256=hashlib.sha256(monitor).hexdigest())
  self.note('start',files=files,revision=self.rev)
  self.si,self.so,self.se=self.ssh.exec_command(f'{channel.REMOTE_PYTHON} -Bu {stage}/station_sdk.py {self.arm}',timeout=85)
  self.si.channel.set_combine_stderr(True);hello=self.read();self.session=hello['session'];assert re.fullmatch('[a-f0-9]{32}',self.session) and hello['serial']=='CONFIGURE_DEVICE_SERIAL'
  print('live',self.session,self.arm,flush=True)
 def read(self):
  while True:
   line=self.so.readline()
   if not line:raise RuntimeError('SDK channel closed, check receipt')
   if line.startswith('SOL_PACKET '):return json.loads(line[11:])
   self.note('controller',line=line.strip()[:900])
 def request(self,op,**fields):
  self.seq+=1;msg=dict(op=op,session=self.session,seq=self.seq,**fields);self.note('request',request=msg)
  self.si.write(json.dumps(msg,allow_nan=False)+'\n');self.si.flush();r=self.read();assert r['session']==self.session and r['seq']==self.seq
  if op=='observe' and r.get('ok'):
   for k,meta in r['frames'].items():
    raw=base64.b64decode(meta['base64'],validate=True);assert hashlib.sha256(raw).hexdigest()==meta['sha256'];(self.root/meta['file']).write_bytes(raw)
  self.note('reply',reply={k:v for k,v in r.items() if k!='frames'})
  if not r.get('ok'):raise RuntimeError(str(r)[:700])
  return r
 def status(self):return self.request('status')
 def state_payload(self):return self.status()['state']
 def observe(self,include_images=True):return self.request('observe')
 def execute(self,command):
  if self.rev!=revision():raise RuntimeError('revision changed')
  return self.request('execute',command=command,expected=self.checked_start)
 def finish(self):
  self.si.channel.shutdown_write();r=self.read();assert r['session']==self.session and r['sealed'];self.note('sealed',summary=r)
  code=self.so.channel.recv_exit_status();print('sealed',code,r['frames'],flush=True)
  with self.ssh.open_sftp() as s,(self.root/'download.txt').open('x',encoding='utf8') as out,contextlib.redirect_stdout(out):
   manifest,digest,verified=channel.pull_package(s,'CONFIGURE_LOCAL_PATH'+self.session,self.root,out)
  self.note('verified',manifest=digest,count=len(verified));self.ssh.close();self.log.close()
