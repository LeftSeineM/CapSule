"""Local client for a single serialized Sol SDK session with a fixed set of operations."""
from pathlib import Path
import sys,time,json,hashlib,base64,re,shlex,contextlib
from newscene import m,d,revision,load
sys.path.insert(0,str(m/'ds'))
import run_init65 as channel
class ViewLink:
 def __init__(self,run,arm,server_script=None,monitor_script=None):
  assert re.fullmatch('[a-z0-9-]{5,48}',run) and arm=='both'
  self.root=m/'post-runs'/run;self.root.mkdir(parents=True,exist_ok=False)
  self.run=run;self.arm=arm;self.log=(self.root/'client.jsonl').open('x',encoding='utf8',buffering=1);self.rev=revision(); self.seq=0
  self.server_script=Path(server_script) if server_script else m/'view_sdk.py'
  self.monitor_script=Path(monitor_script) if monitor_script else m/'monitor_post.py'
  self.terminal=False;self.failure=None;self.sealed=None;self.finished=False;self.package_verified=False
 def note(self,kind,**fields):
  self.log.write(json.dumps(dict(kind=kind,time=time.time(),**fields),ensure_ascii=False,allow_nan=False)+'\n')
 def start(self):
  self.ssh=channel.connect_robot(); stage=channel.REMOTE_BASE+'/post-'+self.run
  with self.ssh.open_sftp() as s:
   s.mkdir(stage);files=channel.upload_bundle(s,stage)
   for f in [self.server_script,*[d/x for x in ('sdk65_lean.py','sdk65_runtime.py','sdk65_recording.py','calibration.json')]]:
    raw=f.read_bytes();dest=stage+'/'+f.name
    with s.open(dest,'wb') as w:w.write(raw)
    with s.open(dest,'rb') as r:assert r.read()==raw
    files[f.name]=dict(bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest())
   monitor=self.monitor_script.read_bytes()
   with s.open(stage+'/passive_monitor.py','wb') as w:w.write(monitor)
   with s.open(stage+'/passive_monitor.py','rb') as r:
    if r.read()!=monitor:raise RuntimeError('monitor upload mismatch')
   files['passive_monitor.py']=dict(bytes=len(monitor),sha256=hashlib.sha256(monitor).hexdigest())
  self.note('start',files=files,revision=self.rev)
  self.si,self.so,self.se=self.ssh.exec_command(f'{channel.REMOTE_PYTHON} -Bu {stage}/{self.server_script.name} {self.arm}',timeout=85)
  self.si.channel.set_combine_stderr(True);hello=self.read();self.session=hello['session'];assert re.fullmatch('[a-f0-9]{32}',self.session) and hello['serial']=='CONFIGURE_DEVICE_SERIAL'
  print('live',self.session,self.arm,flush=True)
 def read(self):
  while True:
   line=self.so.readline()
   if not line:
    if self.sealed is not None:return self.sealed
    raise RuntimeError('SDK channel closed before terminal packet, check receipt')
   if line.startswith('SOL_PACKET '):
    packet=json.loads(line[11:])
    if 'sealed' in packet:self.sealed=packet
    return packet
   self.note('controller',line=line.strip()[:900])
 def request(self,op,**fields):
  if self.terminal or self.sealed is not None:
   raise RuntimeError('SDK session terminal; request not sent: '+op)
  self.seq+=1;msg=dict(op=op,session=self.session,seq=self.seq,**fields);self.note('request',request=msg)
  self.si.write(json.dumps(msg,allow_nan=False)+'\n');self.si.flush();r=self.read()
  if 'sealed' in r:
   self.terminal=True;raise RuntimeError('SDK session sealed before reply for seq '+str(self.seq))
  assert r['session']==self.session and r['seq']==self.seq
  if op=='observe' and r.get('ok'):
   for k,meta in r['frames'].items():
    raw=base64.b64decode(meta['base64'],validate=True);assert hashlib.sha256(raw).hexdigest()==meta['sha256'];(self.root/meta['file']).write_bytes(raw)
  self.note('reply',reply={k:v for k,v in r.items() if k!='frames'})
  if not r.get('ok'):
   self.terminal=True;self.failure=r
   raise RuntimeError(str(r)[:700])
  return r
 def status(self):return self.request('status')
 def state_payload(self):return self.status()['state']
 def observe(self,include_images=True):return self.request('observe')
 def execute(self,command):
  if self.rev!=revision():raise RuntimeError('revision changed')
  return self.request('execute',command=command,expected=self.checked_start)
 def finish(self):
  if self.finished:return self.sealed
  seal_error=None;package_error=None
  try:
   try:self.si.channel.shutdown_write()
   except Exception:self.note('shutdown_write_already_closed',terminal=self.terminal)
   r=self.sealed
   if r is None:
    r=self.read()
    if 'sealed' not in r:raise RuntimeError('unexpected packet while sealing: '+str(r)[:160])
   assert r['session']==self.session and r['sealed'];self.note('sealed',summary=r)
   code=self.so.channel.recv_exit_status();print('sealed',code,r['frames'],flush=True)
  except Exception as exc:
   seal_error=exc;self.note('seal_read_error',error=repr(exc),terminal=self.terminal,failure=self.failure)
  try:
   with self.ssh.open_sftp() as s,(self.root/'download.txt').open('x',encoding='utf8') as out,contextlib.redirect_stdout(out):
    manifest,digest,verified=channel.pull_package(s,'CONFIGURE_LOCAL_PATH'+self.session,self.root,out)
   self.package_verified=True;self.note('verified',manifest=digest,count=len(verified))
  except Exception as exc:
   package_error=exc;self.note('package_error',error=repr(exc))
  finally:
   self.finished=True
   if self.terminal:self.note('terminal_failure_receipt',failure=self.failure)
   try:self.ssh.close()
   except Exception:pass
   self.log.close()
  if seal_error is not None or package_error is not None:
   if self.package_verified and seal_error is not None:
    print('recovered package without sealed packet',flush=True);return {'sealed':False,'package_recovered':True}
   raise RuntimeError(f'finish failed: seal={seal_error!r} package={package_error!r}')
  return self.sealed
