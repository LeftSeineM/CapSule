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

