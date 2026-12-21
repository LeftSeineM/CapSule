"""Replay camera measurements only, with no device transport."""
from resume25 import *
import base64

class Recorded:
    def __init__(self,p,r):self.p=p;self.r=r
    def observe(self):
        r=self.r
        return dict(seq=r['seq'],state=r['state'],frames={k:dict(v,base64=base64.b64encode((self.p/v['file']).read_bytes())) for k,v in r['meta'].items()})
    def note(self,*args,**kwargs):pass
    def execute(self,*args):raise AssertionError('replay cannot execute')

def main():
    stats=[]
    for p in [m/'post-runs/board-onecmd-23',PRIOR]:
        for r in map(json.loads,(p/'station.jsonl').read_bytes().splitlines()):
            if r['event']!='frames':continue
            record=Recorded(p,r);frames=raw(record.observe());_,_,b=surface(decode_depth(frames['depth']),load(m/'bridge_paths.json')['scene']['long']);z=b['center'][2]
            a=wrists(frames,r['state'],z)
            for side,v in zip(SIDES,a):
                stats.append(dict(run=p.name,seq=r['seq'],side=side,old_mm=v['px']*.23,projected_mm=v['projected']*1000,metric_mm=v['metric']*1000,diff_mm=abs(v['projected']-v['metric'])*1000))
    t=Trial(record);s,q,a,h=t.capture();stage,u=suggest(q,a,t.floor);delta=1000*(points(u)-points(q));clear=t.audit(q,u,s['grips'],s['grips'])
    assert len(stats)==32 and max(x['diff_mm'] for x in stats)<3 and stage=='servo' and -2.01<delta[0,0]<-1 and np.max(abs(delta[1]))<.01
    try:t.capture()
    except RuntimeError as exc:assert 'repeated frame' in str(exc)
    else:raise AssertionError('stale frame allowed')
    res=dict(readings=stats,maximum_difference_mm=max(x['diff_mm'] for x in stats),stale_rejected=True,offline_candidate_mm=delta.tolist(),mesh=clear)
    print(res['maximum_difference_mm'],stats[-2:],delta,clear);(HERE/'replay24.json').write_text(dump(res),encoding='utf8')
if __name__=='__main__':main()
