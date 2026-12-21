from tower26 import *
from replay24 import Recorded
from tower_offline import support_geometry,relative_goal
from tower_cycle import resume
from robot import plan

def test_gap():
    rows=list(map(json.loads,(PRIOR/'station.jsonl').read_bytes().splitlines()))
    t=Trial(Recorded(PRIOR,rows[-3]));observations=[]
    for r in rows[-3:]:
        t.link=Recorded(PRIOR,r);s,q,a,h=t.capture()
        try:suggest(q,a,t.floor)
        except RuntimeError as e:assert 'restore clearance' in str(e)
        else:raise AssertionError('descent permitted while gap is small')
        u=restore_gap(q,a,t.arms,s['grips'],t.floor,t.gap_history[-1][-1]);cl=t.audit(q,u,s['grips'],s['grips']);delta=1000*(points(u)-points(q))
        assert np.max(abs(delta[1]))<.001 and delta[0,2]>1 and min(x[0] for x in t.gap_history)>0
        observations.append(dict(frame=r['seq'],wrist=a,offline_delta_mm=delta,mesh=cl))
    try:restore_gap(q,a,t.arms,s['grips'],t.floor,.780)
    except RuntimeError as e:assert 'finger too low' in str(e)
    else:raise AssertionError('recovery when clearance is unavailable')
    print('gap checks',len(observations),cl,delta)
    return observations

if __name__=='__main__':
    observations=test_gap();(HERE/'gap25.json').write_text(dump(observations),encoding='utf8')
