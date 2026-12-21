import sys;sys.path.insert(0,'.tmp/prove65-new0821/onecmd');from tower25 import *
from replay24 import Recorded
from bridge25 import *
r=json.loads((PRIOR/'station.jsonl').read_bytes().splitlines()[-1]);t=Trial(Recorded(PRIOR,r));s,q,a,h=t.capture();q=np.array([solve(i,[x,y,t.floor+.0166],fk(i,v)[1],v) for i,(v,x,y) in enumerate(zip(q,[.576,.5746],[.0857,-.1636]))]);ts=time.monotonic();p=plan_bridge(t,q,[.48]*2);print(p['reports'],p['delta'],time.monotonic()-ts)
