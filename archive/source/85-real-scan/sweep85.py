from approach85 import *
import sys
i=int(sys.argv[1]);a=np.array(json.loads(sys.argv[2]));j=current(i)
assert np.all(a<np.array([.3,2.2,0,1.1,.05,.25])) and np.all(a>[-.02,0,-2.1,-.02,-.15,-.02]) and max(abs(a-j))<=.24
rep=validate(np.linspace(j,a,13));print('lowest gap',rep['distance']['above scene'])
print('delta',np.subtract(rep['tips'][-1],rep['tips'][0]))
print('finger boxes',np.round([bounds(k) for k in tips],4))
Path(run+str(i)+'-sweep.json').write_text(json.dumps(dict(q=j.tolist(),goal=a.tolist(),rep=rep)))
