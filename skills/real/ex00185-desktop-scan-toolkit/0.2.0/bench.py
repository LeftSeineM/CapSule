from scene import *
from sklearn.tree import DecisionTreeClassifier
import sklearn
cv.setNumThreads(1)
test=cv.imread('lower4_final_head.jpg')
assert not np.array_equal(im,test)
def features(im):
 small=cv.resize(im,(640,360),interpolation=cv.INTER_AREA)
 return np.dstack([small,cv.cvtColor(small,cv.COLOR_BGR2LAB),cv.absdiff(small,cv.blur(small,(25,25)))]).reshape(-1,9)
model=DecisionTreeClassifier(max_depth=7,min_samples_leaf=20,random_state=85)
model.fit(features(im),(labels[::2,::2]>0).ravel())
t=model.tree_;save('tree',dict(version=sklearn.__version__,left=t.children_left,right=t.children_right,feature=t.feature,threshold=t.threshold,value=t.value))
def predict(im):
 mask=model.predict(features(im)).reshape(360,640).astype('uint8')
 mask=cv.morphologyEx(mask,cv.MORPH_CLOSE,np.ones((4,4),np.uint8))
 N,lab,s,_=cv.connectedComponentsWithStats(mask)
 good=np.where((s[:,4]>120)&(s[:,4]<16000))[0];good=good[good>0]
 return cv.resize(lab.astype('uint16'),(1280,720),interpolation=cv.INTER_NEAREST),good
times=[]
for k in range(35):
 start=time.perf_counter();pred,ids=predict(test);times.append(1000*(time.perf_counter()-start))
gt=label(hold);metrics=[];found=set();render=test.copy()
for i in range(1,8):
 ref=gt==i
 best=max([(np.sum((pred==j)&ref)/np.sum((pred==j)|ref),int(j)) for j in ids]+[(0,-1)])
 iou,j=best
 if iou>=.5 and j not in found:found.add(j)
 metrics.append(dict(id=i,best=j,iou=iou,dice=2*iou/(1+iou)))
 cv.polylines(render,[np.array(hold[i-1])],True,(255,235,50),2)
for j in ids:
 mask=(pred==j).astype('uint8');cv.drawContours(render,cv.findContours(mask,cv.RETR_EXTERNAL,cv.CHAIN_APPROX_SIMPLE)[0],-1,(80,245,80) if j in found else (30,40,255),2)
cv.imwrite('test.jpg',render);cv.imwrite('pred.png',pred)
report=dict(metrics=metrics,hits=len(found),false_positive=len(ids)-len(found),targets=7,mean_iou=np.mean([m['iou'] for m in metrics]),mean_dice=np.mean([m['dice'] for m in metrics]),cpu_ms_p50_p95=np.percentile(times[5:],[50,95]),all_ms=times,tree_nodes=t.node_count,cv=cv.__version__,numpy=np.__version__,sklearn=sklearn.__version__)
save('benchmark',report);print(report['hits'],report['false_positive'],report['mean_iou'],report['mean_dice'],report['cpu_ms_p50_p95'],metrics)
