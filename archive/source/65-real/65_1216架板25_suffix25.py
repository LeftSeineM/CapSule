from tower26 import *
from tower_offline import relative_goal,support_geometry
from tower_cycle import resume
from robot import plan

def next_goal(observed):
    queue=resume(observed).queue
    if not queue:return None
    step=queue[0]
    need(step.part not in ('left_base','right_base'),'base review required')
    first='right_middle' if step.part=='left_middle' else None
    g=relative_goal(step,observed,.17,first)
    part=dict(g,dims=observed[step.part]['dims'])
    need(support_geometry(part,[observed[k] for k in step.supports],6),'unsupported footprint')
    return dict(part=step.part,goal=g,depends_on=list(step.supports))

def preview():
    p=PRIOR
    scene=load(m/'bridge_paths.json')['scene'];pieces=inventory((p/'s006_head.jpg').read_bytes(),decode_depth((p/'s006_depth.bin').read_bytes()))[1]
    for v in pieces:
        if v['kind'] in ('roof','short'):scene[v['kind']]=v
    sp={k:dict(v,placed=True,stable=True,supports=['table']) for k,v in load(m/'base.json')[-1]['supports'].items()}
    sequence=list(zip(task()[2:],['long','right_spare','left_spare','short','cap','roof']))
    for step,k in sequence:sp[step.part]=dict(scene[k],placed=False,stable=False)
    rows=[]
    for step,k in sequence:
        # In-memory prospective dependencies for geometric preview only. Never persisted as a measured scene.
        proposed=next_goal(sp);assert proposed['part']==step.part
        g=proposed['goal'];o=scene[k];src=dict(o,xy=np.array(o['center']),base=o['support_z']);part=dict(g,dims=DIMS[o['kind']]);sp[step.part]=dict(part,placed=True,stable=True,supports=step.supports)
        proposed.update(source=k,preview_only=True,source_provenance='frame 6' if k in ('roof','short') else 'archived scene')
        if k!='long':
            try:
                r=plan(src,g['center'],np.arctan2(*g['axis'][::-1]));proposed['joint6_peak_rad']={str(key):float(np.max(abs(v['qs'][:,5]))) for key,v in r.items()}
                proposed['joint6_check']=max(proposed['joint6_peak_rad'].values())<1.745
            except ValueError as e:proposed['ik_blocked']=str(e)
        print(proposed);rows.append(proposed)
    return rows
if __name__=='__main__':
    rows=preview();(HERE/'preview25.json').write_text(dump(rows),encoding='utf8')
