"""Sol client for the existing r01 daemon. No changes to motor or firmware limits.
Read-only refresh is bounded. The reviewed submission path never retries a write.
"""
from __future__ import annotations
import math
import time
from pathlib import Path
import hashlib
from sdk65_sol_client import SolClient
from sdk65_runtime import Fault, ensure
from sdk65_motion import check_shape, LIMIT

ORDER=tuple(f"{side}_arm_joint{i}" for side in ("left","right") for i in range(1,7))+(
    "left_arm_gripper","right_arm_gripper","lift_joint","head_pitch_joint","head_yaw_joint")
CAMERAS={"head":"head_camera.get_rgb_image","depth":"head_camera.get_depth_image",
         "left":"left_arm_camera.get_raw_image","right":"right_arm_camera.get_raw_image"}
SYNC_ERRORS=frozenset(("unsynchronized RGB-D","old camera frame"))
MAX_AGE=.30
MAX_SKEW=.10


def ordered_state(message):
    names=list(message['name'])
    positions=list(message['position'])
    ensure(len(names)==len(set(names))==len(positions),"ambiguous joint record")
    values=dict(zip(names,positions))
    missing=[k for k in ORDER if k not in values]
    ensure(not missing,'incomplete named measurement: '+','.join(missing))
    q=[values[k] for k in ORDER]
    ensure(all(type(x) in (float,int) and math.isfinite(x) for x in q),'invalid measurement')
    return q


def conflicts(positions,side):
    """Diagnostics only. A home or lift is not a sampled arm trajectory."""
    ensure(side in ('left','right','both') and len(positions)==17,'trajectory diagnostic shape')
    bad=[]
    for k,x in enumerate(positions[:12]):
        if side!='both' and ('left','right')[k//6]!=side:continue
        lo,hi=LIMIT[0][k%6],LIMIT[1][k%6]
        if max(lo+.03,x-.004)>=min(hi-.03,x+.004):bad.append(ORDER[k])
    return bad


def summarize(frames,now):
    stamps={name:frames[name]['stamp'] for name in CAMERAS}
    ensure(all(type(t) in (float,int) and math.isfinite(t) and 0<t<=now for t in stamps.values()),
           'invalid camera clock')
    oldest=min(stamps.values())
    return max(stamps.values())-oldest,now-oldest


class AdaptiveSolClient(SolClient):
    """Use from the existing locked session. No direct Robot instantiation."""
    def _same(self,baseline):
        after=self.status()
        ensure(not after['active_request'] and not after['motion_locked'] and
               after['state']['recording']==baseline['state']['recording'] and
               after['state']['stage_bound']==baseline['state']['stage_bound'],
               'activity changed during observation')

    def measured_start(self):
        return ordered_state(self.read('state.get_all_joint_states')['data'])

    def trajectory_scene(self, side):
        """Screen an ordinary arm segment before requesting images. Read only."""
        positions = self.measured_start()
        blocked = conflicts(positions, side)
        if blocked:
            return dict(positions=positions, conflicts=blocked, frames=None)
        session=self.status()
        ensure(not session['active_request'] and not session['motion_locked'],'no stable observation window')
        self.acquisition_trace=['group']
        frames=self._verified(super().rgbd(),session)
        return dict(positions=positions, conflicts=[], frames=frames)

    def rgbd(self):
        session=self.status()
        ensure(not session['active_request'] and not session['motion_locked'],'no stable observation window')
        self.acquisition_trace=[]
        begin=time.monotonic()
        # The first native group uses the existing four parallel SDK channels.
        for _ in range(3):
            if time.monotonic()-begin>1.5: break
            try:
                group=super().rgbd()
                self.acquisition_trace.append('group')
                return self._verified(group,session)
            except Fault as exc:
                if str(exc) not in SYNC_ERRORS:raise
                self.acquisition_trace.append(str(exc))
                self._same(session)
        # Reacquire only old frames, never change or synthesize an exposure time.
        frames={}
        for channel in ('depth','head','left','right'):
            ensure(time.monotonic()-begin<2.5,'observation window expired')
            frames[channel]=self.read(CAMERAS[channel])
            self.acquisition_trace.append(channel)
        for _ in range(5):
            skew,age=summarize(frames,time.time())
            if skew<=MAX_SKEW and age<=MAX_AGE:
                return self._verified(frames,session)
            if time.monotonic()-begin>2.5:break
            key=min(CAMERAS,key=lambda k:frames[k]['stamp'])
            fresh=self.read(CAMERAS[key])
            ensure(fresh['stamp']>frames[key]['stamp'],'camera did not advance')
            self.acquisition_trace.append('refresh '+key)
            frames[key]=fresh
        raise Fault('unsynchronized RGB-D')

    def _verified(self,group,session):
        for channel in CAMERAS:
            info=group[channel]
            path=Path(info['path'])
            ensure(path.parent.resolve()==(self.root/'captures').resolve() and not path.is_symlink(),
                   'unexpected camera artifact')
            buf=path.read_bytes()
            ensure(len(buf)==info['bytes'] and hashlib.sha256(buf).hexdigest()==info['sha256'],
                   'camera payload mismatch')
        self._same(session)
        skew,age=summarize(group,time.time())
        ensure(skew<=MAX_SKEW and age<=MAX_AGE,'unsynchronized RGB-D')
        return dict(group,skew_s=skew,oldest_age_s=age,acquisition=list(self.acquisition_trace))

    def diagnose(self,command):
        """Dry diagnostic. Never creates evidence or an executable receipt."""
        op=command.get('kind')
        q=self.measured_start()
        issues=[]
        if op=='trajectory':
            bad=conflicts(q,command.get('side'))
            if bad:issues.append(dict(category='no_feasible_first_sample',axes=bad))
        if op=='lift' and max(map(abs,q[:12]))>=.06:
            issues.append(dict(category='home_required_before_lift'))
        try:check_shape(command)
        except (KeyError,ValueError,TypeError,Fault) as exc:
            issues.append(dict(category='command_shape',detail=str(exc)))
        return dict(kind=op,positions=q,issues=issues,reviewed=False,submitted=False)

    def prepare_stage(self,command,*,review,quality=None):
        """Task preferences are informational. A safety reviewer must still supply all live evidence."""
        diagnostics=self.diagnose(command)
        ensure(not diagnostics['issues'],str(diagnostics['issues']))
        receipt=super().prepare(command,source_positions=diagnostics['positions'],review=review)
        return dict(receipt,quality=quality)
