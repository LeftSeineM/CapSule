"""Single supervised, in-process empty-arm acceptance sequence. No CLI, connection or mode bypass.
Site interlocks, current collision review and physical handover evidence must be supplied
by the authorised session owner. This is not a replacement for a safety controller.
"""
from __future__ import annotations
import json
import math
import time
from pathlib import Path

from guarded_tower_executor import latest_transition, TRAJECTORY, JOINT_CONTROLLERS
from post_home_recovery import SwitchPreconditions, valid_home, RecoveryBlocked
from sdk65_recording import SERIAL
from sdk65_empty_audit import score

LIMITS = json.loads(Path(__file__).with_name("calibration.json").read_bytes())["limits"]


def require(condition, detail):
    if not condition:
        raise RecoveryBlocked(detail)


def check_sample(sample, *, home=False, newer_than=0.):
    require(newer_than < sample.wall_s and 0 <= time.time()-sample.wall_s < .30, 'expired sample')
    require(len(sample.angles)==12 and all(map(math.isfinite,sample.angles))
            and abs(sample.lift_m-.50)<.002,'invalid joint or lift reading')
    if home:
        require(valid_home(sample),'home posture not confirmed')
    else:
        for q,lo,hi in zip(sample.angles,LIMITS[0]*2,LIMITS[1]*2,strict=True):
            require(lo<=q<=hi,'measured joint outside limits')


def check_path(q0, q1):
    require(len(q0)==len(q1)==12 and all(map(math.isfinite,(*q0,*q1))),'invalid plan')
    require(tuple(q0[1:])==tuple(q1[1:]),'test must isolate left joint 1')
    require(.034 < abs(q1[0]-q0[0]) <= .057001,'unusable probe excursion')
    for pose in (q0,q1):
        for v,lo,hi in zip(pose[:6],*LIMITS,strict=True):
            require(lo+.03 < v < hi-.03,'probe endpoints lack existing segment margin')


def split(q):
    return (q[:6],q[6:])


def run_once(owner, site, read_log):
    """Requires the session owner to have started recording. No motion request over IPC.
    site supplies recent evidence, SDK stationary measurements and a reviewed probe target.
    site.verify must check ongoing exclusion, emergency stop supervision, confirmed empty
    load, no queued targets, health, correct controller generation, and the swept volume.
    """
    require(owner.take is not None and owner.controller is None,'needs unbound recorded session')
    ensure_session=owner.session
    take=owner.take
    t0=time.monotonic_ns()
    with (take.root/'empty_acceptance.jsonl').open('x',encoding='utf8') as f:
        def log(event,**data):
            print(json.dumps(dict(session=ensure_session,event=event,wall=time.time(),
                                  elapsed_s=(time.monotonic_ns()-t0)*1e-9,**data),
                             allow_nan=False),file=f,flush=True)

        def verify(stage, *path):
            owner.checked()
            require(owner.session==ensure_session and owner.take is take and take.healthy(),
                    'session, take or feed changed')
            proof=site.verify(owner,stage,*path)
            require(isinstance(proof,SwitchPreconditions) and proof.serial==SERIAL and
                    all(value is True for name,value in vars(proof).items() if name!='serial'),
                    'handover, clearance, load, health, recording or queue unverified')
            return proof

        try:
            log('begin')
            verify('check_handover')
            before=site.read_stationary(owner.client)
            check_sample(before,home=True)
            verify('home_sweep',before)
            owner.checked()
            check_sample(before,home=True)
            started=time.time()
            log('homing_requested',q=before.angles)
            reply=owner.client.robot_control.homing(timeout=20.)
            require(reply.is_success,'home request failed')
            home=site.read_stationary(owner.client)
            check_sample(home,home=True,newer_than=started)
            target,stamp,activated=latest_transition(read_log())
            require(target==11 and stamp is not None and started<=stamp<=activated.wall_s<=home.wall_s
                    and TRAJECTORY in activated.active and JOINT_CONTROLLERS<=activated.inactive,
                    'fresh homing transition not confirmed')
            log('home_confirmed',q=home.angles)
            proof=verify('post_home',home)
            check_sample(home,home=True,newer_than=started)
            origin=owner.bind_after_home(proof,read_log,home.angles[6:])
            check_sample(origin,home=True,newer_than=home.wall_s)
            q0=tuple(origin.angles)
            q1=tuple(site.reviewed_target(origin))
            check_path(q0,q1)
            log('ready',q=q0,target=q1)
            feedback=[]
            for name,first,last in (('outbound',q0,q1),('return',q1,q0)):
                sample=site.read_stationary(owner.client)
                check_sample(sample,newer_than=origin.wall_s if not feedback else feedback[-1].wall_s)
                require(max(abs(a-b) for a,b in zip(sample.angles,first,strict=True))<.017,
                        'starting pose differs from checked path')
                check_path(tuple(sample.angles),(last[0],*sample.angles[1:]))
                verify(name,sample,first,last)
                check_sample(sample)
                sent=time.time()
                log(name+'_start',q=sample.angles,target=last)
                owner.run_stage('segment',split(first),split(last),.07,(-.015,.015))
                observed=site.read_stationary(owner.client)
                check_sample(observed,newer_than=sent)
                log(name+'_readback',q=observed.angles,measured_s=observed.wall_s)
                require(max(abs(a-b) for a,b in zip(last,observed.angles,strict=True))<.017,
                        'endpoint did not follow')
                feedback.append(observed)
            stats=score(split(q0),split(q1),split(feedback[0].angles),split(feedback[1].angles))
            require(stats['endpoints_consistent'],'motion incomplete')
            verify('final',feedback[-1])
            owner.end_binding()
            log('complete',stats=stats)
            return stats
        except Exception as exc:
            owner.invalidate(str(exc))
            log('blocked',reason=str(exc))
            raise
