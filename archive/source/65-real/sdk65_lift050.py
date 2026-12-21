"""Supervised, one-shot 65 lift-to-0.500 entry, held outside the runtime IPC."""

from dataclasses import dataclass
import json
import math
import time


SERIAL = 'CONFIGURE_DEVICE_SERIAL'
TARGET_M = .500
HOME_LIMIT_RAD = .060


class Blocked(RuntimeError):
    pass


def require(ok, reason):
    if not ok:
        raise Blocked(reason)


@dataclass(frozen=True)
class Readback:
    wall_s: float
    height_m: float
    arms: tuple
    other_axes: tuple  # Site adapter supplies both jaws, head and base readback.


def checked(owner, site, phase, sample):
    owner.checked()
    require(owner.take and owner.take.healthy(), 'three-view recording unavailable')
    require(owner.client.system.get_static_info(timeout=2).device_sn == SERIAL, 'wrong SDK follower')
    require(len(sample.arms) == 12 and len(sample.other_axes) >= 6 and
            all(map(math.isfinite, (sample.height_m, *sample.arms, *sample.other_axes))), 'incomplete SDK feedback')
    require(0 <= time.time()-sample.wall_s < .30, 'SDK feedback stale')
    # The site verifier must consume fresh independent evidence for this phase,
    # including exclusion, emergency-stop supervision, hardware state and sweep.
    site.verify_current(owner, phase, sample)
    require(0 <= time.time()-sample.wall_s < .30, 'SDK feedback expired during checks')


def run_once(owner, site, make_lift_parameter, *, wait=time.sleep):
    """No real site adapter is bundled. An incomplete proof blocks before enabling."""
    require(owner.take and owner.controller is None, 'exclusive recorded unbound session required')
    take = owner.take
    started = time.monotonic_ns()
    try:
        with (take.root / 'lift050_once.jsonl').open('x', encoding='utf-8') as stream:
            def record(event, **fields):
                row = dict(event=event, wall_s=time.time(), mono_ns=time.monotonic_ns(),
                           elapsed_s=(time.monotonic_ns()-started)*1e-9, session=owner.session, **fields)
                print(json.dumps(row, allow_nan=False), file=stream, flush=True)

            try:
                start = site.read_verified(owner.client)
                checked(owner, site, 'both_sweeps_and_safe_handover', start)
                require(abs(start.height_m-.78) <= .015, 'initial lift outside reviewed startup band')
                need_home = max(map(abs, start.arms)) >= HOME_LIMIT_RAD
                # Use only an official, reviewed SDK work-mode transition. A
                # successful RPC alone does not establish controller activation.
                site.enter_sdk_work_verified(owner, start)
                if need_home:
                    before = site.read_verified(owner.client)
                    checked(owner, site, 'native_homing_swept_path', before)
                    sent = time.time()
                    record('home_requested', height=before.height_m, arms=before.arms)
                    reply = owner.client.robot_control.homing(timeout=20.)
                    record('home_reply', accepted=reply.is_success)
                    require(reply.is_success, 'native homing rejected')
                    settled = site.read_verified(owner.client)
                    checked(owner, site, 'home_completed', settled)
                    require(settled.wall_s > sent and max(map(abs, settled.arms)) < HOME_LIMIT_RAD
                            and abs(settled.height_m-before.height_m) < .002, 'home physical readback not confirmed')
                    site.verify_homing_controller(owner, sent, settled.wall_s)
                baseline = site.read_verified(owner.client)
                checked(owner, site, 'descent_sweep', baseline)
                require(max(map(abs, baseline.arms)) < HOME_LIMIT_RAD, 'both arms must be near home')
                require(abs(baseline.height_m-.78) <= .015, 'descent starting height changed')
                site.verify_absolute_lift_controller(owner, baseline)
                checked(owner, site, 'descent_command', baseline)
                command_at = time.time()
                record('lift_requested', initial_m=baseline.height_m, target_m=TARGET_M, arms=baseline.arms)
                reply = owner.client.lift.set_lift_position(make_lift_parameter(position=TARGET_M), timeout=6)
                record('lift_reply', accepted=reply.is_success)
                require(reply.is_success, 'lift target rejected; do not retry')
                stable = 0
                until = time.monotonic()+22
                previous = baseline.height_m
                while time.monotonic() < until:
                    sample = site.read_verified(owner.client)
                    checked(owner, site, 'descending_or_settled', sample)
                    require(sample.wall_s > command_at and TARGET_M-.005 <= sample.height_m <= previous+.003,
                            'lift feedback moved outside checked descending envelope')
                    require(len(sample.other_axes) == len(baseline.other_axes), 'other-axis feedback changed shape')
                    require(max(abs(a-b) for a,b in zip(sample.arms,baseline.arms,strict=True)) < .017 and
                            max(abs(a-b) for a,b in zip(sample.other_axes,baseline.other_axes,strict=True)) < .017,
                            'non-lift axes did not hold')
                    record('lift_readback', height_m=sample.height_m, source_wall_s=sample.wall_s, arms=sample.arms)
                    previous = sample.height_m
                    stable = stable+1 if abs(sample.height_m-TARGET_M)<.005 else 0
                    if stable == 3:
                        record('lift_settled', height_m=sample.height_m, stable_samples=stable)
                        return sample
                    wait(.3)
                raise Blocked('lift did not settle in the reviewed interval; do not retry')
            except Exception as error:
                record('blocked', reason=str(error))
                raise
    except Exception as error:
        owner.invalidate(str(error))
        raise
