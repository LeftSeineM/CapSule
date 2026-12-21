"""Start one resident SDK owner with a bounded read-only boot take."""

import argparse
import json
import math
import time

from sdk65_runtime import BASE, ROOT, Runtime, exclusive_start, serve


def inspect_or_trial(owner, take_name, read_snapshot, record, *, site=None,
                     read_controller_log=None, run_trial=None, wait=time.sleep):
    """The optional validated site adapter runs in this owner process, outside IPC."""
    owner.start(take_name)
    start = read_snapshot(owner)
    record('startup_readback', **start)
    lift = start['lift_m']
    if not math.isfinite(lift) or abs(lift - .5) >= .002:
        reason = 'measured lift outside existing empty-trial calibration'
    elif site is None or read_controller_log is None or run_trial is None:
        reason = 'no reviewed site adapter, fresh collision path and handover proof'
    else:
        record('empty_trial_entered')
        return run_trial(owner, site, read_controller_log)
    record('read_only_hold', reason=reason)
    wait(4)
    record('read_only_end_readback', **read_snapshot(owner))
    archived = owner.finish(take_name)
    record('startup_take_sealed', result=archived)
    return None


def sdk_snapshot(owner):
    from sdk_checks import stationary_tf

    observed = owner.observe()
    sample, angles, error = stationary_tf(owner.client)
    lift = owner.client.lift.get_lift_position(timeout=2).position
    observed_lift = observed['positions']['lift_joint']
    if not math.isfinite(lift) or not abs(lift - observed_lift) < .002:
        raise RuntimeError('SDK lift feedback inconsistent')
    return {'boot_id': owner.expected[0], 'serial': owner.client.system.get_static_info(timeout=2).device_sn,
            'lift_m': lift, 'joint_angles': angles, 'tf_stamp_s': sample, 'tf_encoder_error': error,
            'reported_mode': observed['sdk_reported_mode']}


def factory(take_name, expected_boot):
    from pathlib import Path
    from sdk65_runtime import service_generation, NAME

    if not NAME.fullmatch(take_name) or (BASE / take_name).exists():
        raise RuntimeError('new take name required')
    if service_generation()[0] != expected_boot:
        raise RuntimeError('unexpected startup generation')
    started = time.monotonic_ns()
    owner = exclusive_start()

    def record(event, **fields):
        row = {'event': event, 'session': owner.session, 'wall_s': time.time(),
               'monotonic_ns': time.monotonic_ns(), 'elapsed_s': (time.monotonic_ns()-started)*1e-9,
               **fields}
        payload = json.dumps(row, allow_nan=False)
        print(payload, flush=True)
        root = Path(BASE / take_name)
        if root.is_dir():
            with (root / 'post_power_acceptance.jsonl').open('a', encoding='utf-8') as file:
                print(payload, file=file, flush=True)

    record('exclusive_sdk_connected', generation=owner.expected)
    try:
        inspect_or_trial(owner, take_name, sdk_snapshot, record)
    except Exception as exc:
        owner.invalidate(str(exc))
        record('read_only_fault_retaining_owner', reason=str(exc))
    return Runtime(ROOT, owner=owner)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('take')
    parser.add_argument('verified_boot')
    args = parser.parse_args()
    serve(ROOT, lambda: factory(args.take, args.verified_boot))
