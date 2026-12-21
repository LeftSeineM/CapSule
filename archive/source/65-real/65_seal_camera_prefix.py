"""Seal the completed part of an independent, still-running SDK camera capture."""

import hashlib
import json
from pathlib import Path
import pickle
import sys
import time


def seal_stream(source, destination, cutoff):
    name = source.name.removesuffix('_timestamps.jsonl')
    binary_name = name + '.pkl'
    digest = hashlib.sha256()
    count = 0
    first = last = None
    with (
        source.open('rb') as stamps,
        source.with_name(binary_name).open('rb') as raw,
        (destination / source.name).open('xb') as index,
        (destination / binary_name).open('xb') as video,
        source.with_name(binary_name).open('rb') as original_bytes,
    ):
        for line in stamps:
            entry = json.loads(line)
            if entry['wall'] > cutoff:
                break
            wall, jpeg = pickle.load(raw)
            if wall != entry['wall'] or entry['frame'] != count or not jpeg.startswith(b'\xff\xd8'):
                raise ValueError(f'Frame and index disagree for {name} at {count}')
            index.write(line)
            first = entry if first is None else first
            last = entry
            count += 1
        else:
            raise RuntimeError(f'{name} has no flushed frame after the cutoff')
        if last is None or cutoff - last['wall'] > 0.12:
            raise RuntimeError(f'{name} does not cover the common cutoff')
        length = raw.tell()
        remaining = length
        while remaining:
            payload = original_bytes.read(min(remaining, 4 * 1024 * 1024))
            if not payload:
                raise EOFError(f'Missing bytes in {binary_name}')
            video.write(payload)
            digest.update(payload)
            remaining -= len(payload)
    (destination / f'{name}_last.jpg').write_bytes(jpeg)
    return {
        'frames': count, 'bytes': length, 'first': first, 'last': last,
        'sha256': digest.hexdigest(),
        'timestamps_sha256': hashlib.sha256((destination / source.name).read_bytes()).hexdigest(),
    }


def seal(root):
    events = [json.loads(line) for line in (root / 'stage.jsonl').read_text().splitlines()]
    by_name = {event['event']: event for event in events}
    cutoff = by_name['sealed_candidate_final']['ts']
    source = root / 'sdk_camera_originals'
    target = root / 'timed_run_sealed'
    staging = root / 'timed_run_seal_pending'
    if target.exists():
        raise FileExistsError(target)
    staging.mkdir()
    cameras = {}
    for name in ('head', 'left_arm', 'right_arm'):
        path = source / f'{name}_rgb_stream_timestamps.jsonl'
        cameras[name] = seal_stream(path, staging, cutoff)
    summary = {
        'seal_type': 'verified byte prefixes of the three original camera streams',
        'source_recorder_stopped_by_seal': False,
        'source': str(source),
        'archive': str(target),
        'cutoff_wall_s': cutoff,
        'created_wall_s': time.time(),
        'timeline': by_name['resume_run_halted'],
        'cameras': cameras,
    }
    (staging / 'timed_capture_summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    staging.rename(target)
    print(json.dumps(summary))


if __name__ == '__main__':
    seal(Path(sys.argv[1]))
