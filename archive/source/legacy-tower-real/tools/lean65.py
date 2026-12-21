"""Start / query / stop the resident sdk65_lean service on robot 65 over the wired SSH channel.

  lean65.py start    preflight (50051 free, 8770 free, x2robot==1.0.9) -> upload vendor files
                     (sha256 verified) -> nohup sdk65_lean.py -> wait LEAN_READY -> status
  lean65.py status   GET /status + POST /observe(views=[head]) -> print state (no images)
  lean65.py stop     POST /finish (seal recording) -> SIGTERM the service

No motion command is ever sent by this tool. Control mode is only switched by the service on
the first execute() call, which this tool never makes.
"""
import hashlib
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from probe65 import W, ch, wired_source  # noqa: E402

VENDOR = HERE.parent / 'vendor'
FILES = ('sdk65_lean.py', 'sdk65_runtime.py', 'sdk65_recording.py', 'paired_feedback_lean.py', 'calibration.json')
STAGE_ROOT = 'CONFIGURE_LOCAL_PATH'
STATE = W / '.tmp' / 'tower_v2' / 'lean65.json'
PY = getattr(ch, 'REMOTE_PYTHON', 'python3')


def connect():
    ch.SOURCE_ADDRESS = (wired_source(getattr(ch, 'TARGET_HOST', 'CONFIGURE_DEVICE_HOST')), 0)
    return ch.connect_robot()


def run(ssh, cmd, timeout=20):
    _, o, e = ssh.exec_command(cmd, timeout=timeout)
    out = o.read().decode(errors='replace').strip()
    err = e.read().decode(errors='replace').strip()
    return o.channel.recv_exit_status(), out, err


def http(ssh, method, path, body=None, timeout=15):
    data = '' if body is None else " -H 'Content-Type: application/json' -d '" + json.dumps(body) + "'"
    rc, out, err = run(ssh, f"curl -s --max-time {timeout} -X {method}{data} http://127.0.0.1:8770{path}", timeout + 5)
    if rc != 0 or not out:
        return {'ok': False, 'error': f'curl rc={rc} {err[-300:]}'}
    try:
        return json.loads(out)
    except ValueError:
        return {'ok': False, 'error': 'non-json reply', 'raw': out[-500:]}


def status(ssh):
    st = http(ssh, 'GET', '/status')
    print('STATUS', json.dumps(st, ensure_ascii=False, indent=1))
    ob = http(ssh, 'POST', '/observe', {'views': ['head'], 'include_images': False})
    frames = {k: {kk: vv for kk, vv in v.items() if kk != 'base64'} for k, v in (ob.get('frames') or {}).items()}
    print('OBSERVE', json.dumps({'ok': ob.get('ok'), 'error': ob.get('error'), 'state': ob.get('state'),
                                 'frames': frames, 'errors': ob.get('errors'),
                                 'elapsed_s': ob.get('elapsed_s')}, ensure_ascii=False, indent=1))
    return st, ob


def start():
    ssh = connect()
    try:
        _, peers, _ = run(ssh, "ss -Htn state established '( sport = :50051 or dport = :50051 )'")
        _, l8770, _ = run(ssh, "ss -Hltn 'sport = :8770'")
        _, ver, _ = run(ssh, PY + ' -c "from importlib.metadata import version;print(version(\'x2robot\'))"')
        print('preflight peers=%r port8770=%r x2robot=%r' % (peers, l8770, ver), flush=True)
        if peers or l8770 or ver.strip() != '1.0.9':
            sys.exit('PREFLIGHT FAILED, service not started')
        ts = time.strftime('%m%d-%H%M%S')
        stage = f'{STAGE_ROOT}/v2-lean-{ts}'
        files = {}
        with ssh.open_sftp() as s:
            s.mkdir(stage)
            for name in FILES:
                raw = (VENDOR / name).read_bytes()
                with s.open(stage + '/' + name, 'wb') as w:
                    w.write(raw)
                with s.open(stage + '/' + name, 'rb') as r:
                    if r.read() != raw:
                        sys.exit('UPLOAD MISMATCH ' + name)
                files[name] = hashlib.sha256(raw).hexdigest()
        print('uploaded', stage, {k: v[:12] for k, v in files.items()}, flush=True)
        take = f'v2-{ts}'
        # ';' not '&&': with '&&' the whole list is backgrounded in a subshell that keeps the SSH
        # channel open (hang) and $! is the subshell pid. Here only the service is backgrounded.
        rc, pid, err = run(ssh, f'cd {stage} || exit 1; nohup setsid {PY} -Bu sdk65_lean.py --take {take} '
                                f'> serve.log 2>&1 < /dev/null & echo $!')
        pid = pid.strip()
        print('launched pid', pid, flush=True)
        ready = ''
        for _ in range(60):
            time.sleep(0.5)
            _, ready, _ = run(ssh, f'grep -m1 LEAN_READY {stage}/serve.log || true')
            _, alive, _ = run(ssh, f'kill -0 {pid} 2>/dev/null && echo alive || echo dead')
            if ready or alive != 'alive':
                break
        _, log, _ = run(ssh, f'tail -n 40 {stage}/serve.log')
        print('--- serve.log ---\n' + log, flush=True)
        STATE.parent.mkdir(parents=True, exist_ok=True)
        STATE.write_text(json.dumps(dict(stage=stage, pid=pid, take=take, files=files, ready=ready,
                                         started=time.time()), ensure_ascii=False, indent=1), encoding='utf-8')
        if not ready:
            sys.exit('SERVICE NOT READY (see serve.log above); nothing was moved')
        status(ssh)
    finally:
        ssh.close()


def stop():
    info = json.loads(STATE.read_text(encoding='utf-8'))
    ssh = connect()
    try:
        print('FINISH', json.dumps(http(ssh, 'POST', '/finish', timeout=30), ensure_ascii=False)[:1500], flush=True)
        run(ssh, f"kill -TERM {info['pid']} 2>/dev/null; sleep 2; kill -0 {info['pid']} 2>/dev/null && echo alive || echo stopped")
        _, l8770, _ = run(ssh, "ss -Hltn 'sport = :8770'")
        print('port8770 after stop:', repr(l8770))
    finally:
        ssh.close()


def attach():
    """Recover state of an already-launched service (no new launch, no motion)."""
    ssh = connect()
    try:
        _, stage, _ = run(ssh, f'ls -1dt {STAGE_ROOT}/v2-lean-* 2>/dev/null | head -1')
        if not stage:
            sys.exit('no v2-lean stage found')
        _, pid, _ = run(ssh, "pgrep -f 'sdk65_lean.py --take v2-' | head -1")
        _, ready, _ = run(ssh, f'grep -m1 LEAN_READY {stage}/serve.log || true')
        _, l8770, _ = run(ssh, "ss -Hltnp 'sport = :8770' 2>/dev/null")
        _, peers, _ = run(ssh, "ss -Htn state established '( sport = :50051 or dport = :50051 )'")
        _, log, _ = run(ssh, f'tail -n 40 {stage}/serve.log')
        print(f'stage={stage}\npid={pid!r}\nready={ready!r}\nport8770={l8770!r}\nsdk_peers={peers!r}', flush=True)
        print('--- serve.log ---\n' + log, flush=True)
        files = {n: hashlib.sha256((VENDOR / n).read_bytes()).hexdigest() for n in FILES}
        take = 'v2-' + stage.rsplit('v2-lean-', 1)[-1]
        STATE.parent.mkdir(parents=True, exist_ok=True)
        STATE.write_text(json.dumps(dict(stage=stage, pid=pid, take=take, files=files, ready=ready,
                                         attached=time.time()), ensure_ascii=False, indent=1), encoding='utf-8')
        if pid and ready and l8770:
            status(ssh)
        else:
            print('SERVICE NOT RUNNING OR NOT READY; nothing was moved', flush=True)
    finally:
        ssh.close()


def snap():
    """Read-only: pull head RGB + depth (+ wrists) to .tmp/tower_v2/scene/<ts>/. No motion."""
    import base64
    out = W / '.tmp' / 'tower_v2' / 'scene' / time.strftime('%m%d-%H%M%S')
    out.mkdir(parents=True, exist_ok=True)
    ssh = connect()
    try:
        ob = http(ssh, 'POST', '/observe', {'views': ['head', 'depth', 'left', 'right'], 'include_images': True}, timeout=20)
    finally:
        ssh.close()
    if not ob.get('ok'):
        sys.exit('OBSERVE FAILED ' + str(ob.get('error')))
    meta = {}
    for k, v in (ob.get('frames') or {}).items():
        raw = base64.b64decode(v.pop('base64'))
        if hashlib.sha256(raw).hexdigest() != v.get('sha256'):
            sys.exit('SHA MISMATCH ' + k)
        ext = '.bin' if k == 'depth' else '.jpg'
        (out / (k + ext)).write_bytes(raw)
        meta[k] = v
    (out / 'observe.json').write_text(json.dumps(dict(state=ob.get('state'), frames=meta, errors=ob.get('errors')),
                                                 ensure_ascii=False, indent=1), encoding='utf-8')
    print('saved', out, sorted(p.name for p in out.iterdir()), 'errors', ob.get('errors'), flush=True)


if __name__ == '__main__':
    cmd = sys.argv[1] if len(sys.argv) > 1 else 'status'
    if cmd == 'start':
        start()
    elif cmd == 'stop':
        stop()
    elif cmd == 'attach':
        attach()
    elif cmd == 'snap':
        snap()
    else:
        s = connect()
        try:
            status(s)
        finally:
            s.close()
