"""Read-only probe of robot 65 over the wired SSH channel. No SDK connection, no motion.

Checks host identity, SDK occupancy (50051 / 8770 / owner lock), vendor containers,
leftover python processes, deployed sdk65_lean.py hashes vs tower/vendor, remote python, disk.
"""
import hashlib
import json
import socket
import sys
from pathlib import Path

W = Path(r'CONFIGURE_LOCAL_PATH')
sys.path.insert(0, str(W / '.tmp' / 'prove65-new0821' / 'ds'))
import run_init65 as ch  # noqa: E402  (existing wired-channel helper)

VENDOR = Path(__file__).resolve().parents[1] / 'vendor'
EXPECT_HOST = 'CONFIGURE_DEVICE_HOST'
EXPECT_BOOT = '2d6fa0ed-c875-4868-b7d3-291581ccfdcd'
LOCAL_LEAN = hashlib.sha256((VENDOR / 'sdk65_lean.py').read_bytes()).hexdigest()


def wired_source(target='CONFIGURE_DEVICE_HOST'):
    """Local address the OS routes to the robot (the wired NIC address can change between sessions)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((target, 22))
        return s.getsockname()[0]
    finally:
        s.close()


def run(ssh, cmd, timeout=20):
    _, o, e = ssh.exec_command(cmd, timeout=timeout)
    out = o.read().decode(errors='replace').strip()
    err = e.read().decode(errors='replace').strip()
    return dict(rc=o.channel.recv_exit_status(), out=out[-3000:], err=err[-800:])


def main():
    py = getattr(ch, 'REMOTE_PYTHON', 'python3')
    src = wired_source(getattr(ch, 'TARGET_HOST', 'CONFIGURE_DEVICE_HOST'))
    old = getattr(ch, 'SOURCE_ADDRESS', None)
    ch.SOURCE_ADDRESS = (src, 0)
    print(f'wired source {src} (helper default was {old})', file=sys.stderr, flush=True)
    checks = [
        ('hostname', 'hostname'),
        ('boot_id', 'cat /proc/sys/kernel/random/boot_id'),
        ('sdk_peers', "ss -Htn state established '( sport = :50051 or dport = :50051 )'"),
        ('listen_50051', "ss -Hltn 'sport = :50051'"),
        ('port_8770', "ss -Hltn 'sport = :8770'"),
        ('owner_lock', 'ls -la ~/cap_runs/.sdk65/ 2>&1; (command -v lsof >/dev/null && lsof ~/cap_runs/.sdk65/owner.lock 2>/dev/null) || echo no-holder-seen'),
        ('containers', "docker ps --format '{{.Names}} | {{.Status}}' 2>&1 | head -30"),
        ('py_procs', "pgrep -af python | grep -v pgrep | head -30"),
        ('lean_deployed', 'find ~ -maxdepth 5 -name sdk65_lean.py -newermt 2026-12-10 -exec sha256sum {} \\; 2>/dev/null | head -20'),
        ('remote_python', py + ' -c "import sys,x2robot;print(sys.version.split()[0], x2robot.__file__)"'),
        ('disk', 'df -h ~ | tail -1'),
        ('uptime', 'uptime'),
    ]
    ssh = ch.connect_robot()
    rep = {'remote_python': py, 'remote_base': getattr(ch, 'REMOTE_BASE', None), 'local_lean_sha256': LOCAL_LEAN}
    try:
        for name, cmd in checks:
            try:
                rep[name] = run(ssh, cmd)
            except Exception as exc:
                rep[name] = dict(rc=-1, out='', err=repr(exc))
    finally:
        ssh.close()
    lean = [l.split() for l in rep['lean_deployed']['out'].splitlines() if l.strip()]
    verdict = {
        'host_ok': rep['hostname']['out'] == EXPECT_HOST,
        'boot_unchanged': rep['boot_id']['out'] == EXPECT_BOOT,
        'sdk_free': rep['sdk_peers']['out'] == '' and rep['port_8770']['out'] == '',
        'sdk_server_listening': bool(rep['listen_50051']['out']),
        'deployed_lean_matching_vendor': [p for h, p in lean if h == LOCAL_LEAN],
        'deployed_lean_other': [p for h, p in lean if h != LOCAL_LEAN],
    }
    rep['verdict'] = verdict
    print(json.dumps(rep, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
