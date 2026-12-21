"""65 workstation entry. No gripper, arm, mode, heartbeat, or lift commands.
From workspace root: python -B 成果展示/PROVE机器人自主标定/table65_client.py --capture
During a robot job call from_packets() on the current owner's fresh sensor snapshots.
"""

from pathlib import Path
import sys, shlex, base64, time, uuid, json, hashlib, argparse
import numpy as np
from table65 import SN, build, query, read

R = Path(__file__).resolve().parent
W = R.parents[1]
S = W / ".tmp/height65_dec19"
sys.path.insert(0, str(W / ".tmp/cap_cv"))
import cv2


def decode(buf):
    idx = buf.find(b"\x89PNG\r\n\x1a\n")
    if not 0 <= idx <= 64:
        raise ValueError("depth header")
    d = cv2.imdecode(np.frombuffer(buf[idx:], np.uint8), cv2.IMREAD_UNCHANGED)
    if d is None or d.shape != (400, 640) or d.dtype != np.uint16:
        raise ValueError("depth format")
    return d


def from_packets(serial, packets):
    """Each item contains q0, q1 as named readbacks and frames[name]=(sensor_time,bytes)."""
    if serial != SN:
        raise ValueError("wrong SN")
    valid = []
    metadata = []
    for i, p in enumerate(packets):
        if p["sn"] != serial:
            raise ValueError("device changed")
        f = p["frames"]
        if set(f) != {"head", "depth", "left", "right"}:
            raise ValueError("missing camera")
        stamps = np.asarray([v[0] for v in f.values()], float)
        if not np.isfinite(stamps).all():
            raise ValueError("stamps")
        before, j = p["q0"][1], p["q1"][1]
        if (
            before.keys() != j.keys()
            or not np.isfinite(list(j.values()) + list(before.values())).all()
        ):
            raise ValueError("feedback")
        if (
            abs(j["lift_joint"] - before["lift_joint"]) > 0.001
            or max(abs(j[k] - before[k]) for k in j) > 0.005
        ):
            raise ValueError("state change")
        dt = np.ptp(stamps)
        metadata.append(dict(index=i, skew_ms=dt * 1000, used=bool(dt <= 0.15)))
        if dt > 0.15:
            continue
        for name, shape in [
            ("head", (720, 1280)),
            ("left", (480, 640)),
            ("right", (480, 640)),
        ]:
            im = cv2.imdecode(np.frombuffer(f[name][1], np.uint8), 0)
            if im is None or im.shape != shape or im.std() < 3:
                raise ValueError("camera payload")
        valid.append((f["depth"][0], decode(f["depth"][1]), j))
    return build(serial, valid), metadata


def from_owner(status, observations, *, device_now_s):
    if (
        status["serial"] != SN
        or not status.get("ok")
        or status.get("busy")
        or status.get("closed")
        or status.get("fault")
        or not status.get("session")
    ):
        raise ValueError("owner")
    packets = []
    for obs, raw in observations:
        if (
            not obs.get("ok")
            or obs["session"] != status["session"]
            or obs.get("errors")
            or not obs["recording"]["healthy"]
        ):
            raise ValueError("session")
        if any(
            m["source"] != "sdk" or m["sha256"] != hashlib.sha256(raw[k]).hexdigest()
            for k, m in obs["frames"].items()
        ):
            raise ValueError("untrusted image")
        j = obs["state"]["positions"]
        packets.append(
            dict(
                sn=status["serial"],
                q0=[None, obs.get("state_before", {}).get("positions", j)],
                q1=[None, j],
                frames={k: [m["stamp_s"], raw[k]] for k, m in obs["frames"].items()},
            )
        )
    result, meta = from_packets(status["serial"], packets)
    age = float(device_now_s) - result["device_times"][-1]
    if not np.isfinite(age) or not -0.1 <= age <= 0.6:
        raise ValueError("stale data or device clock")
    return result, meta


READ_ONLY = """import grpc,time,json,socket,base64
from x2robot.sdk import SystemStub,StateStub,HeadCameraStub,LeftArmCameraStub,RightArmCameraStub
assert socket.gethostname()=='CONFIGURE_DEVICE_HOST'
with grpc.insecure_channel('127.0.0.1:50051',options=[('grpc.max_receive_message_length',16000000)]) as ch:
 state=StateStub(ch);system=SystemStub(ch)
 def joint():
  v=state.get_all_joint_states(timeout=1)
  return [time.time(),dict(zip(v.name,v.position,strict=True))]
 h=HeadCameraStub(ch);l=LeftArmCameraStub(ch);r=RightArmCameraStub(ch)
 for i in range(8):
  sn=system.get_static_info(timeout=2).device_sn
  if sn!='CONFIGURE_DEVICE_SERIAL':raise ValueError('wrong device')
  a=dict(sn=sn,q0=joint(),frames={})
  for k,fn in [('head',h.get_rgb_image),('depth',h.get_depth_image),('left',l.get_raw_image),('right',r.get_raw_image)]:
   v=fn(timeout=2);t=v.header.stamp;a['frames'][k]=[t.sec+t.nanosec*1e-9,base64.b64encode(v.data).decode()]
  a['q1']=joint()
  if any(abs(t[0]-a['q1'][0])>.65 for t in a['frames'].values()):raise ValueError('stale data')
  print(json.dumps(a),flush=True)
  time.sleep(.10)
"""


def capture():
    if Path.cwd().resolve() != W:
        raise ValueError("run from workspace root")
    sys.path.insert(0, str(S))
    from wired65_v004 import wired, run

    folder = S / ("desk65_" + uuid.uuid4().hex[:12])
    folder.mkdir()
    items = []
    with wired() as c:
        if run(
            c,
            "ss -Hltn 'sport = :8770'; ss -Htn state established '( sport = :50051 or dport = :50051 )'; lslocks -n -o PID,COMMAND,PATH|grep -E 'owner.lock|sdk65' || true",
        ):
            raise RuntimeError("existing session, use from_owner")
        i, o, e = c.exec_command(
            "cd ~/Projects/sdk_robot && .venv/bin/python -Bu -c "
            + shlex.quote(READ_ONLY),
            timeout=16,
        )
        i.channel.shutdown_write()
        for ix, line in enumerate(o):
            item = json.loads(line)
            files = {}
            for key, (stamp, encoded) in item["frames"].items():
                b = base64.b64decode(encoded, validate=True)
                item["frames"][key] = [stamp, b]
                fn = str(ix) + key + (".bin" if key == "depth" else ".jpg")
                (folder / fn).write_bytes(b)
                files[key] = [stamp, fn, hashlib.sha256(b).hexdigest()]
            (folder / (str(ix) + ".json")).write_text(
                json.dumps(dict(item, frames=files))
            )
            items.append(item)
        err = e.read()
        if o.channel.recv_exit_status() != 0:
            raise RuntimeError(err[-180:])
    m, meta = from_packets(SN, items)
    np.savez_compressed(folder / "map.npz", **m)
    (folder / "quality.json").write_text(json.dumps(meta))
    return m, folder


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--capture", action="store_true")
    opt = parser.parse_args()
    if opt.capture:
        m, p = capture()
        print(p, len(m["device_times"]), m["plane"], query(m, 540, 0, 20))
    else:
        parser.print_help()
