"""One-call SDK observation handoff or local replay. No motion or mode switch."""
import argparse
import base64
from hashlib import sha256
import json
from pathlib import Path
import time
from urllib.request import Request, build_opener, ProxyHandler

from tower_cycle import startup, ROOT, SERIAL

VIEWS = ("head", "depth", "left", "right")


def existing_session(port):
    url = f"http://127.0.0.1:{port}"
    http = build_opener(ProxyHandler({}))

    def call(path, data=None):
        request = Request(url + path, data=data, headers={"Content-Type": "application/json"})
        with http.open(request, timeout=6) as response:
            return json.load(response)

    status = call("/status")
    if (status.get("service") != "sdk65-lean" or status.get("serial") != SERIAL
            or status.get("busy") or status.get("closed")):
        raise RuntimeError("check current owner and receipt")
    obs = call("/observe", b'{"include_images":true}')
    if not obs.get("ok") or obs["errors"]:
        raise RuntimeError(obs.get("error") or obs["errors"])
    frames = {k: base64.b64decode(obs["frames"][k].pop("base64"), validate=True) for k in VIEWS}
    return status, obs, frames


def replay(folder=None):
    if folder is not None:
        context = json.loads((folder / "CURRENT_STATE.json").read_bytes())
        obs = json.loads((folder / "observation.json").read_bytes())
        status = dict(session=context["session"], serial=context["serial"])
        frames = {}
        for key in VIEWS:
            path = folder / (key + (".bin" if key == "depth" else ".jpg"))
            frames[key] = path.read_bytes()
            if sha256(frames[key]).hexdigest() != context["frames"][key]:
                raise ValueError("snapshot checksum mismatch")
            obs["frames"][key]["source"] = "archive"
        if context["state"] != obs["state"]:
            raise ValueError("snapshot state mismatch")
        return status, obs, frames
    prefix = "65_1216长板_复位后_"
    records = [json.loads(line) for line in (ROOT / (prefix+"reset.jsonl")).read_bytes().splitlines()]
    row = next(r for r in records if r["event"] == "reset_complete")
    state = dict(q=row["q_left"] + row["q_right"], grips=row["jaws"], lift_m=row["lift_m"],
                 head_pitch_rad=row["head_pitch"], head_yaw_rad=row["head_yaw"])
    frames = {k: (ROOT / (prefix+"after_reset_"+k+(".bin" if k == "depth" else ".jpg"))).read_bytes()
              for k in VIEWS}
    session = "replay-reset65-1216-direct1"
    status = dict(session=session, serial=records[-1]["summary"]["serial"])
    obs = dict(session=session, state=state,
               frames={k: dict(source="archive", sha256=sha256(v).hexdigest()) for k,v in frames.items()})
    return status, obs, frames


def main():
    parser = argparse.ArgumentParser()
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--observe", action="store_true", help="Read existing SDK service on loopback")
    source.add_argument("--replay", type=Path, help="Read a saved scene directory")
    parser.add_argument("--port", type=int, default=8770)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    started = time.perf_counter()
    try:
        data = existing_session(args.port) if args.observe else replay(args.replay)
        status, observation, frames = data
        context = startup(status, observation, frames, archive=not args.observe)
        context["elapsed_ms"] = round((time.perf_counter() - started)*1000, 1)
        if args.out:
            args.out.mkdir(exist_ok=False, parents=True)
            for view, raw in frames.items():
                (args.out / (view + (".bin" if view == "depth" else ".jpg"))).write_bytes(raw)
            (args.out / "observation.json").write_text(json.dumps(observation, indent=2), encoding="utf8")
            (args.out / "CURRENT_STATE.json").write_text(json.dumps(context, indent=2), encoding="utf8")
    except Exception as exc:
        if args.observe:
            from tower_handoff import emit
            emit(dict(binding=dict(phase="startup"), category="startup", reason=exc,
                      origin="observation", source="sdk"))
        raise
    print(json.dumps(dict(source=context["source"], scene=context["scene_id"],
                          session=context["session"], serial=context["serial"],
                          skill_version=context["skill_version"],
                          directory=str(args.out.resolve()) if args.out else None,
                          candidates=[p["kind"] for p in context["candidates"]],
                          next=context["handoff"], elapsed_ms=context["elapsed_ms"])))


if __name__ == "__main__":
    main()
