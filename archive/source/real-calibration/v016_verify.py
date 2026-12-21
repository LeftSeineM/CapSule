"""Integrity and held-out trial checks. Does not contact a robot."""

from datasets import *
from v015_surface import S


def check(ok, reason):
    if not ok:
        raise ValueError(reason)


def verify():
    checks = []
    for ver in ("v015", "v016"):
        folder = S / (ver + "_live")
        owner = load(S / (ver + "_owner.json"))
        check(owner["serial"] == "CONFIGURE_DEVICE_SERIAL", "wrong serial")
        r = load(ROOT / (ver + "_measured.json"))
        data = load(ROOT / (ver + "_sources.json"))
        for k, v in data.items():
            f = (folder / "originals" / k).resolve()
            check(
                f.is_relative_to((folder / "originals").resolve())
                and digest(f) == v["sha256"],
                k,
            )
        log = list(map(json.loads, (folder / "steps.jsonl").read_bytes().splitlines()))
        ids = [v["id"] for v in log if v["event"] == "begin"]
        check(
            len(ids) == len(set(ids))
            and ids
            == [v["id"] for v in log if v["event"] == "end"]
            == [a["id"] for a in r["actions"]],
            "unpaired",
        )
        check(log[-1]["event"] == "service_finish", "end")
        for v in r["actions"]:
            plan = load(folder / (v["tag"] + "_proof.json"))
            check(all(not a["conflicts"] for a in plan["proofs"]), "path")
            check(v["measured_frames"] >= 3 and v["skew_ms"] <= 150, "readback")
        fn = folder / ("finalverify" if ver == "v015" else "HRE0") / "records.json"
        end = load(fn)["records"]
        check(
            len(end) >= 5
            and all(
                max(abs(np.array(v["state"]["q"]))) < 0.06
                and max(abs(np.array(v["state"]["grips"]))) < 0.008
                and abs(v["state"]["lift_m"] - 0.5) < 0.004
                for v in end
            ),
            "home",
        )
        for p in r["pairs"]:
            check(
                np.allclose(p["base"]["goal"], p["changed"]["goal"], atol=1e-6),
                "different goal",
            )
            if ver == "v016":
                cfg = load(ROOT / "v016_follow.json")["candidates"][p["pair"][0]]
                for i, key in enumerate(("base", "changed")):
                    a = p[key]
                    pr = load(folder / (a["tag"] + "_proof.json"))
                    check(
                        np.allclose(pr["test_target"], cfg["targets"][p["pair"][1]]),
                        "test point",
                    )
                    check(
                        np.allclose(
                            pr["goal"][a["side"]],
                            np.array(pr["test_target"])
                            + i * np.array(cfg["correction"]),
                        ),
                        "policy",
                    )
                    check(pr["request"]["command"]["speed"] == 0.08, "speed")
                    check(
                        np.max(abs(np.array(pr["request"]["expected"]["q"]))) < 0.06,
                        "start",
                    )
                check(
                    (p["base"]["video_s"] < p["changed"]["video_s"])
                    == (p["pair"][1] == "D"),
                    "order",
                )
        checks.append(
            dict(
                version=ver,
                verified_sources=len(data),
                verified_source_bytes=sum(x["bytes"] for x in data.values()),
                matched_requests=len(ids),
                native_end=outer_state(end[-1]["state"]),
                closed=True,
            )
        )
    check(
        digest(ROOT / "v016_follow.json")
        == "5d796735a4fbb27ded91a2d172242f8b21917af6d21801e24971970ef190b4ab",
        "follow model",
    )
    check(
        digest(ROOT / "v015_frozen.json")
        == "f65f074dcae02a665dc9bc1e19e61ac7ac89de93c51c4804874b6734cc956785",
        "initial freeze",
    )
    return checks


def outer_state(state):
    return {k: v for k, v in state.items() if k != "positions"}


if __name__ == "__main__":
    results = verify()
    save(ROOT / "v016_verify.json", results)
    print(
        [(v["version"], v["verified_sources"], v["matched_requests"]) for v in results]
    )
