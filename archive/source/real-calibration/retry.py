from markerless_eval import *


def run():
    original = load(ROOT / "heldout_results.json")["records"]
    out = []
    with zipfile.ZipFile(T / "65_定位_复现.zip") as z:

        def images(r):
            return {
                k: z.read("media/" + v.replace(chr(92), "/"))
                for k, v in r["files"].items()
            }

        refs = [initial_scene(None, images(r)) for r in json.loads(z.read("refs.json"))]
        lookup = {r["id"]: r for r in json.loads(z.read("eval.json"))}
        for item in original:
            if item["group"] >= 5 or item["status"] == "retained":
                continue
            r = lookup[item["id"]]
            side = item["side"]
            v = score(
                rgb(images(r)[side]),
                wrist(positions(r["state"]), side),
                refs[item["group"]],
                side,
                True,
                True,
            )
            out.append(dict(id=r["id"], side=side, group=item["group"], **v))
    print(Counter(r["status"] for r in out))
    print(
        [(i, report([v for v in out if v["group"] == i])["counts"]) for i in range(5)]
    )
    print(report(out))
    save(
        ROOT / "retry_results.json",
        dict(rows=out, summary=report(out), development_retry=True),
    )


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        run()
