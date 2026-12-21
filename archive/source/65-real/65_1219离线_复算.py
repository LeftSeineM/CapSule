"""Read archived evidence only. Run from the project workspace or this directory."""

from pathlib import Path
import sys, os, io, tarfile, json, contextlib, unittest
from collections import Counter
import numpy as np

D = Path(__file__).resolve().parent
W = D.parents[1]
os.chdir(W)
sys.path[:0] = [
    str(D),
    str(W / ".tmp/cap_cv"),
    str(W / ".tmp"),
    str(W / ".tmp/sdk-tower"),
]
from robot import fk, plan
from client import paired_trajectory
from tower_clearance import mesh, arm_models, screen
from replay_grasp import replay
import align_multiview_replay as fusion
from align import AlignWorker


OUT = D / "65_1219离线_"


def write(suffix, x):
    Path(str(OUT) + suffix).write_text(
        json.dumps(
            x, ensure_ascii=False, indent=2, default=lambda v: np.asarray(v).tolist()
        ),
        encoding="utf8",
    )


def points(q):
    return np.array([fk(i, x[:6])[0] for i, x in enumerate(q)])


def simrun(job):
    with tarfile.open(D / (job + ".tar")) as z:

        def rows(name):
            return [json.loads(l) for l in z.extractfile(job + "/" + name + ".jsonl")]

        e = rows("events")
        k = next(
            i
            for i, row in enumerate(e)
            if row.get("kind") == "long" and row["event"] == "plan"
        )
        info = e[k]
        obj = info["source"]
        base = obj["base"]
        actions = {v["event"]: v for v in e[k : k + 14]}
        index = actions["approach"]["step"] - 1

        def snapshot(phase):
            name = f"{job}/obs_{index}_{phase}.npz"
            with np.load(
                io.BytesIO(z.extractfile(name).read()), allow_pickle=False
            ) as data:
                return data["q"]

        q = snapshot("contact")
        lift = snapshot("lift")
        p = points(q)
        r = points(lift)
        frames = [
            x
            for x in rows("readings")
            if actions["close"]["stamp"] <= x[0] <= actions["place"]["stamp"]
        ]
        track = np.array([points(np.array(x[3])) for x in frames])
        dist = np.linalg.norm(track[:, 0] - track[:, 1], axis=1) * 1000
        err = np.abs(track[:, 0, 2] - track[:, 1, 2]) * 1000
        summary = json.loads((D / (job + ".json")).read_bytes())
        # Recover destination yaw from the observed two supports before the board.
        posts = [
            x["matches"][0]["xy"]
            for x in e[:k]
            if x["event"] == "visual_check" and x["matches"][0]["kind"] == "post"
        ]
        vec = np.subtract(posts[-1], posts[-2])
        yaw = np.arctan2(vec[1], vec[0]) % np.pi
        routes = plan(obj, info["goal"], yaw)
        pred = np.stack([routes[i]["qs"] for i in range(2)], axis=1)
        u = np.linspace(0, 1, 41)
        paired = paired_trajectory(pred[2], pred[3], [0.425, 0.425], u)
        pairpts = np.array([points(t[:12].reshape(2, 6)) for t in paired])
        jointpts = np.array([points(t) for t in np.linspace(pred[2], pred[3], 41)])
        change = lambda pt: float(
            np.ptp(np.linalg.norm(pt[:, 0] - pt[:, 1], axis=1)) * 1000
        )
        return dict(
            job=job,
            status=summary["status"],
            wall_s=summary["wall"],
            source=obj,
            goal=info["goal"],
            contact_height_mm=1000 * (p[:, 2] - base),
            span_mm=np.linalg.norm(p[0] - p[1]) * 1000,
            lift_mm=1000 * (r - p)[:, 2],
            closed=actions["close"]["grip"],
            lift_grip=actions["lift"]["grip"],
            n=len(dist),
            span_range_mm=np.ptp(dist),
            max_height_difference_mm=max(err),
            approach_error_rad=actions["approach"]["error"],
            sim_plan_max_abs_q_error_rad=np.max(abs(pred[2] - q)),
            paired_variation_mm=change(pairpts),
            joint_variation_mm=change(jointpts),
            contact_q=q,
            contact_tip_min_relative_to_top_mm=[
                (
                    mesh(arms[i], x, actions["approach"]["grip"][i])[:, 2].min()
                    - obj["top"]
                )
                * 1000
                for i, x in enumerate(q)
            ],
        )


def realrun():
    folder = W / ".tmp/tower_v2/scene"

    def read(id, file):
        return json.loads((folder / ("tempo-" + id) / file).read_bytes())

    scene = read("94c874eb", "board_plan.json")
    obs = read("93851600", "observe.json")["state"]
    q = np.array(obs["q"]).reshape(2, 6)
    g = obs["grips"]
    centers = read("93851600", "local_pair.json")["second"]
    b = scene["scene"]["long"]
    f = b["support_z"]
    axis = np.array(b["axis"])
    normal = np.array([axis[1], -axis[0]])
    measured = points(q)
    poses = {}
    for i, side in enumerate(("left", "right")):
        x = measured[i]
        shift = np.array(centers[side]["shift"]) / 1000
        tip = mesh(arms[i], q[i], g[i])[:, 2].min()
        poses[side] = dict(
            tcp_mm=(x[2] - f) * 1000,
            tip_over_top_mm=(tip - f - 0.020) * 1000,
            head_offset_mm=(x[:2] - b["center"]) @ normal * 1000,
            wrist_offset_mm=-shift[:2] @ normal * 1000,
            local=centers[side],
        )
    routes = plan(
        dict(kind="long", xy=b["center"], axis=b["axis"], base=f),
        [
            *np.mean(
                [scene["scene"][k]["center"] for k in ["left_base", "right_base"]],
                axis=0,
            ),
            f + 0.038,
        ],
        None,
    )
    path = np.stack([routes[i]["qs"] for i in range(2)], axis=1)
    checks = {}
    for name, pts, op, ex in [
        ("approach", path[:3], 0.68, set()),
        ("lift", path[2:5], 0.486, {"long"}),
        ("carry", path[4:13], 0.486, {"long"}),
    ]:
        checks[name] = screen(
            arms,
            pts,
            np.full((len(pts), 2), op),
            dict(floor=f, objects=scene["scene"]),
            ex,
        )
    return dict(
        scene=scene["scene"],
        q=q,
        grips=g,
        poses=poses,
        sim_plan_on_new_scene=checks,
        sim_contact=path[2],
    )


if __name__ == "__main__":
    arms = arm_models()
    sims = [simrun(str(job)) for job in (288437, 288438, 288475, 288476, 288544)]
    for r in sims:
        print(
            r["job"],
            r["contact_height_mm"],
            r["lift_mm"],
            r["span_range_mm"],
            r["max_height_difference_mm"],
            r["sim_plan_max_abs_q_error_rad"],
        )
    write("仿真回读.json", sims)
    real = realrun()
    write("新布局.json", real)
    print(real["poses"], real["sim_plan_on_new_scene"])
    rows = list(replay())
    worker = AlignWorker()
    try:
        decisions = []
        for case in fusion.CASES:
            obs = fusion.load_case(case)
            before, after = [
                fusion.evaluate(obs, worker, use)[0] for use in [False, True]
            ]
            decisions.append([obs[0], obs[1], before["action"], after["action"]])
    finally:
        worker.close()
    write("录像与腕图回放.json", dict(edge_rows=rows, decisions=decisions))
    print(len(rows), Counter((x[1], x[3]) for x in decisions))
    with Path(str(OUT) + "测试.txt").open(
        "w", encoding="utf8"
    ) as stream, contextlib.redirect_stdout(stream), contextlib.redirect_stderr(stream):
        tests = unittest.defaultTestLoader.loadTestsFromNames(
            [
                "test_align",
                "test_align_multiview",
                "test_align_contact",
                "test_tower_cycle",
            ]
        )
        result = unittest.TextTestRunner(stream=stream, verbosity=2).run(tests)
    print(result)
