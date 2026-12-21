"""Ideal vs delayed joint response at 65's logged samples. No privileged simulator data."""

from datasets import *


def read_trace():
    with zipfile.ZipFile(T / "65_标高_复算.zip") as z:
        ev = list(map(json.loads, z.read("originals/steps.jsonl").splitlines()))
    out = {}
    for e in ev:
        if e["event"] == "begin":
            key = e["id"]
            out[key] = dict(samples=[], start=e["mono"])
        if e["event"] == "sample":
            out[key]["samples"].append(
                {k: e[k] for k in ["mono", "index", "target", "actual"]}
            )
        if e["event"] == "end":
            out[key].update(outcome=e["outcome"], end=e["mono"])
    return out


def compare(a, lag, arm):
    r = a["samples"]
    t = np.array([x["mono"] for x in r])
    t -= t[0]
    to_q = lambda k: np.array([x[k] for x in r])[:, arm * 6 : arm * 6 + 6]
    ideal = to_q("target")
    obs = to_q("actual")
    fitted = np.stack([np.interp(t - lag, t, ideal[:, i]) for i in range(6)], axis=1)
    error = lambda q: np.linalg.norm(
        np.stack(
            [(fk(arm, q[i])[0] - fk(arm, obs[i])[0]) * 1000 for i in range(len(t))]
        ),
        axis=1,
    )
    return dict(
        t_s=t,
        ideal_q=ideal,
        observed_q=obs,
        fit_q=fitted,
        ideal_error_mm=error(ideal),
        fitted_error_mm=error(fitted),
    )


def run():
    traces = read_trace()
    layout = load(T / "65_标高_核验.json")["steps"]
    groups = {k: traces[layout[k]["arm_motion_cmd"]] for k in ["h2", "h3", "returned"]}
    assert all(r["outcome"] == "settled" for r in groups.values())
    result = dict(
        model="empirical time shift on sparse logs, not hardware latency or simulated contact",
        training=["returned"],
        test=["h2", "h3"],
        arms={},
    )
    for i, s in enumerate(["left", "right"]):

        def score(lag):
            r = compare(groups["returned"], lag, i)
            return np.mean((r["fit_q"] - r["observed_q"]) ** 2)

        lag = float(min(np.arange(0, 0.401, 0.005), key=score))
        views = {k: compare(a, lag, i) for k, a in groups.items()}
        error = lambda label: float(
            np.sqrt(
                np.mean(
                    np.concatenate(
                        [views[k][label + "_error_mm"] for k in result["test"]]
                    )
                    ** 2
                )
            )
        )
        print(s, lag, error("ideal"), error("fitted"))
        result["arms"][s] = dict(
            lag_s=lag,
            ideal_tcp_rmse_mm=error("ideal"),
            fitted_tcp_rmse_mm=error("fitted"),
            traces=views,
        )
    save(ROOT / "twin_results.json", result)


if __name__ == "__main__":
    run()
