"""Air-gapped research interfaces. No controller API, live compensation or SDK writes."""

from datasets import *
from motion import SN65, SN85
import tempfile, os


def identify_motion_error(requested, observed):
    r, d = np.asarray(requested, float), np.asarray(observed, float)
    if (
        r.shape != (3,)
        or d.shape != (3,)
        or not np.isfinite([r, d]).all()
        or np.linalg.norm(r) < 1e-9
    ):
        raise ValueError("invalid observation")
    e = r / np.linalg.norm(r)
    return dict(
        follow_ratio=d @ e / np.linalg.norm(r),
        residual_mm=d - r,
        cross_axis_mm=d - e * (d @ e),
    )


def estimate_payload(evidence):
    if not evidence.get("known_payload") or not evidence.get("verified_mass_source"):
        return dict(
            mass_kg=None,
            compensation=None,
            reason="no verified mass or paired structural response",
        )
    mass = evidence.get("mass_kg")
    if mass is None or not np.isfinite(mass) or mass < 0:
        raise ValueError("mass")
    return dict(
        mass_kg=float(mass),
        compensation=None,
        reason="payload trial authorization and measured stiffness needed",
    )


def detect_drift(residuals, baseline, scale, limit=5):
    """Two-sided normalized CUSUM, pilot thresholds to be calibrated on separate sessions."""
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError("positive scale required")
    up = down = 0.0
    for i, x in enumerate(residuals):
        if not np.isfinite(x):
            return dict(status="quarantine", index=i)
        z = (x - baseline) / scale
        up = max(0.0, up + z - 0.5)
        down = max(0.0, down - z - 0.5)
        if max(up, down) > limit:
            return dict(status="investigate", index=i)
    return dict(status="monitor", index=None)


def quick_calibration_check(profile, measured):
    """All invalid cases return a diagnostic; no code path grants motion."""
    keys = ["robot_serial", "calibration_digest", "configuration", "load_state"]
    if any(profile.get(k) is None or profile[k] != measured.get(k) for k in keys):
        return "different_configuration"
    if any(
        measured.get(k) is not True
        for k in ("synchronized", "static", "visible", "health", "reference_verified")
    ):
        return "missing_evidence"
    if profile.get("validated") is not True:
        return "validation_required"
    limit = profile.get("max_error_mm")
    err = measured.get("heldout_error_mm")
    if (
        limit is None
        or err is None
        or not np.isfinite([err, limit]).all()
        or min(limit, err) < 0
    ):
        return "missing_evidence"
    return "reuse_domain_only" if err <= limit else "investigate_drift"


class Candidate:
    """RLS with bounded innovation. The stable profile never mutates."""

    def __init__(self, serial):
        if serial not in (SN65, SN85):
            raise ValueError("unknown device")
        self.serial = serial
        self.W = np.eye(3)
        self.P = np.eye(3) * 0.02
        self.accepted = set()

    def predict(self, x):
        return np.array(x) @ self.W

    def _fit(self, x, y):
        gain = self.P @ x / (1 + x @ self.P @ x)
        eps = y - self.predict(x)
        scale = min(1.0, 1.5 / max(np.linalg.norm(eps), 1e-10))
        self.W += np.outer(gain, eps * scale)
        self.P = self.P - np.outer(gain, x @ self.P)
        self.P = 0.5 * (self.P + self.P.T)

    def update_calibration_candidate(self, row):
        if row.get("robot_serial") != self.serial:
            return "wrong_device"
        key = row.get("sample_id")
        if not key or key in self.accepted:
            return "duplicate_or_missing_id"
        if (
            row.get("split") != "train"
            or row.get("load_state") != "empty"
            or any(
                row.get(k) is not True
                for k in [
                    "stationary_reference",
                    "no_contact",
                    "healthy",
                    "synchronized",
                    "unobstructed",
                ]
            )
        ):
            return "quarantine"
        if (
            row.get("status") != "success"
            or row.get("independent_reference_delta_mm") is None
        ):
            return "missing_reference"
        x = np.asarray(row["requested_delta_mm"], float)
        y = np.asarray(row["independent_reference_delta_mm"], float)
        if (
            x.shape != (3,)
            or y.shape != (3,)
            or not np.isfinite([x, y]).all()
            or not 1 <= np.linalg.norm(x) <= 20
        ):
            return "outside_domain"
        e = identify_motion_error(x, y)
        if (
            not 0.65 <= e["follow_ratio"] <= 1.35
            or np.linalg.norm(e["cross_axis_mm"]) > 3
        ):
            return "response_anomaly"
        self._fit(x, y)
        self.accepted.add(key)
        return "candidate_only"


def validate_calibration(training, testing, serial, candidate_error, baseline_error):
    if not training or not testing or training & testing:
        return "invalid_split"
    a = np.asarray(candidate_error)
    b = np.asarray(baseline_error)
    if (
        serial not in (SN65, SN85)
        or a.shape != b.shape
        or a.ndim != 1
        or len(a) == 0
        or not np.isfinite([a, b]).all()
    ):
        return "missing_validation"
    if np.percentile(a, 95) >= np.percentile(b, 95) or np.median(a) >= np.median(b):
        return "reject"
    return "needs_independent_acceptance"


class OfflineRegistry:
    """Local append-only snapshots. Only verified, existing stable files can be restored."""

    def __init__(self, folder, serial):
        if serial not in (SN65, SN85):
            raise ValueError("device")
        self.folder = Path(folder)
        self.serial = serial

    def snapshot(self, model):
        if model["robot_serial"] != self.serial:
            raise ValueError("wrong serial")
        data = json.dumps(model, sort_keys=True, allow_nan=False).encode()
        h = hashlib.sha256(data).hexdigest()
        path = self.folder / (h + ".json")
        if not path.exists():
            with path.open("xb") as f:
                f.write(data)
        if digest(path) != h:
            raise ValueError("snapshot corrupt")
        return h

    def rollback_calibration(self, h):
        if len(h) != 64 or any(c not in "0123456789abcdef" for c in h):
            raise ValueError("invalid version")
        p = self.folder / (h + ".json")
        if digest(p) != h:
            raise ValueError("changed snapshot")
        r = load(p)
        if (
            r["robot_serial"] != self.serial
            or r["state"] != "stable"
            or r.get("verified") is not True
        ):
            raise ValueError("not a verified baseline")
        target = self.folder / (self.serial + ".offline")
        with tempfile.NamedTemporaryFile(dir=self.folder, delete=False) as tmp:
            tmp.write(h.encode())
            tmp.flush()
            os.fsync(tmp.fileno())
        os.replace(tmp.name, target)
        return r


def compensate_motion(request, profile):
    # No independently qualified absolute or payload-aware domain yet.
    return dict(
        status="blocked",
        reason="no qualified independent validation",
        correction_mm=None,
        requested=request,
        profile=profile["robot_serial"],
        motion_authorized=False,
    )


def forward_test(rows, sn, side):
    """Shadow-only proxy comparison. No controller correction or geometry update."""
    data = [
        r
        for r in rows
        if r["robot_serial"] == sn
        and r["arm"] == side
        and 1 <= r["requested_norm_mm"] <= 20
    ]
    pred = []
    groups = sorted({r["session"] for r in data})
    for group in groups:
        train = [
            r
            for r in data
            if r["session"] != group
            and r["receipt"] in ("settled", "end")
            and 0.65 <= r["follow_ratio"] <= 1.35
            and r["cross_norm_mm"] < 3
        ]
        if len(train) < 3:
            continue
        fit = Candidate(sn)
        X = []
        for r in train:
            x = np.array(r["requested_delta_mm"])
            y = np.array(r["encoder_estimated_delta_mm"])
            fit._fit(x, y)
            X.append(x)
        for row in data:
            if row["session"] != group:
                continue
            x = row["requested_delta_mm"]
            y = row["encoder_estimated_delta_mm"]
            pred.append(
                dict(
                    session=group,
                    step=row["step"],
                    rank=int(np.linalg.matrix_rank(X, tol=0.5)),
                    train_sessions=sorted(set(r["session"] for r in train)),
                    original_mm=row["error_norm_mm"],
                    prediction_mm=np.linalg.norm(fit.predict(x) - y),
                )
            )
    return dict(
        rows=pred,
        original=metrics([r["original_mm"] for r in pred]),
        predicted=metrics([r["prediction_mm"] for r in pred]),
        deployable=False,
    )


def simulate():
    rng = np.random.default_rng(65)
    m = Candidate(SN65)
    stats = {}
    truth = np.eye(3)
    truth[0, 2] = -0.15
    truth[1, 1] = 0.93
    for i in range(90):
        x = rng.normal(size=3)
        x = x / np.linalg.norm(x) * 8
        v = dict(
            robot_serial=SN65,
            sample_id=str(i),
            split="train",
            load_state="empty",
            status="success",
            healthy=True,
            synchronized=True,
            unobstructed=True,
            no_contact=True,
            stationary_reference=True,
            requested_delta_mm=x,
            independent_reference_delta_mm=x @ truth + rng.normal(0, 0.15, 3),
        )
        if i % 9 == 0:
            v["no_contact"] = False
        if i % 11 == 0:
            v["load_state"] = "loaded"
        code = m.update_calibration_candidate(v)
        stats[code] = stats.get(code, 0) + 1
    x = rng.normal(0, 4, (60, 3))
    y = x @ truth
    return dict(
        only_synthetic=True,
        updates=stats,
        raw=metrics(np.linalg.norm(x - y, axis=1)),
        candidate=metrics(np.linalg.norm(m.predict(x) - y, axis=1)),
        drift_change_index=40,
        drift=detect_drift(
            np.r_[rng.normal(0, 0.2, 40), rng.normal(1, 0.2, 20)], 0, 0.2
        ),
    )


def run():
    rows = load(ROOT / "motion_records.json")
    out = dict(shadow={}, synthetic=simulate())
    for sn, side in [(SN65, "left"), (SN65, "right"), (SN85, "left")]:
        x = forward_test(rows, sn, side)
        out["shadow"][sn[-2:] + side] = x
        print(
            sn,
            side,
            len(x["rows"]),
            [(k, round(x[k]["p95"], 3)) for k in ["original", "predicted"] if x[k]],
        )
    print("synthetic", out["synthetic"])
    a = load(ROOT / "active_results.json")["cross_scene"]
    xx = np.hstack([a[v]["chess_global"] for v in ("view1", "view2")])
    b = np.hstack([a[v]["factory"] for v in ("view1", "view2")])
    out["old_extrinsics_candidate"] = validate_calibration(
        {"older_checkerboard"}, {"current_white_table"}, SN65, xx, b
    )
    save(ROOT / "maintenance_results.json", out)


if __name__ == "__main__":
    run()
