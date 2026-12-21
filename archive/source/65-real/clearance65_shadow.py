"""Read-only EX001 clearance diagnostics. Never returns a motion permit.

Geometry in metres, rad, device seconds. Output distances in mm. Box rotations
have local axes as columns. Each estimate stays separate even when inconsistent.
"""

from dataclasses import dataclass
from itertools import combinations, product
import numpy as np

FRAME = "chassis_base_link"
SERIAL = "CONFIGURE_DEVICE_SERIAL"
SIGNS = np.array(list(product((-1.0, 1.0), repeat=3)))


@dataclass(frozen=True)
class Stamp:
    serial: str
    calibration: str
    frame: str
    time_s: float
    source: str
    bound_mm: float | None  # whole surface, including rotation/shape uncertainty


@dataclass(frozen=True)
class Box:
    name: str
    center: object
    axes: object
    dims: object
    stamp: Stamp

    @classmethod
    def upright(cls, name, obj, stamp):
        x, y = vector(obj["axis"][:2], (2,))
        n = np.hypot(x, y)
        if n < 1e-9:
            raise ValueError("zero object axis")
        rot = np.array([[x, -y, 0], [y, x, 0], [0, 0, n]]) / n
        center = [*obj["center"][:2], obj["support_z"] + obj["dims"][2] / 2]
        return cls(name, center, rot, obj["dims"], stamp)

    def geometry(self):
        center = vector(self.center, (3,))
        axes = vector(self.axes, (3, 3))
        half = vector(self.dims, (3,)) / 2
        if (
            not self.name
            or min(half) <= 0
            or np.linalg.det(axes) <= 0
            or not np.allclose(axes.T @ axes, np.eye(3), atol=1e-6, rtol=0)
        ):
            raise ValueError("invalid box geometry")
        return center, axes, half


@dataclass(frozen=True)
class Evidence:
    serial: str
    calibration: str  # common registration bundle, not the individual camera ID
    now_s: float
    max_age_s: float
    state: Stamp
    table: Stamp
    complete: bool
    holding: str  # empty, left, right, unknown
    start_q: object
    start_grips: object
    # Payload in the holding arm's flange frame. Its bound must include slip.
    payload: Box | None = None


def vector(x, shape):
    a = np.asarray(x, dtype=float)
    if a.shape != shape or not np.isfinite(a).all():
        raise ValueError(f"expected finite array {shape}")
    return a


def total(*terms):
    return None if None in terms else float(sum(terms))


def budget(gap, margin, bound, sweep):
    low = None if bound is None else float(gap - bound - sweep)
    return dict(
        bound_mm=bound,
        interval_mm=float(sweep),
        lower_mm=low,
        required_mm=margin,
        deficit_mm=None if low is None else max(0.0, margin - low),
    )


def separation_bound(points, half, initial):
    """Improve a projection bound with support planes of link minus box.

    Each iteration supplies a valid separating direction on its own. Early
    termination may underestimate clearance, never credits unproved distance.
    """
    delta = points - np.clip(points, -half, half)
    x = delta[np.argmin(np.sum(delta * delta, axis=1))]
    best = initial
    for _ in range(24):
        size = np.linalg.norm(x)
        if size < 1e-10 or size - best < 0.00001:
            break
        normal = x / size
        support = points[np.argmin(points @ normal)] - np.sign(normal) * half
        best = max(best, float(normal @ support))
        step = support - x
        denom = step @ step
        if denom < 1e-20:
            break
        x = x + step * np.clip(-(step @ x) / denom, 0.0, 1.0)
    return best


def inspect_box(cloud, offsets, names, geometry):
    """Nearest sampled vertex and a separate conservative per-link envelope.

    Project each WHOLE link onto box axes and enclose it in those axes.
    This also flags possible edge/face crossings with no vertex inside.
    A negative envelope gap alone does not establish penetration.
    """
    c, axes, half = geometry
    local = (cloud - c) @ axes
    d = np.abs(local) - half
    distances = np.sqrt(np.sum(np.maximum(d, 0) ** 2, axis=1)) + np.minimum(d.max(1), 0)
    k = int(distances.argmin())
    target = np.clip(local[k], -half, half)
    if distances[k] < 0:
        j = int(d[k].argmax())
        target[j] = half[j] if local[k, j] >= 0 else -half[j]
    lo = np.minimum.reduceat(local, offsets, axis=0)
    hi = np.maximum.reduceat(local, offsets, axis=0)
    separation = np.maximum(lo - half, -half - hi).max(1)
    for index in np.where(separation < min(0.060, distances[k]))[0]:
        end = offsets[index + 1] if index + 1 < len(names) else len(local)
        separation[index] = separation_bound(local[offsets[index] : end], half, separation[index])
    i = int(separation.argmin())
    return dict(
        vertex_mm=float(distances[k] * 1000),
        link=names[np.searchsorted(offsets, k, side="right") - 1],
        vertex_xyz_mm=(cloud[k] * 1000).tolist(),
        box_xyz_mm=((target @ axes.T + c) * 1000).tolist(),
        envelope_mm=float(separation[i] * 1000),
        envelope_link=names[i],
    )


def excursion(arm, dq, dg, payload_radius=0.0):
    """Upper bound on travel (mm) over linear interpolation of q and jaw angle.

    For each joint use the sum of downstream translation lengths and the
    farthest local mesh radius. Bound the jaw rotation by |delta opening|/2.
    """
    radius = lambda k: float(np.linalg.norm(arm.mesh[k], axis=1).max())
    jaws = [radius(k) for k in arm.links[-2:]]
    reach = max(
        payload_radius,
        radius(arm.flange),
        *(np.linalg.norm(arm.fixed[n][:3, 3]) + r for n, r in zip(arm.jaws, jaws)),
    )
    distance = max(r * np.linalg.norm(arm.axes[n]) for r, n in zip(jaws, arm.jaws)) * abs(dg) / 2
    for i in reversed(range(6)):
        reach = max(reach, radius(arm.links[i]))
        distance += reach * abs(dq[i]) * np.linalg.norm(arm.axes[arm.names[i]])
        reach += np.linalg.norm(arm.fixed[arm.names[i]][:3, 3])
    return float(distance * 1000)


def schedule(arms, path, widths, radii, step, cap):
    spans = []
    for dq, dg in zip(np.diff(path, axis=0), np.diff(widths, axis=0)):
        travel = np.array([excursion(a, dq[k], dg[k], radii[k]) for k, a in enumerate(arms)])
        n = max(1, int(np.ceil(travel.max() / step)))
        spans.append((n, travel / (2 * n)))
    if 1 + sum(n for n, _ in spans) > cap:
        raise ValueError("sample budget exceeded")
    prior = np.zeros(2)
    for i, (n, half) in enumerate(spans):
        for j in range(n):
            t = j / n
            yield i + t, path[i] * (1 - t) + path[i + 1] * t, widths[i] * (1 - t) + widths[
                i + 1
            ] * t, (np.maximum(half, prior) if j == 0 else half)
        prior = half
    yield float(len(path) - 1), path[-1], widths[-1], prior


def robot_cloud(arm, q, g, payload):
    flange, poses = arm.fk(q, g)
    parts = {k: v @ poses[k][:3, :3].T + poses[k][:3, 3] for k, v in arm.mesh.items()}
    if payload is not None:
        parts["payload"] = payload @ flange[:3, :3].T + flange[:3, 3]
    cloud = np.vstack(list(parts.values()))
    if not np.isfinite(cloud).all():
        raise ValueError("invalid robot mesh")
    offsets = np.cumsum([0] + [len(v) for v in parts.values()][:-1])
    return (
        cloud,
        offsets,
        list(parts),
        np.minimum.reduceat(cloud, offsets, axis=0),
        np.maximum.reduceat(cloud, offsets, axis=0),
    )


def audit(arms, path, openings, floor, boxes, evidence, *, step_mm=3.0, max_samples=1024):
    """Independent shadow check. Call with the SAME snapshots as the primary check.
    Never substitute for screen(), vendor protections or the live executor.
    """
    result = dict(mode="shadow", authorized_motion=False, findings=[], samples=[], comparisons=[])
    try:
        _evaluate(result, arms, path, openings, floor, list(boxes), evidence, step_mm, max_samples)
    except (ValueError, KeyError, IndexError, TypeError, AttributeError, ArithmeticError) as e:
        result["findings"].append("invalid_input:" + str(e))
        result["samples"] = []
    result["findings"] = sorted(set(result["findings"]))
    result["status"] = "review" if result["findings"] else "no_flag_in_model"
    return result


def _evaluate(out, arms, path, openings, floor, boxes, e, step, cap):
    flags = out["findings"]
    if (
        len(arms) != 2
        or [a.side for a in arms] != ["left", "right"]
        or not len(path)
        or not (0 < step <= 5 and 0 < cap <= 10000)
        or not np.isfinite([floor, e.now_s, e.max_age_s]).all()
        or e.max_age_s <= 0
    ):
        raise ValueError("invalid arms/path/sampling/context")
    path = vector(path, (len(path), 2, 6))
    openings = vector(openings, (len(path), 2))
    if e.serial != SERIAL or not e.calibration:
        raise ValueError("identity or calibration")
    if (
        np.max(abs(path[0] - vector(e.start_q, (2, 6)))) > 1e-7
        or np.max(abs(openings[0] - vector(e.start_grips, (2,)))) > 1e-7
    ):
        raise ValueError("start mismatch")
    for i, a in enumerate(arms):
        if set(a.mesh) != set(a.links + [a.flange]) or any(len(v) == 0 for v in a.mesh.values()):
            raise ValueError("incomplete link mesh")
        limits = vector(a.limits, (2, 6))
        if np.any(path[:, i] < limits[0]) or np.any(path[:, i] > limits[1]):
            flags.append("joint_limit:" + a.side)
    if e.complete is not True:
        flags.append("incomplete_observation")
    out.update(
        serial=e.serial,
        calibration=e.calibration,
        now_s=e.now_s,
        max_age_s=e.max_age_s,
        holding=e.holding,
        floor_mm=float(floor * 1000),
        observations=[],
    )

    def verify(st, frame, name):
        if (
            st.serial != e.serial
            or st.calibration != e.calibration
            or st.frame != frame
            or not st.source
            or not np.isfinite(st.time_s)
        ):
            raise ValueError("incompatible provenance:" + name)
        age = e.now_s - st.time_s
        if age < 0 or age > e.max_age_s:
            flags.append("stale_or_clock:" + name)
        b = st.bound_mm
        if b is None:
            flags.append("unknown_bound:" + name)
        elif not np.isfinite(b) or b < 0:
            raise ValueError("invalid uncertainty:" + name)
        out["observations"].append(dict(name=name, **vars(st), age_s=age))

    verify(e.state, FRAME, "robot")
    verify(e.table, FRAME, "table")
    payloads = [None, None]
    radii = [0.0, 0.0]
    bounds = [e.state.bound_mm] * 2
    if e.holding in ("left", "right") and e.payload is not None:
        idx = int(e.holding == "right")
        verify(e.payload.stamp, arms[idx].flange, "payload")
        p, r, h = e.payload.geometry()
        out["observations"][-1].update(
            center_m=p.tolist(), axes=r.tolist(), dims_m=(2 * h).tolist()
        )
        payloads[idx] = (SIGNS * h) @ r.T + p
        radii[idx] = np.linalg.norm(payloads[idx], axis=1).max()
        bounds[idx] = total(bounds[idx], e.payload.stamp.bound_mm)
        if any(b.name == e.payload.name for b in boxes):
            flags.append("duplicate_held_object")
    elif e.holding != "empty" or e.payload is not None:
        flags.append("holding_or_payload_unknown")
    geoms = []
    keys = set()
    for b in boxes:
        verify(b.stamp, FRAME, b.name + ":" + b.stamp.source)
        key = (b.name, b.stamp.source)
        if key in keys:
            raise ValueError("duplicate source")
        keys.add(key)
        geo = b.geometry()
        geoms.append(geo)
        out["observations"][-1].update(
            center_m=geo[0].tolist(), axes=geo[1].tolist(), dims_m=(2 * geo[2]).tolist()
        )
    for i, j in combinations(range(len(boxes)), 2):
        a, b = boxes[i], boxes[j]
        if a.name != b.name:
            continue
        gap = float(np.linalg.norm(geoms[i][0] - geoms[j][0]) * 1000)
        # Support functions catch orientation and dimension disagreements
        # even when centroids coincide, without relying on corner ordering.
        dirs = np.hstack([geoms[i][1], geoms[j][1]])

        def support(geo):
            c, r, h = geo
            return c @ dirs, h @ np.abs(r.T @ dirs)

        c1, h1 = support(geoms[i])
        c2, h2 = support(geoms[j])
        spread = float(np.max(abs(c1 - c2) + abs(h1 - h2)) * 1000)
        tolerance = total(a.stamp.bound_mm, b.stamp.bound_mm)
        out["comparisons"].append(
            dict(
                name=a.name,
                sources=[a.stamp.source, b.stamp.source],
                center_delta_mm=gap,
                support_delta_mm=spread,
                combined_bound_mm=tolerance,
            )
        )
        if tolerance is None or max(gap, spread) > tolerance:
            flags.append("unresolved_sources:" + a.name)
    for t, q, g, sweep in schedule(arms, path, openings, radii, step, cap):
        clouds = [robot_cloud(a, q[i], g[i], payloads[i]) for i, a in enumerate(arms)]
        row = dict(waypoint=t, objects=[], table=[], q=q.tolist(), grips=g.tolist())
        out["samples"].append(row)
        for i, (cloud, offsets, names, lo, hi) in enumerate(clouds):
            side = arms[i].side
            # Distance to the original half-infinite desk prism, link AABB bound.
            d = np.maximum.reduce(
                [0.36 - hi[:, 0], lo[:, 1] - 0.62, -0.62 - hi[:, 1], lo[:, 2] - floor]
            )
            j = int(d.argmin())
            info = budget(d[j] * 1000, 8, total(bounds[i], e.table.bound_mm), sweep[i])
            row["table"].append(
                dict(side=side, link=names[j], envelope_mm=float(d[j] * 1000), **info)
            )
            if d[j] * 1000 - sweep[i] < 8 or info["deficit_mm"]:
                flags.append("table_margin:" + side)
            for obj, geom in zip(boxes, geoms):
                witness = inspect_box(cloud, offsets, names, geom)
                tag = side + ":" + obj.name + ":" + obj.stamp.source
                info = budget(
                    witness["envelope_mm"], 6, total(bounds[i], obj.stamp.bound_mm), sweep[i]
                )
                row["objects"].append(
                    dict(side=side, name=obj.name, source=obj.stamp.source, **witness, **info)
                )
                if witness["vertex_mm"] <= 0:
                    flags.append("vertex_inside_model:" + tag)
                elif witness["envelope_mm"] <= 0:
                    flags.append("possible_overlap:" + tag)
                if witness["envelope_mm"] - sweep[i] < 6 or info["deficit_mm"]:
                    flags.append("object_margin:" + tag)
        _, _, ln, l, h = clouds[0]
        _, _, rn, u, v = clouds[1]
        sep = np.maximum(l[:, None] - v, u - h[:, None]).max(2)
        i, j = np.unravel_index(sep.argmin(), sep.shape)
        dist = float(sep[i, j] * 1000)
        info = budget(dist, 24, total(*bounds), sweep.sum())
        row["interarm"] = dict(links=[ln[i], rn[j]], envelope_mm=dist, **info)
        if dist - sweep.sum() < 24 or info["deficit_mm"]:
            flags.append("interarm_margin")
    out["profiles"] = []
    for k, item in enumerate(out["samples"][0]["objects"]):
        rows = [s["objects"][k] for s in out["samples"]]
        gaps = [r["vertex_mm"] for r in rows]
        min_idx = int(np.argmin(gaps))
        out["profiles"].append(
            dict(
                side=item["side"],
                name=item["name"],
                source=item["source"],
                start_mm=gaps[0],
                end_mm=gaps[-1],
                minimum_mm=gaps[min_idx],
                minimum_sample=min_idx,
                min_envelope_mm=min(r["envelope_mm"] for r in rows),
                sampled_vertex_non_decreasing=bool(np.all(np.diff(gaps) >= -1e-8)),
            )
        )


def compare_screen(arms, path, openings, scene, primary, evidence, stamps, *, extra=(), **options):
    """Sidecar for a completed screen() call. Never modifies primary or its inputs.

    stamps maps every scene object key to its original Stamp. extra contains
    additional Box estimates with matching object names. Do not mask targets.
    """
    try:
        boxes = [Box.upright(k, v, stamps[k]) for k, v in scene["objects"].items()]
        report = audit(
            arms, path, openings, scene["floor"], boxes + list(extra), evidence, **options
        )
        report["primary_conflicts"] = list(primary["conflicts"])
        if report["primary_conflicts"]:
            report["findings"].append("primary_conflict")
            report["status"] = "review"
        return report
    except (ValueError, KeyError, IndexError, TypeError, AttributeError, ArithmeticError) as exc:
        return dict(
            mode="shadow",
            authorized_motion=False,
            status="review",
            findings=["invalid_scene_or_source:" + str(exc)],
            samples=[],
            comparisons=[],
        )
