"""Read-only two-exposure identity and depth diagnostics before approaching.
Use only at unchanged calibrated head pose and no object or hand movement.
No acceptance for collision, actuation or grasping is provided here.
"""

import numpy as np
from tower_cycle import inventory
from tower_support import decode_depth
from tower_perception import depth_geometry
from localize65 import unit
from robot import DIMS


def inspect_head(head, raw):
    depth = decode_depth(raw)
    floor, obs = inventory(head, depth)
    m = depth_geometry(depth)
    xyz = m.origin + m.rays * depth[:, :, None]
    valid = (depth > 200) & (depth < 2000)
    points = xyz[valid]
    records = []
    for obj in obs:
        xy = 1000 * np.asarray(obj["center"])
        ht = 1000 * DIMS[obj["kind"]][2]
        radius = min(20, 1000 * DIMS[obj["kind"]][1] * 0.42)
        heights = (
            points[np.linalg.norm(points[:, :2] - xy, axis=1) < radius, 2]
            - 1000 * floor
        )
        median = float(np.median(heights)) if len(heights) else None
        mad = float(np.median(abs(heights - median))) if len(heights) else None
        records.append(
            dict(
                obj,
                valid_depth_count=len(heights),
                observed_height_mm=median,
                height_mad_mm=mad,
                depth_supported=bool(
                    len(heights) >= 15 and mad < 5 and abs(ht - median) < 11
                ),
            )
        )
    return dict(floor_m=floor, items=records)


def pair_static(first, second):
    """Mutual unique neighbors, bounded center/axis/height drift. Keep rejected entries."""
    rows = []
    a = first["items"]
    b = second["items"]

    def near(x, y):
        return float(1000 * np.linalg.norm(np.array(x["center"]) - y["center"]))

    matched = set()
    for i, x in enumerate(a):
        ids = [k for k, y in enumerate(b) if near(x, y) < 30]
        rec = dict(first=i, kind=x["kind"], status="observe")
        rows.append(rec)
        if len(ids) != 1:
            rec["reason"] = "no_unique_neighbor"
            continue
        k = ids[0]
        y = b[k]
        rec.update(second=k, other_kind=y["kind"], distance_mm=near(x, y))
        if sum(near(z, y) < 30 for z in a) != 1:
            rec["reason"] = "ambiguous_reverse"
            continue
        matched.add(k)
        if x["kind"] != y["kind"]:
            rec["reason"] = "class_change"
        elif rec["distance_mm"] > 8:
            rec["reason"] = "center_drift"
        elif abs(unit(x["axis"]) @ unit(y["axis"])) < np.cos(np.deg2rad(10)):
            rec["reason"] = "axis_drift"
        elif not x["depth_supported"] or not y["depth_supported"]:
            rec["reason"] = "insufficient_depth_support"
        elif (
            abs(x["observed_height_mm"] - y["observed_height_mm"]) > 5
            or abs(first["floor_m"] - second["floor_m"]) > 0.004
        ):
            rec["reason"] = "height_drift"
        else:
            rec.update(
                status="repeatable_only",
                center_xy_m=np.mean([x["center"], y["center"]], axis=0),
            )
    for k, z in enumerate(b):
        if k not in matched:
            rows.append(
                dict(second=k, kind=z["kind"], status="observe", reason="unmatched")
            )
    return dict(records=rows, motion_authorized=False, complete_inventory_known=False)
