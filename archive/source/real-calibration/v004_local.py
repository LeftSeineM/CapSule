"""Frozen read-only API. Accept archived data only. Never outputs a setpoint."""

from v004_verify import blocked_contact, check_table, frozen
from datasets import ROOT, digest, load, np

HEIGHT = "365b296d457188318d90813c9741aadbae3305330e5d201e828e071628a5de32"
SCENE = "bbca86785c9fbfc9db5fa981685f76456b654b033e63c5a1109541d9b2e3da51"


def profile():
    frozen()
    for f, h in [("v004_height.json", HEIGHT), ("v002_instances.json", SCENE)]:
        if digest(ROOT / f) != h:
            raise ValueError("reference changed")
    return load(ROOT / "v004_height.json")["model"]


def table_at(serial, state, depth, xy_mm):
    return check_table(serial, state, depth, profile(), xy_mm)


def compare_first_contact(
    *,
    observed_pad_z_mm,
    reference_z_mm,
    metrology_bound_mm,
    compression_bound_mm,
    time_bound_s,
    normal_speed_bound_mm_s
):
    """Offline comparison on independently certified recordings only. Worst-case sum of bounds; no command."""
    v = np.array(
        [
            observed_pad_z_mm,
            reference_z_mm,
            metrology_bound_mm,
            compression_bound_mm,
            time_bound_s,
            normal_speed_bound_mm_s,
        ],
        float,
    )
    if v.shape != (6,) or not np.isfinite(v).all() or np.any(v[2:] <= 0):
        raise ValueError("incomplete metrology")
    diff = v[0] - v[1]
    bound = v[2] + v[3] + v[4] * v[5]
    if not np.isfinite([diff, bound, diff - bound, diff + bound]).all():
        raise ValueError("range")
    return dict(
        local_difference_mm=diff,
        interval_mm=[diff - bound, diff + bound],
        global_update=False,
        motion=False,
        scope="one certified point only",
    )


if __name__ == "__main__":
    print(dict(table=profile(), step4=blocked_contact(), physical_release=False))
