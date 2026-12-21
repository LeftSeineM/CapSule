"""Independent rail votes in wrist plane, with held-out checks near both fingers."""

import cv2
import numpy as np


def rails(im, jaws, metric):
    a, b, y = jaws
    rows = np.arange(int(0.36 * y), int(0.8 * y), 3)
    f = im.astype("f")
    c = cv2.GaussianBlur(f[:, :, 2] - f[:, :, 0], (7, 7), 1.5)[rows]
    gray = cv2.GaussianBlur(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), (5, 5), 1.1)[
        rows
    ].astype("f")
    xs = np.arange(94, 547)
    found = []
    for sign in (1, -1):
        inside = c[:, xs + sign * 6]
        outside = c[:, xs - sign * 6]
        diff = inside - outside
        ok = (diff > 4) & (inside > 10) & (outside < 20) & (gray[:, xs] > 70)
        ok &= sign * (xs - (a + b) / 2) < 42
        strength = np.minimum(diff, 19) + 0.3 * np.minimum(
            abs(gray[:, xs + 4] - gray[:, xs - 4]), 28
        )
        strength = np.where(ok, strength, 0).astype("f")
        ii, jj = np.nonzero(
            (strength == cv2.dilate(strength, np.ones((1, 11), "uint8"))) & ok
        )
        if len(ii) < 15:
            raise ValueError("few_votes")
        uv = np.c_[xs[jj], rows[ii]]
        pts = metric(uv)
        angles = np.linspace(-0.34, 0.34, 69)
        offsets = np.rint(pts[:, 0] - pts[:, 1] * angles[:, None]).astype(int) + 110
        weights = np.clip(strength[ii, jj] / 15, 0.3, 1.0)
        hist = np.zeros((len(angles), 221), "f")
        np.add.at(
            hist, (np.arange(len(angles))[:, None], offsets.clip(0, 220)), weights
        )
        hist = cv2.GaussianBlur(hist, (7, 1), 1.25)
        hist[:, 0:12] = 0
        hist[:, 209:] = 0
        i, j = np.unravel_index(hist.argmax(), hist.shape)
        m, t = angles[i], j - 110
        for _ in range(3):
            delta = abs(pts[:, 0] - m * pts[:, 1] - t)
            ind = np.lexsort((delta - weights, ii))
            pick = ind[np.r_[True, np.diff(ii[ind]) > 0]]
            pick = pick[delta[pick] < 2.7]
            if len(pick) < 14 or np.ptp(uv[pick, 1]) < 63:
                raise ValueError("short_individual_edge")
            m, t = np.polyfit(pts[pick, 1], pts[pick, 0], 1, w=weights[pick])
        found.append((m, t, len(pick)))
    if abs(found[0][0] - found[1][0]) > 0.1:
        raise ValueError("not_parallel")
    return found


def confirm(im, jaws, metric, u, limits):
    """Require sustained observed edge contrast on new rows, not just an extrapolation.
    Offsets are searched locally. These are support diagnostics, not unbiased errors.
    """
    a, b, y = jaws
    rows = np.arange(int(y * 0.83), int(y * 1.025), 3)
    xx = np.arange(int(a) + 6, int(b) - 5)
    grid = np.stack(np.meshgrid(xx, rows), axis=-1)
    xy = metric(grid).reshape(*grid.shape)
    vals = xy @ u
    im = im.astype("f")
    c = cv2.GaussianBlur(im[:, :, 2] - im[:, :, 0], (7, 5), 1.3)[rows]
    gray = cv2.GaussianBlur(im.mean(2), (5, 5), 1)[rows]
    out = []
    for lim, sign in zip(limits, (1, -1)):
        predicted = np.array(
            [np.interp(lim, line, xx, left=-100, right=-100) for line in vals]
        )
        inside = c[:, xx + sign * 5]
        outside = c[:, xx - sign * 5]
        diff = inside - outside
        dl = abs(gray[:, xx + 4] - gray[:, xx - 4])
        dev = xx[None, :] - predicted[:, None]
        ok = (
            (abs(dev) <= 7)
            & (inside > 10)
            & (outside < 20)
            & (gray[:, xx] > 65)
            & ((diff >= 6) | ((diff > 2) & (dl > 12)))
        )
        strength = np.where(
            ok, np.minimum(diff, 22) + 0.4 * np.minimum(dl, 30) - 0.35 * abs(dev), -1000
        )
        chosen = strength.argmax(1)
        valid = ok.any(1)
        hits = dev[np.arange(len(rows)), chosen][valid]
        if (
            len(hits) < len(rows) * 0.58
            or valid[-7:].sum() < 3
            or abs(np.median(hits)) > 5
            or np.median(abs(hits - np.median(hits))) > 3
        ):
            return None
        out.append(dict(rows=int(len(hits)), median_offset_px=float(np.median(hits))))
    return out
