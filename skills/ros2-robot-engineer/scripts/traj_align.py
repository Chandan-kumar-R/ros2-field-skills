#!/usr/bin/env python3
"""Find the clock offset (and the lever arm of the tracked point) between two trajectories, then write files evo can use.

Use before evo when the reference comes from another clock: motion capture, RTK GNSS, a surveying instrument.
    pip install numpy
    python3 traj_align.py reference.tum estimate.tum --lever -0.25 0.08 0.40 --save run1   # lever arm measured
    python3 traj_align.py reference.tum estimate.tum --fit-lever --save run1               # lever arm unknown

Files are TUM format (t x y z qx qy qz qw). The reference may be position only (t x y z).
The offset is the value to ADD to the estimate's stamps, the same meaning as evo's --t_offset.
The lever arm is the position of the tracked marker or antenna in the estimate's body frame, in metres.

Why both: a marker 0.3 m behind the body at 1 m/s looks the same as a 0.3 s delay to a position fit. The speed
profile does not mix them up, so it is used for the offset unless the lever arm is given or fitted.
Exit code: 0 = trustworthy offset, 1 = ambiguous, do not use it blindly, 2 = could not run.
"""
import argparse
import sys

try:
    import numpy as np
except ImportError:
    print("Cannot import numpy. Install it, or run with 'env -u PYTHONPATH' if a sourced ROS environment shadows it.")
    sys.exit(2)


def load(path):
    rows = []
    with open(path) as f:
        for line in f:
            line = line.split("#")[0].replace(",", " ").split()
            if len(line) >= 4:
                try:
                    rows.append([float(x) for x in line[:8]])
                except ValueError:
                    continue  # header line
    if len(rows) < 10:
        raise ValueError(f"{path}: fewer than 10 poses")
    n = min(len(r) for r in rows)
    d = np.array([r[:n] for r in rows])
    d = d[np.argsort(d[:, 0], kind="stable")]
    d = d[np.r_[True, np.diff(d[:, 0]) > 0]]
    return d[:, 0], d[:, 1:4], (d[:, 4:8] if n == 8 else None)


def interp(t, p, q):
    return np.stack([np.interp(q, t, p[:, i]) for i in range(3)], 1)


def speed(t, p, grid, win):
    """Speed from positions differenced over a window, so sparse or noisy fixes stay usable."""
    a, b = interp(t, p, grid - win / 2), interp(t, p, grid + win / 2)
    s = np.linalg.norm(b - a, axis=1) / win
    s[(grid - win / 2 < t[0]) | (grid + win / 2 > t[-1])] = np.nan
    return s


def align(ref, est):
    """Rigid transform (no scale) that maps est onto ref; returns R, t."""
    mr, me = ref.mean(0), est.mean(0)
    u, _, vt = np.linalg.svd((ref - mr).T @ (est - me))
    r = u @ np.diag([1, 1, np.sign(np.linalg.det(u @ vt))]) @ vt
    return r, mr - r @ me


def ate(tr, pr, te, pe, off, max_gap):
    """RMSE after alignment, evaluating the estimate at the reference stamps."""
    q = tr - off
    ok = (q >= te[0]) & (q <= te[-1])
    i = np.clip(np.searchsorted(te, q), 1, len(te) - 1)
    ok &= (te[i] - te[i - 1]) <= max_gap  # do not interpolate across dropouts
    if ok.sum() < 10:
        return np.inf, 0
    e = interp(te, pe, q[ok])
    r, t = align(pr[ok], e)
    return float(np.sqrt(np.mean(np.sum((e @ r.T + t - pr[ok]) ** 2, 1)))), int(ok.sum())


def coarse(tr, pr, te, pe, max_off, start, win, dt=0.05):
    """Normalised correlation of speed profiles over candidate offsets around `start`."""
    g = np.arange(tr[0], tr[-1], dt)
    sr = speed(tr, pr, g, win)
    offs = start + np.arange(-max_off, max_off + dt, dt)
    score = np.full(len(offs), -1.0)
    need = 0.3 * min(len(g), (te[-1] - te[0]) / dt)
    for k, o in enumerate(offs):
        se = speed(te, pe, g - o, win)
        ok = np.isfinite(sr) & np.isfinite(se)
        if ok.sum() > max(20, need) and sr[ok].std() > 1e-6 and se[ok].std() > 1e-6:
            score[k] = np.corrcoef(sr[ok], se[ok])[0, 1]
    return offs, score


def refine(tr, pr, te, pe, o, half, gap):
    for step in (half / 10, half / 100, half / 1000):
        c = o + np.arange(-10, 11) * step
        o = float(c[int(np.argmin([ate(tr, pr, te, pe, x, gap)[0] for x in c]))])
    return o


def quat_to_rot(q):
    x, y, z, w = (q / np.linalg.norm(q, axis=1, keepdims=True)).T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
                     np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
                     np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], 1)


def skew(v):
    z = np.zeros(len(v))
    return np.stack([np.stack([z, -v[:, 2], v[:, 1]], -1), np.stack([v[:, 2], z, -v[:, 0]], -1),
                     np.stack([-v[:, 1], v[:, 0], z], -1)], 1)


def pose_at(te, pe, qe, q):
    """Interpolated position and (normalised linear) orientation at times q."""
    qq = np.stack([np.interp(q, te, qe[:, i]) for i in range(4)], 1)
    return interp(te, pe, q), quat_to_rot(qq)


def continuous(q):
    """Flip quaternion signs so neighbours can be interpolated."""
    sign = np.cumprod(np.r_[1.0, np.where(np.sum(q[1:] * q[:-1], 1) < 0, -1.0, 1.0)])
    return q * sign[:, None]


def fit_joint(tr, pr, te, pe, qe, off, gap):
    """Gauss-Newton on rotation, translation, lever arm and clock offset together."""
    h = 0.05
    lever, r, t = np.zeros(3), None, None
    for _ in range(50):
        q = tr - off
        i = np.clip(np.searchsorted(te, q), 1, len(te) - 1)
        ok = (q >= te[0] + h) & (q <= te[-1] - h) & (te[i] - te[i - 1] <= gap)
        ref, qk = pr[ok], q[ok]
        p, rot = pose_at(te, pe, qe, qk)
        if r is None:
            r, t = align(ref, p)
        vel = (interp(te, pe, qk + h) - interp(te, pe, qk - h)) / (2 * h)
        rb = (p + rot @ lever) @ r.T
        res = rb + t - ref
        jac = np.concatenate([-skew(rb), np.tile(np.eye(3), (len(p), 1, 1)), r @ rot, -(vel @ r.T)[:, :, None]], 2)
        dx = np.linalg.lstsq(jac.reshape(-1, 10), -res.ravel(), rcond=1e-4)[0]
        th = np.linalg.norm(dx[:3])
        if th > 1e-12:
            k = skew((dx[:3] / th)[None])[0]
            r = (np.eye(3) + np.sin(th) * k + (1 - np.cos(th)) * k @ k) @ r
        t, lever, off = t + dx[3:6], lever + dx[6:9], off + float(np.clip(dx[9], -0.2, 0.2))
        if np.linalg.norm(dx[6:]) < 1e-7:
            break
    # An axis that never changes direction cannot be separated from the translation.
    turn = np.sqrt(np.maximum(0, 1 - np.sum(rot.mean(0) ** 2, axis=0)))
    return lever, turn, off


def refine_speed(tr, pr, te, pe, o, win):
    """Peak of the speed correlation to a few milliseconds."""
    g = np.arange(tr[0], tr[-1], 0.02)
    sr = speed(tr, pr, g, win)
    for step in (0.01, 0.001):
        c = o + np.arange(-10, 11) * step
        v = []
        for x in c:
            se = speed(te, pe, g - x, win)
            ok = np.isfinite(sr) & np.isfinite(se)
            v.append(np.corrcoef(sr[ok], se[ok])[0, 1])
        o = float(c[int(np.argmax(v))])
    return o


def save(path, t, p, q):
    with open(path, "w") as f:
        for i in range(len(t)):
            quat = q[i] if q is not None else (0, 0, 0, 1)
            f.write(f"{t[i]:.9f} " + " ".join(f"{x:.9f}" for x in (*p[i], *quat)) + "\n")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("reference")
    p.add_argument("estimate")
    p.add_argument("--max-offset", type=float, default=30.0, help="search range in seconds (default 30)")
    p.add_argument("--start", type=float, help="centre of the search; default 0, or start-to-start if the clocks do not overlap")
    p.add_argument("--window", type=float, default=1.0, help="speed window in seconds; raise for slow or noisy references")
    p.add_argument("--max-gap", type=float, default=0.5, help="longest gap in the estimate to interpolate across, s")
    p.add_argument("--lever", type=float, nargs=3, metavar=("X", "Y", "Z"), help="measured lever arm in the body frame, m")
    p.add_argument("--fit-lever", action="store_true", help="fit the lever arm together with the offset")
    p.add_argument("--save", metavar="PREFIX", help="write PREFIX_ref.tum and PREFIX_est.tum, corrected and ready for evo")
    a = p.parse_args()
    try:
        tr, pr, qr = load(a.reference)
        te, pe, qe = load(a.estimate)
    except (OSError, ValueError) as e:
        print(e)
        return 2
    if qe is not None and np.ptp(qe, axis=0).max() < 1e-9:
        qe = None  # constant placeholder orientation
    if (a.lever or a.fit_lever) and qe is None:
        print("A lever arm needs real orientations in the estimate, and this file has none.")
        return 2
    # Work in small numbers: epoch seconds and projected coordinates cost float precision.
    t0, p0 = tr[0], pr[0].copy()
    raw_te, raw_pe = te, pe
    tr, te, pr, pe = tr - t0, te - t0, pr - p0, pe - pe[0]
    if qe is not None:
        qe = continuous(qe)
    lever = np.zeros(3)
    if a.lever:
        lever = np.array(a.lever)
    body = lambda lv: pe + quat_to_rot(qe) @ lv if qe is not None and np.any(lv) else pe

    start = a.start
    if start is None:
        overlap = min(tr[-1], te[-1]) - max(tr[0], te[0])
        start = 0.0 if overlap > 0 else float(tr[0] - te[0])
        if overlap <= 0:
            print(f"The files do not overlap in time; searching around {start:.3f} s (start to start).")
    win = max(a.window, 3 * float(np.median(np.diff(tr))))
    pc = body(lever)
    offs, score = coarse(tr, pr, te, pc, a.max_offset, start, win)
    k = int(score.argmax())
    if score[k] <= 0:
        print("No usable correlation. The robot may have moved at constant speed, or the files are different runs.")
        return 1
    far = np.abs(offs - offs[k]) > max(2.0, 2 * win)
    second = float(score[far].max()) if far.any() else -1.0
    off_speed = refine_speed(tr, pr, te, pc, float(offs[k]), win)
    off_pos = refine(tr, pr, te, pc, off_speed, 0.5, a.max_gap)
    good, off, how = True, off_speed, "speed profile"
    turn = None
    if a.fit_lever:
        lever, turn, off = fit_joint(tr, pr, te, pe, qe, off_speed, a.max_gap)
        how = "joint fit with lever arm"
        pc = body(lever)
    elif abs(off_pos - off_speed) < 0.04 or a.lever:
        off, how = off_pos, "position fit"  # more precise, and nothing contradicts it
    best, n = ate(tr, pr, te, pc, off, a.max_gap)
    if n < 10:
        print("Too few matched poses at the best offset. Raise --max-gap, or check that both files cover the same run.")
        return 1
    zero, n0 = ate(tr, pr, te, pc, 0.0, a.max_gap)

    print(f"offset to add to the estimate : {off:+.4f} s   (from the {how})")
    print(f"speed correlation             : {score[k]:.3f} (next best peak {second:.3f})")
    print(f"ATE rmse, rigid alignment     : {best:.4f} m over {n} matched reference points"
          + (f" (with zero offset: {zero:.4f} m)" if n0 else " (no overlap at zero offset)"))
    if a.lever or a.fit_lever:
        print(f"lever arm, {'measured' if a.lever else 'fitted  '}           : [{lever[0]:+.3f} {lever[1]:+.3f} {lever[2]:+.3f}] m in the body frame")
    if turn is not None:
        weak = [ax for ax, s in zip("xyz", turn) if s < 0.2]
        if weak:
            print(f"  not observable on axis {', '.join(weak)}: the body hardly tilted, so ignore that number and measure it.")
        print("  A fitted lever arm also absorbs odometry error. Report results with a measured one.")
    if score[k] < 0.7 or score[k] - second < 0.02:
        good = False
        print("AMBIGUOUS: weak or repeated peak. Use a segment with stops and speed changes, or a larger --window.")
    if k in (0, len(offs) - 1):
        good = False
        print("AMBIGUOUS: best value is at the edge of the search range. Raise --max-offset.")
    gap = off_pos - off_speed
    if abs(gap) >= 0.04 and not a.fit_lever and score[k] >= 0.7:
        good = False
        v = float(np.median(speed(tr, pr, np.arange(tr[0], tr[-1], 0.1), win)[5:-5]))
        print(f"WARNING: a position fit wants {off_pos:+.4f} s, {gap:+.3f} s away. At {v:.2f} m/s that equals {abs(gap) * v:.2f} m along the "
              "direction of travel,\n  so an uncorrected lever arm is likely. " +
              ("Rerun with --lever X Y Z (measured) or --fit-lever." if qe is not None else "The estimate has no orientation to correct it with."))

    # A single offset is only valid if both clocks run at the same rate.
    mid = (max(tr[0], te[0] + off) + min(tr[-1], te[-1] + off)) / 2
    parts = [refine(tr[m], pr[m], te, pc, off, 0.3, a.max_gap) for m in (tr <= mid, tr >= mid) if m.sum() >= 20]
    if len(parts) == 2 and score[k] >= 0.7:
        print(f"offset, first / second half   : {parts[0]:+.4f} / {parts[1]:+.4f} s")
        if abs(parts[1] - parts[0]) > 0.05:
            good = False
            print("WARNING: the halves disagree. Either the clocks drift, or odometry drift biases the fit. One offset is not enough.")

    if a.save:
        save(f"{a.save}_ref.tum", tr + t0, pr, qr)
        moved = raw_pe + (quat_to_rot(qe) @ lever if qe is not None and np.any(lever) else 0)
        save(f"{a.save}_est.tum", raw_te + off, moved, qe)
        print(f"\nWrote {a.save}_ref.tum (origin moved to its first point) and {a.save}_est.tum (offset"
              + (" and lever arm" if np.any(lever) else "") + " applied). Next:")
        tol = max(0.02, 0.6 * float(min(np.median(np.diff(tr)), np.median(np.diff(te)))))  # evo checks this even when interpolating
        print(f"  evo_ape tum {a.save}_ref.tum {a.save}_est.tum -r trans_part --align --sync_method interpolation --t_max_diff {tol:.3f} -p")
        if qr is None:
            print("  The reference has no orientation: only trans_part (APE) and point_distance (RPE) are meaningful.")
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
