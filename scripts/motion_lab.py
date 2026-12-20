"""Motion quality metrics + cleanup for MMD armatures in Blender (numpy only).

metrics(): foot slide / float / penetration / jitter on world positions.
butter_smooth_action(): zero-phase Butterworth low-pass on F-curves.
foot_lock(): detect contacts from 足ＩＫ trajectories and pin them.
"""
import bpy
import numpy as np

FEET = ('L', 'R')


def _fcurves(act):
    try:
        return list(act.fcurves)
    except Exception:
        return [fc for l in act.layers for s in l.strips for cb in s.channelbags for fc in cb.fcurves]


def sample(arm, f0, f1, bones, hide=()):
    sc = bpy.context.scene
    rbw = sc.rigidbody_world
    was = rbw.enabled if rbw else None
    if rbw:
        rbw.enabled = False
    for o in hide:
        o.hide_viewport = True
    out = {b: np.zeros((f1 - f0 + 1, 3)) for b in bones}
    mw = arm.matrix_world
    for i, f in enumerate(range(f0, f1 + 1)):
        sc.frame_set(f)
        for b in bones:
            out[b][i] = tuple(mw @ arm.pose.bones[b].head)
    if rbw:
        rbw.enabled = was
    for o in hide:
        o.hide_viewport = False
    return out


def contacts(ank, toe, floor_ank, floor_toe, h_tol=0.03, v_tol=0.006):
    """Boolean per-frame contact for heel(ankle) / ball(toe)."""
    va = np.r_[0, np.linalg.norm(np.diff(ank[:, :2], axis=0), axis=1)]
    vt = np.r_[0, np.linalg.norm(np.diff(toe[:, :2], axis=0), axis=1)]
    heel = (ank[:, 2] < floor_ank + h_tol) & (va < v_tol)
    ball = (toe[:, 2] < floor_toe + h_tol) & (vt < v_tol)
    return heel, ball


def metrics(P, floor_ank=0.102, floor_toe=0.033):
    r = {}
    for s in FEET:
        ank, toe = P['足首.' + s], P['つま先.' + s]
        heel, ball = contacts(ank, toe, floor_ank, floor_toe)
        c = heel | ball
        # slide: horizontal motion of the lowest point while in contact
        pt = np.where((toe[:, 2] - floor_toe < ank[:, 2] - floor_ank)[:, None], toe, ank)
        sp = np.r_[0, np.linalg.norm(np.diff(pt[:, :2], axis=0), axis=1)]
        low = np.minimum(ank[:, 2] - floor_ank, toe[:, 2] - floor_toe)
        r[s] = dict(contact_pct=round(100 * c.mean(), 1),
                    slide_mm=round(1000 * float(sp[c].mean()), 2) if c.any() else None,
                    pen_mm=round(-1000 * float(low.min()), 1),
                    pen_frames=int((low < -0.005).sum()),
                    lowest_mean_mm=round(1000 * float(np.percentile(low, 5)), 1))
    jit = {}
    for b in ('センター', '頭', '手首.L', '手首.R', '足首.L'):
        if b in P:
            p = P[b]
            acc = p[2:] - 2 * p[1:-1] + p[:-2]
            jerk = np.diff(acc, axis=0)
            jit[b] = round(1000 * float(np.linalg.norm(jerk, axis=1).mean()), 2)
    r['jerk_mm'] = jit
    return r


def stutter(P, bones=('手首.L', '手首.R', '頭', 'センター'), still=0.0015, moving=0.01):
    """% of frames where a moving bone nearly stops for a frame then resumes
    (stair-step / duplicated-frame look)."""
    out = {}
    for b in bones:
        v = np.linalg.norm(np.diff(P[b], axis=0), axis=1)
        st = (v[1:-1] < still) & (v[:-2] > moving) & (v[2:] > moving)
        out[b] = round(100 * float(st.mean()), 2)
    return out


# rough segment mass fractions (Dempster-like) on MMD bone pairs (head->tail midpoints)
COM_SEGS = [('頭', 0.081), ('上半身2', 0.216), ('上半身', 0.139), ('下半身', 0.142),
            ('腕.L', 0.028), ('腕.R', 0.028), ('ひじ.L', 0.016), ('ひじ.R', 0.016),
            ('手首.L', 0.006), ('手首.R', 0.006), ('足.L', 0.1), ('足.R', 0.1),
            ('ひざ.L', 0.0465), ('ひざ.R', 0.0465), ('足首.L', 0.0145), ('足首.R', 0.0145)]


def com_balance(arm, f0, f1, hide=(), floor_ank=0.102, h_tol=0.02):
    """Distance (mm) of ground-projected COM outside the support segment/feet
    on frames where at least one foot is planted. Also COM vertical jerk."""
    sc = bpy.context.scene
    for o in hide:
        o.hide_viewport = True
    mw = arm.matrix_world
    com, A = [], {'L': [], 'R': []}
    for f in range(f0, f1 + 1):
        sc.frame_set(f)
        c = np.zeros(3)
        tot = 0
        for b, m in COM_SEGS:
            pb = arm.pose.bones.get(b)
            if pb:
                c += m * np.array(mw @ ((pb.head + pb.tail) / 2))
                tot += m
        com.append(c / tot)
        for s in 'LR':
            A[s].append(tuple(mw @ arm.pose.bones['足首.' + s].head) + tuple(mw @ arm.pose.bones['つま先.' + s].head))
    for o in hide:
        o.hide_viewport = False
    com = np.array(com)
    out = []
    for i in range(len(com)):
        pts = []
        for s in 'LR':
            a = np.array(A[s][i])
            if a[2] < floor_ank + h_tol:
                pts += [a[:2], a[3:5]]
        if not pts:
            continue
        pts = np.array(pts)
        # distance from COM xy to the segment hull approximated by nearest point on
        # the polyline through support points (convex hull would be overkill here)
        p = com[i, :2]
        if len(pts) >= 3:
            from itertools import combinations
            d = min(_pt_seg(p, a, b) for a, b in combinations(pts, 2))
            inside = _in_hull(p, pts)
            out.append(0.0 if inside else d)
        else:
            out.append(min(_pt_seg(p, pts[0], pts[-1]), 1.0))
    out = np.array(out)
    jerk = np.linalg.norm(np.diff(com, 3, axis=0), axis=1)
    return dict(support_frames=len(out), outside_pct=round(100 * float((out > 0.02).mean()), 1),
                outside_p90_mm=round(1000 * float(np.percentile(out, 90)), 1),
                com_jerk_mm=round(1000 * float(jerk.mean()), 2))


def balance_fix(arm, f0, f1, strength=0.6, max_shift=0.08, fc=2.0, hide=(), floor_ank=0.102, h_tol=0.02):
    """Shift センター in XY so the ground-projected COM moves toward the support
    area. Feet are held by leg IK, so only hips/upper body move.
    strength: fraction of the outside-distance corrected; max_shift: metres."""
    sc = bpy.context.scene
    for o in hide:
        o.hide_viewport = True
    mw = arm.matrix_world
    n = f1 - f0 + 1
    shift = np.zeros((n, 2))
    for i, f in enumerate(range(f0, f1 + 1)):
        sc.frame_set(f)
        c = np.zeros(3)
        tot = 0
        for b, m in COM_SEGS:
            pb = arm.pose.bones[b]
            c += m * np.array(mw @ ((pb.head + pb.tail) / 2))
            tot += m
        c /= tot
        pts = []
        for s in 'LR':
            a = np.array(mw @ arm.pose.bones['足首.' + s].head)
            t = np.array(mw @ arm.pose.bones['つま先.' + s].head)
            if a[2] < floor_ank + h_tol or t[2] < 0.033 + h_tol:
                pts += [a[:2], t[:2]]
        if not pts:
            continue
        pts = np.array(pts)
        p = c[:2]
        if len(pts) >= 3 and _in_hull(p, pts):
            continue
        # nearest support point
        from itertools import combinations
        best, bd = None, 1e9
        for a, b in combinations(pts, 2):
            ab = b - a
            t = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-9), 0, 1)
            q = a + t * ab
            d = np.linalg.norm(p - q)
            if d < bd:
                bd, best = d, q
        v = (best - p) * strength
        L = np.linalg.norm(v)
        if L > max_shift:
            v *= max_shift / L
        shift[i] = v
    for o in hide:
        o.hide_viewport = False
    shift = np.stack([filtfilt(shift[:, k], fc) for k in range(2)], 1)
    act = arm.animation_data.action
    cb = arm.data.bones['センター']
    Rinv = np.linalg.inv(np.array(cb.matrix_local.to_3x3()))
    cs = _loc_curves(act, 'センター')
    nk = len(cs[0].keyframe_points)
    frames = np.zeros(nk * 2)
    cs[0].keyframe_points.foreach_get('co', frames)
    fr = frames[0::2].astype(int)
    full = np.zeros((nk, 3))
    idx = fr - f0
    ok = (idx >= 0) & (idx < n)
    full[ok, :2] = shift[idx[ok]]
    dl = (Rinv @ full.T).T
    for k, c in enumerate(cs):
        _set_vals(c, _vals(c, nk) + dl[:, k])
    return float(np.linalg.norm(shift, axis=1).max()), float(np.linalg.norm(shift, axis=1).mean())


def _pt_seg(p, a, b):
    ab = b - a
    t = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-9), 0, 1)
    return float(np.linalg.norm(p - (a + t * ab)))


def _in_hull(p, pts):
    c = pts.mean(0)
    ang = np.arctan2(pts[:, 1] - c[1], pts[:, 0] - c[0])
    poly = pts[np.argsort(ang)]
    sgn = []
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        sgn.append(np.sign((b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])))
    sgn = [s for s in sgn if s != 0]
    return all(s > 0 for s in sgn) or all(s < 0 for s in sgn)


# ---------- filtering ----------
def _biquad_lp(fc, fs):
    w = np.tan(np.pi * fc / fs)
    k = 1 / (1 + np.sqrt(2) * w + w * w)
    b = np.array([w * w * k, 2 * w * w * k, w * w * k])
    a = np.array([1, 2 * (w * w - 1) * k, (1 - np.sqrt(2) * w + w * w) * k])
    return b, a


def _lfilter(b, a, x):
    y = np.zeros_like(x)
    x1 = x2 = x[0]
    y1 = y2 = x[0]
    for i, xi in enumerate(x):
        yi = b[0] * xi + b[1] * x1 + b[2] * x2 - a[1] * y1 - a[2] * y2
        x2, x1 = x1, xi
        y2, y1 = y1, yi
        y[i] = yi
    return y


def filtfilt(x, fc, fs=30.0):
    b, a = _biquad_lp(fc, fs)
    pad = min(len(x) - 1, 30)
    xp = np.r_[2 * x[0] - x[pad:0:-1], x, 2 * x[-1] - x[-2:-pad - 2:-1]]
    y = _lfilter(b, a, xp)
    y = _lfilter(b, a, y[::-1])[::-1]
    return y[pad:pad + len(x)]


def butter_smooth_action(arm, fc_rot=6.0, fc_loc=4.0, fs=30.0, bones=None, skip=()):
    """Zero-phase low-pass on every fully-baked pose F-curve of the armature."""
    act = arm.animation_data.action
    groups = {}
    for fcv in _fcurves(act):
        if not fcv.data_path.startswith('pose.bones['):
            continue
        bn = fcv.data_path.split('"')[1]
        if (bones and bn not in bones) or bn in skip:
            continue
        groups.setdefault((bn, fcv.data_path.rsplit('.', 1)[1]), []).append(fcv)
    n_done = 0
    for (bn, prop), fcs in groups.items():
        fcs.sort(key=lambda c: c.array_index)
        n = len(fcs[0].keyframe_points)
        if n < 8:
            continue
        co = []
        for c in fcs:
            a = np.zeros(n * 2)
            c.keyframe_points.foreach_get('co', a)
            co.append(a.reshape(-1, 2))
        X = np.stack([c[:, 1] for c in co], 1)
        if prop == 'rotation_quaternion':
            flip = np.cumprod(np.r_[1.0, np.where(np.einsum('ij,ij->i', X[1:], X[:-1]) < 0, -1.0, 1.0)])
            X = X * flip[:, None]
        elif prop == 'rotation_euler':
            X = np.unwrap(X, axis=0)
        cut = fc_loc if prop == 'location' else fc_rot
        Y = np.stack([filtfilt(X[:, i], cut, fs) for i in range(X.shape[1])], 1)
        if prop == 'rotation_quaternion':
            norm = np.linalg.norm(Y, axis=1, keepdims=True)
            Y = np.where(norm > 1e-8, Y / np.maximum(norm, 1e-8), X)
        for i, c in enumerate(fcs):
            a = co[i].copy()
            a[:, 1] = Y[:, i]
            c.keyframe_points.foreach_set('co', a.ravel())
            c.update()
        n_done += 1
    return n_done


# ---------- hand-keyed motions (2026-10-09) ----------
def densify_action(arm, f0, f1, bones=None):
    """Resample every pose F-curve (location / rotation_quaternion) to one LINEAR key
    per frame f0..f1, so butter_smooth_action / ground_fit / foot_lock2 can run on
    sparse hand-keyed VMDs. Quaternion sign is made continuous (q and -q are the
    same rotation, but low-passing across a flip would pass through zero).
    Groups that never change are left alone. Returns the number of groups resampled."""
    act = arm.animation_data.action
    groups = {}
    for fcv in _fcurves(act):
        if not fcv.data_path.startswith('pose.bones['):
            continue
        bn = fcv.data_path.split('"')[1]
        prop = fcv.data_path.rsplit('.', 1)[1]
        if prop not in ('location', 'rotation_quaternion') or (bones and bn not in bones):
            continue
        groups.setdefault((bn, prop), []).append(fcv)
    frames = np.arange(f0, f1 + 1, dtype=float)
    n_done = 0
    for (bn, prop), fcs in groups.items():
        fcs.sort(key=lambda c: c.array_index)
        X = np.stack([[c.evaluate(f) for f in frames] for c in fcs], 1)
        if np.ptp(X, axis=0).max() < 1e-6:
            continue
        if prop == 'rotation_quaternion' and X.shape[1] == 4:
            for i in range(1, len(X)):
                if np.dot(X[i], X[i - 1]) < 0:
                    X[i] = -X[i]
        for i, c in enumerate(fcs):
            kp = c.keyframe_points
            kp.clear()
            kp.add(len(frames))
            kp.foreach_set('co', np.c_[frames, X[:, i]].ravel())
            kp.foreach_set('interpolation', [1] * len(frames))   # LINEAR
            c.update()
        n_done += 1
    return n_done


SQUEEZE_BONES = ('全ての親', 'センター', 'グルーブ', '足IK親.L', '足IK親.R', '足ＩＫ.L', '足ＩＫ.R')


def lateral_squeeze(arm, s):
    """Scale the stage-sideways (world X) travel of the root / centre / foot-IK bones by s
    (2026-10-09, for dances that walk wider than the 4 m screen). Each bone's key
    offsets are scaled, so a planted foot (constant IK key) stays planted - only
    strides and the travel shrink; the pose above the hips is untouched. Works on
    sparse keys too (values and Bezier handles are scaled)."""
    act = arm.animation_data.action
    allf = _fcurves(act)
    done = []
    for bn in SQUEEZE_BONES:
        if bn not in arm.data.bones:
            continue
        cs = sorted([c for c in allf if c.data_path == f'pose.bones["{bn}"].location'], key=lambda c: c.array_index)
        if len(cs) != 3:
            continue
        R = np.array(arm.data.bones[bn].matrix_local.to_3x3())
        R = R / np.linalg.norm(R, axis=0)
        M = np.linalg.inv(R) @ np.diag([s, 1.0, 1.0]) @ R
        if np.abs(M - np.diag(np.diag(M))).max() > 1e-3:
            print('[squeeze] skip (rotated rest axes)', bn, flush=True)
            continue
        for i, c in enumerate(cs):
            k = M[i, i]
            if abs(k - 1) < 1e-6:
                continue
            for kp in c.keyframe_points:
                kp.co.y *= k
                kp.handle_left.y *= k
                kp.handle_right.y *= k
            c.update()
        done.append(bn)
    return done


def floor_heights(arm):
    """Rest-pose ankle / toe heights above the floor (model specific; YYB 0.102 / 0.033)."""
    mw = arm.matrix_world
    b = arm.data.bones
    ank = min((mw @ b['足首.' + s].head_local).z for s in FEET)
    toe = min((mw @ b['つま先.' + s].head_local).z for s in FEET)
    return float(ank), float(toe)


# ---------- ground fit ----------
def ground_fit(arm, floor_ank=0.102, fc=1.5, fs=30.0, allow_down=True, toe_P=None, floor_toe=0.033):
    """Shift センター and both 足ＩＫ vertically so the lower ankle sits on the floor.

    The correction is low-passed (fc Hz) so jumps stay jumps; penetration
    that survives the low-pass is removed exactly.
    """
    act = arm.animation_data.action
    allf = _fcurves(act)
    bones = arm.data.bones
    W = {}
    for s in FEET:
        ik = bones['足ＩＫ.' + s]
        cs = sorted([c for c in allf if c.data_path == f'pose.bones["足ＩＫ.{s}"].location'], key=lambda c: c.array_index)
        n = len(cs[0].keyframe_points)
        L = np.stack([_vals(c, n) for c in cs], 1)
        W[s] = (np.array(ik.matrix_local.to_3x3()) @ L.T).T + np.array(ik.head_local)
    minz = np.minimum(W['L'][:, 2], W['R'][:, 2])
    if toe_P is not None:  # sampled world toe heights (dict side -> Nx3)
        minz = np.minimum(minz, np.minimum(toe_P['L'][:, 2], toe_P['R'][:, 2]) + (floor_ank - floor_toe))
    need = floor_ank - minz                      # + = lift, - = lower
    off = filtfilt(need, fc, fs)
    if not allow_down:
        off = np.maximum(off, 0)
    off = np.maximum(off, need)                  # never leave penetration
    # apply: world +Z offset -> each bone's local axes
    targets = ['センター', '足ＩＫ.L', '足ＩＫ.R']
    for bn in targets:
        R = np.array(bones[bn].matrix_local.to_3x3())
        dz_local = np.linalg.inv(R) @ np.array([0, 0, 1.0])
        cs = sorted([c for c in allf if c.data_path == f'pose.bones["{bn}"].location'], key=lambda c: c.array_index)
        for i, c in enumerate(cs):
            v = _vals(c, len(off))
            _set_vals(c, v + off * dz_local[i])
    return float(need.max()), float(need.min())


# ---------- foot lock ----------
def foot_lock(arm, frames, floor_ank=0.102, h_tol=0.03, v_tol=0.006, blend=3, min_len=4, ground=True):
    """Pin 足ＩＫ during detected contacts (XY held at contact mean, Z at floor).

    Works on 足ＩＫ.* location F-curves (armature-space == world for MMD rigs
    whose 足IK親 is unanimated). Returns per-foot number of contact segments.
    """
    act = arm.animation_data.action
    fcs = {fc.data_path: fc for fc in _fcurves(act) if fc.data_path.endswith('location')}
    res = {}
    for s in FEET:
        ik = arm.data.bones['足ＩＫ.' + s]
        dp = f'pose.bones["足ＩＫ.{s}"].location'
        cs = [c for c in _fcurves(act) if c.data_path == dp]
        cs.sort(key=lambda c: c.array_index)
        n = len(cs[0].keyframe_points)
        L = np.stack([_vals(c, n) for c in cs], 1)
        R = np.array(ik.matrix_local.to_3x3())
        W = (R @ L.T).T + np.array(ik.head_local)          # world ankle (IK target)
        v = np.r_[0, np.linalg.norm(np.diff(W[:, :2], axis=0), axis=1)]
        c = (W[:, 2] < floor_ank + h_tol) & (v < v_tol)
        # clean tiny gaps / blips
        c = _morph(c, min_len)
        segs = _segments(c)
        Wn = W.copy()
        wgt = np.zeros(n)
        tgt = W.copy()
        for a, b in segs:
            p = W[a:b + 1].mean(0)
            if ground:
                p[2] = max(floor_ank, min(p[2], floor_ank + 0.005))
            tgt[a:b + 1] = p
            wgt[a:b + 1] = 1
            for k in range(1, blend + 1):           # ease in / out
                t = 1 - k / (blend + 1)
                for i in (a - k, b + k):
                    if 0 <= i < n and wgt[i] < t:
                        wgt[i] = t
                        tgt[i] = p
        sw = wgt * wgt * (3 - 2 * wgt)
        Wn = W * (1 - sw[:, None]) + tgt * sw[:, None]
        if ground:  # never below floor
            Wn[:, 2] = np.maximum(Wn[:, 2], floor_ank)
        Ln = (np.linalg.inv(R) @ (Wn - np.array(ik.head_local)).T).T
        for i, cc in enumerate(cs):
            _set_vals(cc, Ln[:, i])
        res[s] = len(segs)
    return res


def _loc_curves(act, bn):
    cs = [c for c in _fcurves(act) if c.data_path == f'pose.bones["{bn}"].location']
    return sorted(cs, key=lambda c: c.array_index)


def _pin(W, c, blend):
    """Blend trajectory W (Nx3) toward per-segment mean where c is True (XY only)."""
    n = len(W)
    wgt = np.zeros(n)
    tgt = W.copy()
    for a, b in _segments(c):
        p = W[a:b + 1].mean(0)
        tgt[a:b + 1, :2] = p[:2]
        wgt[a:b + 1] = 1
        for k in range(1, blend + 1):
            t = 1 - k / (blend + 1)
            for i in (a - k, b + k):
                if 0 <= i < n and wgt[i] < t:
                    wgt[i] = t
                    tgt[i, :2] = p[:2]
    sw = wgt * wgt * (3 - 2 * wgt)
    out = W.copy()
    out[:, :2] = W[:, :2] * (1 - sw[:, None]) + tgt[:, :2] * sw[:, None]
    return out


def foot_lock2(arm, floor_ank=0.102, floor_toe=0.033, h_tol=0.025, v_tol=0.012, blend=3, min_len=4):
    """Heel contact -> pin 足ＩＫ XY. Ball contact (heel up) -> pin つま先ＩＫ XY.

    Z is left as-is (run ground_fit first). Assumes 足IK親 is unanimated and
    足ＩＫ is not rotated (true for retargeted / VMD data that keys only loc).
    """
    act = arm.animation_data.action
    bones = arm.data.bones
    res = {}
    for s in FEET:
        ik, tik = bones['足ＩＫ.' + s], bones['つま先ＩＫ.' + s]
        ci, ct = _loc_curves(act, ik.name), _loc_curves(act, tik.name)
        n = len(ci[0].keyframe_points)
        Ri, Rt = np.array(ik.matrix_local.to_3x3()), np.array(tik.matrix_local.to_3x3())
        hi, ht = np.array(ik.head_local), np.array(tik.head_local)
        Li = np.stack([_vals(c, n) for c in ci], 1)
        Lt = np.stack([_vals(c, n) for c in ct], 1)
        A = (Ri @ Li.T).T + hi                      # ankle world
        T = A + (ht - hi) + (Rt @ Lt.T).T           # toe world (足ＩＫ unrotated)
        va = np.r_[0, np.linalg.norm(np.diff(A[:, :2], axis=0), axis=1)]
        vt = np.r_[0, np.linalg.norm(np.diff(T[:, :2], axis=0), axis=1)]
        heel = _morph((A[:, 2] < floor_ank + h_tol) & (va < v_tol), min_len)
        ball = _morph((T[:, 2] < floor_toe + h_tol) & (vt < v_tol) & ~heel, min_len)
        A2 = _pin(A, heel, blend)
        # ball contact: shift ankle so the toe stays put
        T2 = _pin(T, ball, blend)
        A2 = A2 + (T2 - T) * np.r_[1, 1, 0]
        T2 = T + (A2 - A)                           # toe follows ankle where not pinned
        T2 = _pin(T2, ball, blend)
        Li2 = (np.linalg.inv(Ri) @ (A2 - hi).T).T
        Lt2 = (np.linalg.inv(Rt) @ (T2 - A2 - (ht - hi)).T).T
        for i in range(3):
            _set_vals(ci[i], Li2[:, i])
            _set_vals(ct[i], Lt2[:, i])
        res[s] = dict(heel=len(_segments(heel)), ball=len(_segments(ball)))
    return res


def _vals(c, n):
    a = np.zeros(n * 2)
    c.keyframe_points.foreach_get('co', a)
    return a[1::2].copy()


def _set_vals(c, v):
    n = len(v)
    a = np.zeros(n * 2)
    c.keyframe_points.foreach_get('co', a)
    a[1::2] = v
    c.keyframe_points.foreach_set('co', a)
    c.update()


def _segments(c):
    idx = np.where(c)[0]
    if not len(idx):
        return []
    br = np.where(np.diff(idx) > 1)[0]
    starts = np.r_[idx[0], idx[br + 1]]
    ends = np.r_[idx[br], idx[-1]]
    return list(zip(starts, ends))


def _morph(c, min_len):
    c = c.copy()
    # close gaps shorter than 2 frames, drop segments shorter than min_len
    for a, b in _segments(~c):
        if b - a + 1 <= 2 and a > 0 and b < len(c) - 1:
            c[a:b + 1] = True
    for a, b in _segments(c):
        if b - a + 1 < min_len:
            c[a:b + 1] = False
    return c
