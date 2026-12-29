"""Static objects beside the chair, from object masks and odometry: reference implementation (numpy only).

Each mask becomes an outline: its support, the farthest extent in 16 image directions. An upright box is fitted to the
outlines of one track of masks. The box stands on the ground, so the lower edge of a mask gives range from a single view.
Edges cut by the image border or by a nearer mask only say "at least this far".

Frames: world = the odometry's, ground at z = 0; a pose is (x, y, yaw). A view is a pinhole camera on the chair:
dict(pos: 3, z above the ground; R: 3 x 3, columns forward, left, up; f, w, h in pixels). Metres, radians, pixels."""
import math

import numpy as np

K = 16
_A = (np.arange(K)) * 2 * math.pi / K
N = np.stack([np.cos(_A), np.sin(_A)], 1)                                  # image directions: u right, v down
N[np.abs(N) < 1e-12] = 0.0
BIG = 1e6
CHI2_95 = 5.991
# Errors that stay the same through a pass: one standard deviation of each. An INPUT: whoever calibrates the chair states it.
# heading: drift per metre; mount_yaw, mount_xy: of each camera on its own; pitch: of all cameras together; time: images older than their pose.
NO_BUDGET = dict(heading=0.0, mount_yaw=0.0, mount_xy=0.0, pitch=0.0, time=0.0)

DEFAULT = dict(
    mask_px=0.7,            # noise of a mask: shift per axis, and growth, each
    edge_px=0.6,            # what is left per direction (pixel grid, shape)
    pose_xy=0.02, pose_yaw=math.radians(0.5), pose_pitch=math.radians(0.2),   # noise of a frame's pose
    ground=0.03,            # the object's foot against the plane of the chair's wheels
    size=0.4, size_log=0.8, height=1.0, height_log=0.8,                       # prior of the size, log-normal
    huber=2.0,              # a mask worse than this many sigma loses weight
    gate=3.0,               # a mask farther than this from a track's predicted outline is not its mask
    near_gate=0.6,          # m, before a track has a box: distance between ground contacts
    poor=3.0,               # residual per degree of freedom above which one box does not explain the masks
    min_frames=5, refit=5, min_pixels=12, max_range=9.0)


def outlines(label, view):
    """The masks of a label image -> list of dict(h: support per direction, free: bool per direction, foot: n x 2 image points
    on the visible lower edge, px, id)."""
    H, W = label.shape
    ids, lowest, out = [int(i) for i in np.unique(label) if i], {}, []
    P = {}
    for i in ids:
        v, u = np.nonzero(label == i)
        if len(u) < 4:
            continue
        P[i] = (u, v)
        lowest[i] = H + 1 if v.max() >= H - 1 else v.max()                 # cut at the bottom: taken as the nearest
    for i, (u, v) in P.items():
        rim = (u == 0) | (u == W - 1) | (v == 0) | (v == H - 1)
        for j in P:                                                        # beside a nearer mask (2 px): that edge is not ours
            if j == i or lowest[j] <= lowest[i]:
                continue
            uj, vj = P[j]
            if uj.min() > u.max() + 2 or uj.max() < u.min() - 2 or vj.min() > v.max() + 2 or vj.max() < v.min() - 2:
                continue
            u0, v0 = max(0, u.min() - 2), max(0, v.min() - 2)
            m = label[v0:v.max() + 3, u0:u.max() + 3] == j
            g = np.pad(m, 2)
            near = np.zeros_like(m)
            for dv in range(-2, 3):
                for du in range(-2, 3):
                    near |= g[2 + dv:2 + dv + m.shape[0], 2 + du:2 + du + m.shape[1]]
            rim |= near[v - v0, u - u0]
        s = np.stack([u + 0.5, v + 0.5], 1) @ N.T
        h = s.max(0)
        free = ~((s >= h - 1.0) & rim[:, None]).any(0)
        c0 = u.min()
        low = np.full(np.ptp(u) + 1, -1)
        np.maximum.at(low, u - c0, v)
        cols = np.nonzero(low >= 0)[0]
        at = np.zeros(len(low), bool)
        k = (v == low[u - c0]) & rim
        at[u[k] - c0] = True
        cols = cols[~at[cols]]
        if len(cols) > 12:
            cols = cols[np.linspace(0, len(cols) - 1, 12).astype(int)]
        out.append(dict(h=h + 0.5 * np.abs(N).max(1), free=free, foot=np.stack([cols + c0 + 0.5, low[cols] + 1.0], 1), px=len(u), id=i))
    return out


def camera(view, pose):
    """-> position and axes (columns forward, left, up) of the view in the world"""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    H = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    return H @ view["pos"] + [pose[0], pose[1], 0], H @ view["R"]


def ground_points(foot, view, pos, R, max_range):
    """image points on the ground -> world x, y (those above the horizon or too far are left out)"""
    if not len(foot):
        return np.zeros((0, 2))
    d = np.stack([np.ones(len(foot)), -(foot[:, 0] - view["w"] / 2) / view["f"], -(foot[:, 1] - view["h"] / 2) / view["f"]], 1) @ R.T
    d = d[d[:, 2] < -0.02]
    p = pos[:2] + d[:, :2] * (-pos[2] / d[:, 2])[:, None]
    return p[np.hypot(*(p - pos[:2]).T) < max_range]


_S = np.array([[a, b, c] for a in (-.5, .5) for b in (-.5, .5) for c in (0, 1)])


def corners(q):
    """boxes B x 7 (x, y, yaw, log l, log w, log h, foot height) -> B x 8 x 3"""
    l, w, h = np.exp(q[:, 3]), np.exp(q[:, 4]), np.exp(q[:, 5])
    a, b = _S[None, :, 0] * l[:, None], _S[None, :, 1] * w[:, None]
    c, s = np.cos(q[:, 2])[:, None], np.sin(q[:, 2])[:, None]
    return np.stack([q[:, :1] + c * a - s * b, q[:, 1:2] + s * a + c * b, q[:, 6:7] + _S[None, :, 2] * h[:, None]], -1)


NEAR = 0.1
_E = np.array([(a, b) for a in range(8) for b in range(a + 1, 8) if (_S[a] != _S[b]).sum() == 1])


def support(q, C):
    """outlines of boxes B x 7 in the cameras C (pos M x 3, R M x 3 x 3, f, cx, cy) -> B x M x K, and B x M: is any of it in front?
    A box that reaches behind a camera is cut at the plane NEAR m in front of it."""
    p = corners(q)[:, None] - C["pos"][None, :, None]
    e = np.einsum("bmci,mij->bmcj", p, C["R"])
    d = np.maximum(e[..., 0], NEAR)
    u = C["cx"][:, None] - C["f"][:, None] * e[..., 1] / d
    v = C["cy"][:, None] - C["f"][:, None] * e[..., 2] / d
    s = (u[..., None] * N[:, 0] + v[..., None] * N[:, 1]).max(2)
    least, most = e[..., 0].min(2), e[..., 0].max(2)
    b, m = np.nonzero((least < NEAR) & (most > NEAR))
    if len(b):
        x = e[b, m]
        g, h = x[:, _E[:, 0]], x[:, _E[:, 1]]
        cross = (g[..., 0] < NEAR) != (h[..., 0] < NEAR)
        t = (NEAR - g[..., 0]) / np.where(cross, h[..., 0] - g[..., 0], 1.0)
        y = np.concatenate([x, g + t[..., None] * (h - g)], 1)
        ok = np.concatenate([x[..., 0] >= NEAR, cross], 1)
        z = np.where(ok, y[..., 0], 1.0)
        u = C["cx"][m, None] - C["f"][m, None] * y[..., 1] / z
        v = C["cy"][m, None] - C["f"][m, None] * y[..., 2] / z
        s[b, m] = np.where(ok[..., None], u[..., None] * N[:, 0] + v[..., None] * N[:, 1], -np.inf).max(1)
    return s, most > NEAR


def stack(obs):
    v = [o["view"] for o in obs]
    _, i, n = np.unique([o["frame"] for o in obs], return_inverse=True, return_counts=True)
    return dict(pos=np.array([o["pos"] for o in obs]), R=np.array([o["R"] for o in obs]), f=np.array([x["f"] for x in v], float),
                cx=np.array([x["w"] / 2 for x in v]), cy=np.array([x["h"] / 2 for x in v]), same=n[i].astype(float), chair=np.array([o["chair"] for o in obs]))


def _noise(C, q, o):
    """covariance of one mask's 16 extents about the box q: shift and growth of the mask, and what the noise of the frame's pose
    does to the outline. M x K x K
    Masks of one frame share its pose error: n of them say no more about it than one, so its part counts n times."""
    base, e = support(q[None], C)[0][0], 1e-3
    cov = np.eye(K) * o["edge_px"] ** 2 + o["mask_px"] ** 2 * (1.0 + N @ N.T)
    cov = np.repeat(cov[None], len(base), 0)
    arm = C["pos"][:, :2] - C["chair"]
    turn = np.array([[1, -e, 0], [e, 1, 0], [0, 0, 1]])
    lean = np.array([[1, 0, -e], [0, 1, 0], [e, 0, 1]])
    for sd, d, R in ((o["pose_xy"], np.array([e, 0, 0]), C["R"]), (o["pose_xy"], np.array([0, e, 0]), C["R"]),
                     (o["pose_yaw"], np.stack([-e * arm[:, 1], e * arm[:, 0], 0 * arm[:, 0]], 1), turn @ C["R"]), (o["pose_pitch"], np.zeros(3), C["R"] @ lean)):
        g = np.clip((support(q[None], dict(C, pos=C["pos"] + d, R=R))[0][0] - base) / e * sd, -200, 200)
        cov += C["same"][:, None, None] * g[:, :, None] * g[:, None, :]
    return cov


def _start(obs):
    p = np.concatenate([x["ground"] for x in obs])
    if not len(p):
        return None
    m = np.median(p, 0)
    p = p[np.hypot(*(p - m).T) < max(0.5, 2.5 * np.median(np.hypot(*(p - m).T)))]
    m = p.mean(0)
    w, V = np.linalg.eigh(np.cov(p.T) + 1e-4 * np.eye(2)) if len(p) > 2 else (np.array([1e-2, 1e-2]), np.eye(2))
    return m, math.atan2(V[1, 1], V[0, 1]), np.clip(3.0 * np.sqrt(w[::-1]), 0.08, 2.0)


def fit(obs, o=DEFAULT, start=None, iters=12):
    """One upright box for the masks of one object -> dict(x, y, yaw, l, w, h, z0, cov 7 x 7, cost, n) or None"""
    C, h, free = stack(obs), np.array([x["h"] for x in obs]), np.array([x["free"] for x in obs])
    prior = np.array([0, 0, 0, math.log(o["size"]), math.log(o["size"]), math.log(o["height"]), 0.0])
    pw = np.array([1e-6, 1e-6, 1e-2, o["size_log"] ** -2, o["size_log"] ** -2, o["height_log"] ** -2, o["ground"] ** -2])
    starts = [start] if start is not None else []
    if start is None:
        s = _start(obs)
        if s is None:
            return None
        m, yaw, (a, b) = s
        away = m - C["pos"][:, :2].mean(0)
        away = away / max(np.hypot(*away), 1e-6)
        for dy in (0.0, math.pi / 4):                                      # the contact is the near side: start a little behind it
            starts.append(np.array([m[0] + 0.1 * away[0], m[1] + 0.1 * away[1], yaw + dy, math.log(a), math.log(b), 0.0, 0.0]))
    best = None
    dq = np.array([1e-3, 1e-3, 1e-3, 1e-3, 1e-3, 1e-3, 1e-3])

    def terms(q):
        s, _ = support(np.concatenate([q[None], q + np.diag(dq)]), C)
        r = s[0] - h
        J = ((s[1:] - s[0]) / dq[:, None, None]).transpose(1, 2, 0)        # M x K x 7
        on = free | (r < 0)                                                # a cut edge only pulls when the box falls short of it
        R = R0 + np.eye(K) * (BIG * ~on)[:, None, :]
        X = np.linalg.solve(R, np.concatenate([r[..., None], J], 2))
        c = (r * X[..., 0]).sum(1)
        dof = np.maximum(on.sum(1), 1)
        z = np.sqrt(c / dof)
        w = np.where(z > o["huber"], o["huber"] / np.maximum(z, 1e-9), 1.0)
        cost = (dof * np.where(z > o["huber"], 2 * o["huber"] * z - o["huber"] ** 2, z * z)).sum()
        d = q - prior
        d[:3] = 0.0
        return cost + (pw * d * d).sum(), np.einsum("m,mki,mkj->ij", w, J, X[..., 1:]) + np.diag(pw), np.einsum("m,mki,mk->i", w, J, X[..., 0]) + pw * d, (w * c).sum() / max((w * dof).sum() - 7, 1), w[:, None, None] * X[..., 1:]

    for turn in range(len(starts) + 1):                                    # the last turn starts from the best box, with the noise as it is there
        q, lam = np.array(starts[turn] if turn < len(starts) else best[1], float), 1e-2
        R0 = _noise(C, q, o)
        cost, A, g, red, RJ = terms(q)
        for _ in range(iters):
            step = -np.linalg.solve(A + lam * np.diag(np.diag(A)), g)
            step = np.clip(step, -0.5, 0.5)
            q2 = q + step
            q2[3:6] = np.clip(q2[3:6], math.log(0.04), math.log(6.0))
            new = terms(q2)
            if new[0] < cost:
                done = cost - new[0] < 1e-3 * (1 + cost)
                q, (cost, A, g, red, RJ), lam = q2, new, max(lam / 5, 1e-6)
                if done:
                    break
            else:
                lam *= 8
                if lam > 1e6:
                    break
        if best is None or cost < best[0] or turn == len(starts):
            best = (cost, q, A, red, RJ)
    cost, q, A, red, RJ = best
    cov = np.linalg.inv(A) * max(1.0, red)
    l, w, hh = np.exp(q[3:6])
    return dict(q=q, x=float(q[0]), y=float(q[1]), yaw=float(q[2]), l=float(l), w=float(w), h=float(hh), z0=float(q[6]), cov=cov, cost=float(cost), red=float(red), n=len(obs), lin=(obs, RJ, np.linalg.inv(A)))


def widen(b, obs):
    """A box that does not explain its masks: grown to hold their ground contacts too, so that it errs to the near side"""
    p = [x["ground"] for x in obs if len(x["ground"])]
    if not p:
        return b
    p = np.concatenate(p) - [b["x"], b["y"]]
    c, s = math.cos(b["yaw"]), math.sin(b["yaw"])
    a = p @ np.array([[c, -s], [s, c]])
    lo, hi = np.percentile(a, [5, 95], 0)
    half = np.array([b["l"], b["w"]]) / 2
    lo, hi = np.minimum(lo, -half), np.maximum(hi, half)
    k = (lo + hi) / 2
    cov = b["cov"].copy()
    cov[:2, :2] += np.eye(2) * float(((hi - lo) ** 2).max()) / 12
    return dict(b, x=float(b["x"] + c * k[0] - s * k[1]), y=float(b["y"] + s * k[0] + c * k[1]), l=float(hi[0] - lo[0]), w=float(hi[1] - lo[1]), cov=cov)


def overlap(a, b):
    """share of the smaller footprint that lies inside the other"""
    if a["l"] * a["w"] > b["l"] * b["w"]:
        a, b = b, a
    g = (np.arange(12) + 0.5) / 12 - 0.5
    u, v = np.meshgrid(g * a["l"], g * a["w"])
    c, s = math.cos(a["yaw"]), math.sin(a["yaw"])
    x, y = a["x"] + c * u - s * v - b["x"], a["y"] + s * u + c * v - b["y"]
    c, s = math.cos(b["yaw"]), math.sin(b["yaw"])
    return float(((np.abs(c * x + s * y) <= b["l"] / 2) & (np.abs(-s * x + c * y) <= b["w"] / 2)).mean())


def _outside(b, p):
    """median distance of ground points from a footprint, 0 inside"""
    c, s = math.cos(b["yaw"]), math.sin(b["yaw"])
    a = np.abs((p - [b["x"], b["y"]]) @ np.array([[c, -s], [s, c]])) - [b["l"] / 2, b["w"] / 2]
    return float(np.median(np.hypot(*np.maximum(a, 0).T)))


def drift(poses, ref):
    """what 1 rad/m of heading drift does to each pose, seen from the pose number ref: F x 3 (x, y, yaw)"""
    P = np.asarray(poses, float)
    d = np.diff(P[:, :2], axis=0)
    e = np.concatenate([[0.0], np.cumsum(np.hypot(*d.T))])
    m = (e[1:] + e[:-1]) / 2
    out = np.zeros_like(P)
    out[1:, 0], out[1:, 1], out[:, 2] = np.cumsum(-m * d[:, 1]), np.cumsum(m * d[:, 0]), e
    a = out[:, 2] - out[ref, 2]                                            # turn everything back so that the pose ref does not move
    r = P[:, :2] - P[ref, :2]
    xy = out[:, :2] - out[ref, :2] - out[ref, 2] * np.stack([-r[:, 1], r[:, 0]], 1)
    return np.column_stack([xy, a])


def _moves(obs, poses, ref, budget):
    """each constant error at one standard deviation, as small motions of the cameras: list of (shift M x 3, turn M, lean M)"""
    fr, cam = np.array([x["frame"] for x in obs]), np.array([x["cam"] for x in obs])
    P, o3 = np.asarray(poses, float), np.zeros(len(obs))
    arm = np.array([x["pos"][:2] - x["chair"] for x in obs])
    out = []

    def motion(d):                                                         # d: x, y, yaw of the chair per mask
        out.append((np.column_stack([d[:, 0] - d[:, 2] * arm[:, 1], d[:, 1] + d[:, 2] * arm[:, 0], o3]), d[:, 2], o3))
    if budget["heading"] and len(P) > 1:
        motion(drift(P, ref)[fr] * budget["heading"])
    if budget["time"] and len(P) > 1:
        motion(np.gradient(P, axis=0)[fr] * budget["fps"] * budget["time"])
    if budget["pitch"]:
        out.append((np.zeros((len(obs), 3)), o3, o3 + budget["pitch"]))
    for c in np.unique(cam):
        on = (cam == c) * 1.0
        if budget["mount_yaw"]:
            out.append((np.zeros((len(obs), 3)), on * budget["mount_yaw"], o3))
        if budget["mount_xy"]:
            a, k = P[fr, 2], budget["mount_xy"] / math.sqrt(2) * on
            out.append((np.column_stack([k * np.cos(a), k * np.sin(a), o3]), o3, o3))
            out.append((np.column_stack([-k * np.sin(a), k * np.cos(a), o3]), o3, o3))
    return out


def _moved(pos, R, move, e=1.0):
    """cameras after a small motion: shift, turn about the vertical, lean about their own left axis"""
    d, a, b = move[0] * e, move[1] * e, move[2] * e
    T = np.zeros((len(a), 3, 3))
    T[:, 0, 0] = T[:, 1, 1] = np.cos(a)
    T[:, 1, 0], T[:, 0, 1], T[:, 2, 2] = np.sin(a), -np.sin(a), 1
    L = np.zeros((len(b), 3, 3))
    L[:, 0, 0] = L[:, 2, 2] = np.cos(b)
    L[:, 2, 0], L[:, 0, 2], L[:, 1, 1] = np.sin(b), -np.sin(b), 1
    return pos + d, T @ R @ L


def constant_errors(b, poses, ref, budget):
    """How the box moves with each constant error of the budget, for a chair that is at the pose number ref now: 7 x E.
    Their outer product is the part of the covariance that more frames do not shrink."""
    obs, RJ, Ai = b["lin"]
    C, G = stack(obs), []
    base = support(b["q"][None], C)[0][0]
    for mv in _moves(obs, poses, ref, budget):
        pos, R = _moved(C["pos"], C["R"], mv, 0.1)
        g = np.clip((support(b["q"][None], dict(C, pos=pos, R=R))[0][0] - base) / 0.1, -200, 200)
        G.append(-Ai @ np.einsum("mki,mk->i", RJ, g))
    return np.array(G).T.reshape(7, -1)


def distance(b, p):
    """from a point to the footprint of a box, 0 inside"""
    c, s = math.cos(b["yaw"]), math.sin(b["yaw"])
    d = np.asarray(p, float) - [b["x"], b["y"]]
    return math.hypot(max(abs(c * d[0] + s * d[1]) - b["l"] / 2, 0.0), max(abs(-s * d[0] + c * d[1]) - b["w"] / 2, 0.0))


def near_surface(b, contact, p, poses, ref, budget=NO_BUDGET, k=1.0):
    """The distance from the point p to the object that is safe to use, for a chair at the pose number ref.
    fit, contact: the two separate answers; sd, sd_contact: their standard deviations, the budget included;
    near: the nearer of the contact and of the fit less k standard deviations of its constant errors; differ: they contradict each other."""
    d0 = distance(b, p)
    g = np.zeros(7)
    for i, (n, e) in enumerate((("x", 0.01), ("y", 0.01), ("yaw", 0.01), ("l", 0.01 * b["l"]), ("w", 0.01 * b["w"]))):
        g[i] = (distance(dict(b, **{n: b[n] + e}), p) - distance(dict(b, **{n: b[n] - e}), p)) / 0.02
    lasting = float(np.linalg.norm(g @ constant_errors(b, poses, ref, budget)))
    out = dict(fit=d0, sd=math.sqrt(lasting ** 2 + float(g @ b["cov"] @ g)), lasting=lasting, contact=None, sd_contact=None, differ=False, near=max(0.0, d0 - k * lasting))
    if contact is None:
        return out
    d1 = distance(contact, p)
    obs = [x for x in b["lin"][0] if len(x["ground"])]
    var = 0.05 ** 2
    if obs:
        pos, R = np.array([x["pos"] for x in obs]), np.array([x["R"] for x in obs])
        a = np.array([np.median(x["ground"], 0) for x in obs])
        u = np.array([contact["x"], contact["y"]]) - p
        u = u / max(np.hypot(*u), 1e-6)
        ray = np.column_stack([a, np.zeros(len(a))]) - pos
        for mv in _moves(obs, poses, ref, budget):
            q, S = _moved(pos, R, mv, 0.1)
            r = np.einsum("mij,mj->mi", S, np.einsum("mji,mj->mi", R, ray))
            hit = q[:, :2] + r[:, :2] * (q[:, 2] / np.maximum(-r[:, 2], 0.02))[:, None]
            var += float(np.median((hit - a) @ u) / 0.1) ** 2
    out.update(contact=d1, sd_contact=math.sqrt(var), near=min(out["near"], d1))
    out["differ"] = abs(d0 - d1 - 0.09) > 0.10 + 2.0 * math.hypot(out["sd"], out["sd_contact"])
    return out


class Tracker:
    """Gives each mask to a track, by the outline its box predicts; before it has one, by the ground contact."""

    def __init__(self, views, o=None):
        self.views, self.o, self.tracks, self.frame = views, dict(DEFAULT, **(o or {})), [], -1
        self.merged, self.poses = 0, []

    def step(self, masks, pose):
        """masks: per view, the list from outlines(). -> per view, the track number of each mask (-1: none)"""
        o = self.o
        self.frame += 1
        self.poses.append(np.asarray(pose, float))
        obs = []
        for vi, (view, ms) in enumerate(zip(self.views, masks)):
            pos, R = camera(view, pose)
            for mi, m in enumerate(ms):
                if m["px"] >= o["min_pixels"]:
                    obs.append(dict(chair=np.asarray(pose[:2], float), cam=view.get("cam", vi), foot=m["foot"], h=m["h"], free=m["free"], view=view, vi=vi, mi=mi, pos=pos, R=R, frame=self.frame, ground=ground_points(m["foot"], view, pos, R, o["max_range"])))
        given = [[-1] * len(ms) for ms in masks]
        if not obs:
            return given
        C, h, free = stack(obs), np.array([x["h"] for x in obs]), np.array([x["free"] for x in obs])
        cost = np.full((len(self.tracks), len(obs)), np.inf)
        fitted = [t for t, T in enumerate(self.tracks) if T["box"] is not None]
        contact = [np.median(x["ground"], 0) if len(x["ground"]) else None for x in obs]
        if fitted:
            q = np.array([self.tracks[t]["box"]["q"] for t in fitted])
            s, front = support(q, C)
            r = s - h
            on = free | (r < 0)
            rms = np.sqrt((r * r * on).sum(2) / np.maximum(on.sum(2), 1))
            rng = np.maximum(np.hypot(q[:, None, 0] - C["pos"][None, :, 0], q[:, None, 1] - C["pos"][None, :, 1]), 0.3)
            sd = np.array([min(0.4, math.sqrt(max(np.linalg.eigvalsh(self.tracks[t]["box"]["cov"][:2, :2])[-1], 0))) for t in fitted])
            tol = 2.0 + C["f"] * (0.01 + (0.03 + 0.5 * sd[:, None]) / rng)
            z = rms / tol
            z[~front] = np.inf
            for m in np.nonzero(free.sum(1) < 3)[0]:                       # hardly an edge of its own (a wall): by its foot on the ground
                z[:, m] = np.inf
                if contact[m] is not None:
                    z[:, m] = o["gate"] * np.array([_outside(self.tracks[t]["box"], obs[m]["ground"]) for t in fitted]) / o["near_gate"]
            for a, t in enumerate(fitted):
                cost[t] = np.where(z[a] < o["gate"], z[a], np.inf)
            for m in range(len(obs)):                                      # one mask over two known objects: nobody's outline
                a = np.nonzero(front[:, m])[0]
                if len(a) < 2 or np.isfinite(cost[:, m]).any() and cost[:, m].min() < 0.5:
                    continue
                a = a[np.argsort(rng[a, m])][:8]
                inside = [i for i in a if (s[i, m] <= h[m] + 2 * tol[i, m]).all()]
                for i in inside:
                    for j in inside:
                        if i < j:
                            e = (np.maximum(s[i, m], s[j, m]) - h[m]) * free[m]
                            u = math.sqrt((e * e).sum() / max(free[m].sum(), 1)) / min(tol[i, m], tol[j, m])
                            if u < 1.0 and u < 0.5 * z[:, m].min():
                                obs[m]["merged"] = True
        for t, T in enumerate(self.tracks):
            if T["box"] is None:
                for m, c in enumerate(contact):
                    if c is not None:
                        d = math.hypot(*(c - T["at"]))
                        gate = o["near_gate"] * max(1.0, math.hypot(*(c - obs[m]["pos"][:2])) / 4.0)
                        if d < gate:
                            cost[t, m] = o["gate"] * d / gate
        taken = set()
        for m, x in enumerate(obs):
            if x.get("merged"):
                cost[:, m] = np.inf
                self.merged += 1
        while cost.size and np.isfinite(cost.min()):
            t, m = np.unravel_index(cost.argmin(), cost.shape)
            taken.add(m)
            self.tracks[t]["obs"].append(obs[m])
            given[obs[m]["vi"]][obs[m]["mi"]] = int(t)
            cost[:, m] = np.inf
            cost[t, [k for k, x in enumerate(obs) if x["vi"] == obs[m]["vi"]]] = np.inf
        for m, x in enumerate(obs):                                        # a new track needs its foot on the ground in view
            if m in taken or x.get("merged") or contact[m] is None:
                continue
            near = [t for t, T in enumerate(self.tracks) if T["obs"][-1]["frame"] == self.frame and T["box"] is None and T["obs"][-1]["vi"] != x["vi"] and math.hypot(*(T["at"] - contact[m])) < o["near_gate"]]
            if near:
                t = near[0]
                self.tracks[t]["obs"].append(x)
            else:
                t = len(self.tracks)
                self.tracks.append(dict(obs=[x], box=None, at=contact[m], next=0))
            given[x["vi"]][x["mi"]] = t
        for T in self.tracks:
            if T["obs"][-1]["frame"] != self.frame:
                continue
            c = [np.median(x["ground"], 0) for x in T["obs"][-4:] if len(x["ground"])]
            if c:
                T["at"] = np.median(c, 0)
            if self.frame >= T["next"] and len(T["obs"]) >= 2:
                T["box"] = fit(self._some(T["obs"]), o, T["box"]["q"] if T["box"] is not None and len(T["obs"]) > 12 else None)
                T["next"] = self.frame + (1 if len({x["frame"] for x in T["obs"]}) < o["refit"] else o["refit"])
        return given

    @staticmethod
    def _some(obs, most=60):
        return obs if len(obs) <= most else [obs[i] for i in np.linspace(0, len(obs) - 1, most).astype(int)]

    def finish(self):
        """-> the reported boxes; tracks of one object that broke apart are joined"""
        o, T = self.o, [dict(t, n=len({x["frame"] for x in t["obs"]}), ids=[i]) for i, t in enumerate(self.tracks)]
        for t in T:
            t["box"] = fit(self._some(t["obs"]), o) if len(t["obs"]) >= 2 else None
        T = sorted([t for t in T if t["box"] is not None], key=lambda t: -len(t["obs"]))
        out = []
        for t in T:
            for u in out:
                a, b = t["box"], u["box"]
                d = math.hypot(a["x"] - b["x"], a["y"] - b["y"])
                if d > 0.5 * (max(a["l"], a["w"]) + max(b["l"], b["w"])) + 0.3:
                    continue
                if self._together(t["obs"], u["obs"]):
                    continue
                both = fit(self._some(t["obs"] + u["obs"]), o)
                if both["cost"] < 1.3 * (a["cost"] + b["cost"]) + 20 or overlap(a, b) > 0.3 and both["red"] < 4.0:
                    u.update(obs=t["obs"] + u["obs"], box=both, n=len({x["frame"] for x in t["obs"] + u["obs"]}), ids=u["ids"] + t["ids"])
                    break
            else:
                out.append(t)
        res = []
        for t in out:
            if t["n"] < o["min_frames"]:
                continue
            b = t["box"]
            poor = b["red"] > o["poor"]                                    # not one box: several things under one mask, or a wrong track
            if poor:
                b = widen(b, t["obs"])
            sl, sw = b["l"] * math.sqrt(b["cov"][3, 3]), b["w"] * math.sqrt(b["cov"][4, 4])
            res.append(dict(b, poor=poor, contact=contact_box(t["obs"]), tracks=t["ids"], frames=t["n"], sd_l=sl, sd_w=sw, l_seen=sl < 0.3 * max(b["l"], 0.3), w_seen=sw < 0.3 * max(b["w"], 0.3),
                            yaw_seen=math.sqrt(b["cov"][2, 2]) < math.radians(15) and abs(b["l"] - b["w"]) > 0.1))
        return res

    @staticmethod
    def _together(a, b):
        """two masks of one image cannot be one object: are the tracks seen side by side in several images?"""
        A = {(x["frame"], x["vi"]) for x in a}
        return sum((x["frame"], x["vi"]) in A for x in b) >= 3


def contact_box(obs):
    """Baseline: the box round the ground contacts of a track's masks, no fit of the outline"""
    p = [x["ground"] for x in obs if len(x["ground"])]
    if not p:
        return None
    p = np.concatenate(p)
    m = np.median(p, 0)
    p = p[np.hypot(*(p - m).T) <= max(0.3, np.percentile(np.hypot(*(p - m).T), 90))]
    best = None
    for yaw in np.radians(np.arange(0, 90, 5)):
        c, s = math.cos(yaw), math.sin(yaw)
        a = p @ np.array([[c, -s], [s, c]])
        lo, hi = np.percentile(a, [10, 90], 0)
        if best is None or np.prod(hi - lo + 0.05) < best[0]:
            best = (np.prod(hi - lo + 0.05), yaw, lo, hi)
    _, yaw, lo, hi = best
    c, s = math.cos(yaw), math.sin(yaw)
    k = (lo + hi) / 2
    return dict(x=float(c * k[0] - s * k[1]), y=float(s * k[0] + c * k[1]), yaw=float(yaw), l=float(max(hi[0] - lo[0], 0.05)), w=float(max(hi[1] - lo[1], 0.05)))
