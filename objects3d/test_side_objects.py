"""python3 -m unittest discover -s objects3d      (numpy only)"""
import math
import unittest

import numpy as np

import side_objects as F


def view(yaw=90.0, pitch=-15.0, z=0.7, f=161.0, w=384, h=288):
    a, b = math.radians(yaw), math.radians(pitch)
    cy, sy, cp, sp = math.cos(a), math.sin(a), math.cos(b), math.sin(b)
    return dict(pos=np.array([0, 0, z]), R=np.array([[cy * cp, -sy, -cy * sp], [sy * cp, cy, -sy * sp], [sp, 0, cp]]), f=f, w=w, h=h)


def box(x, y, yaw=0.0, l=1.0, w=0.4, h=1.0):
    return np.array([x, y, yaw, math.log(l), math.log(w), math.log(h), 0.0])


def mask(q, v, pose, num=1, label=None):
    """an independent drawing: pixels inside every half-plane of the convex hull of the projected corners"""
    pos, R = F.camera(v, pose)
    e = (F.corners(q[None])[0] - pos) @ R
    label = np.zeros((v["h"], v["w"]), np.uint8) if label is None else label
    if (e[:, 0] < 0.05).any():
        return label
    p = np.stack([v["w"] / 2 - v["f"] * e[:, 1] / e[:, 0], v["h"] / 2 - v["f"] * e[:, 2] / e[:, 0]], 1)
    a = np.arange(120) * math.pi / 60
    n = np.stack([np.cos(a), np.sin(a)], 1)
    (u0, v0), (u1, v1) = np.clip(p.min(0).astype(int), 0, [v["w"], v["h"]]), np.clip(p.max(0).astype(int) + 1, 0, [v["w"], v["h"]])
    U, V = np.meshgrid(np.arange(u0, u1) + 0.5, np.arange(v0, v1) + 0.5)
    label[v0:v1, u0:u1][(np.stack([U, V], -1) @ n.T <= (p @ n.T).max(0)).all(-1)] = num
    return label


def drive(objs, xs, v=None):
    v = v or view()
    T = F.Tracker([v])
    for x in xs:
        lab = np.zeros((v["h"], v["w"]), np.uint8)
        for i, q in enumerate(objs):
            mask(q, v, (x, 0, 0), i + 1, lab)
        T.step([F.outlines(lab, v)], (x, 0.0, 0.0))
    return T, T.finish()


class Outline(unittest.TestCase):
    def test_support_of_a_rectangle(self):
        lab = np.zeros((40, 60), np.uint8)
        lab[10:20, 15:45] = 3
        m, = F.outlines(lab, view(w=60, h=40))
        self.assertTrue(m["free"].all())
        np.testing.assert_allclose(m["h"][[0, 4, 8, 12]], [45, 20, -15, -10])
        self.assertTrue((m["foot"][:, 1] == 20).all())

    def test_the_border_cuts_only_its_own_edge(self):
        lab = np.zeros((40, 60), np.uint8)
        lab[10:20, 0:30] = 1
        m, = F.outlines(lab, view(w=60, h=40))
        self.assertEqual((m["free"][0], m["free"][8]), (True, False))

    def test_the_nearer_mask_keeps_the_shared_edge(self):
        lab = np.zeros((40, 60), np.uint8)
        lab[10:20, 10:30], lab[10:30, 30:40] = 1, 2                         # 2 reaches lower: nearer
        a, b = F.outlines(lab, view(w=60, h=40))
        self.assertEqual((a["free"][0], a["free"][8], b["free"][8]), (False, True, True))


class Fit(unittest.TestCase):
    def test_a_box_from_a_pass(self):
        q = box(0.3, 2.5, 0.4)
        b, = drive([q], np.arange(-2, 2.6, 0.2))[1]
        self.assertLess(math.hypot(b["x"] - 0.3, b["y"] - 2.5), 0.03)
        self.assertLess(max(abs(max(b["l"], b["w"]) - 1.0), abs(min(b["l"], b["w"]) - 0.4), abs(b["h"] - 1.0)), 0.06)
        self.assertFalse(b["poor"])

    def test_the_ground_gives_range_while_standing(self):
        _, bs = drive([box(0.0, 3.0, 0.0, 0.3, 0.3)], [0.0] * 6)
        self.assertLess(abs(bs[0]["y"] - bs[0]["w"] / 2 - 2.85), 0.15)      # the near side, from one place

    def test_an_unseen_depth_is_said_to_be_unseen(self):
        b, = drive([box(0.0, 3.0, 0.0, 1.0, 0.8, 1.6)], [0.0] * 6)[1]       # taller than the camera: only its front shows
        deep = "w" if abs(math.sin(b["yaw"])) < 0.7 else "l"
        self.assertFalse(b[deep + "_seen"])

    def test_a_post_has_no_yaw(self):
        b, = drive([box(0.0, 2.5, 0.0, 0.12, 0.12, 2.0)], np.arange(-2, 2.1, 0.2))[1]
        self.assertFalse(b["yaw_seen"])

    def test_a_cut_edge_only_says_at_least(self):
        v = view()
        q = box(0.0, 1.0, 0.0, 4.0, 0.4, 1.0)                               # wider than the image
        T, bs = drive([q], np.arange(-0.4, 0.5, 0.1), v)
        self.assertGreater(max(bs[0]["l"], bs[0]["w"]), 2.0)                # not shrunk to what the image shows


class Tracks(unittest.TestCase):
    def test_touching_neighbours_stay_two(self):
        _, bs = drive([box(-0.5, 2.5, 0.0, 1.0, 0.4, 1.0), box(0.52, 2.5, 0.0, 1.0, 0.4, 0.6)], np.arange(-2, 2.1, 0.2))
        self.assertEqual(len(bs), 2)

    def test_a_near_post_passing_a_far_box_keeps_its_name(self):
        objs, v = [box(0.0, 1.5, 0.0, 0.12, 0.12, 1.5), box(0.2, 4.0, 0.0, 1.0, 0.5, 1.0)], view()
        T = F.Tracker([v])
        names = {1: [], 2: []}
        for x in np.arange(-2, 2.1, 0.2):
            lab = np.zeros((v["h"], v["w"]), np.uint8)
            mask(objs[1], v, (x, 0, 0), 2, lab)
            mask(objs[0], v, (x, 0, 0), 1, lab)
            ms = F.outlines(lab, v)
            for m, k in zip(ms, T.step([ms], (x, 0.0, 0.0))[0]):
                names[m["id"]].append(k)
        self.assertEqual(len({k for k in names[1] if k >= 0}), 1)
        self.assertFalse({k for k in names[1] if k >= 0} & {k for k in names[2] if k >= 0})
        self.assertEqual(len(T.finish()), 2)

    def test_two_things_in_one_mask_are_flagged(self):
        v, T = view(), None
        T = F.Tracker([v])
        for x in np.arange(-2, 2.1, 0.2):
            lab = mask(box(-0.8, 2.5, 0.0, 1.5, 0.5, 0.4), v, (x, 0, 0), 1)
            mask(box(0.1, 2.5, 0.0, 0.2, 0.2, 2.2), v, (x, 0, 0), 1, lab)
            T.step([F.outlines(lab, v)], (x, 0.0, 0.0))
        self.assertTrue(all(b["poor"] for b in T.finish()))

    def test_nothing_in_nothing_out(self):
        T = F.Tracker([view()])
        self.assertEqual((T.step([[]], (0, 0, 0)), T.finish()), ([[]], []))


class ConstantErrors(unittest.TestCase):
    BUDGET = dict(heading=math.radians(1) / 5, mount_yaw=math.radians(1), mount_xy=0.02, pitch=math.radians(1), time=0.05, roll=math.radians(1), yaw_all=math.radians(1), fps=5.0)

    def test_drift_as_seen_from_now(self):
        P = np.column_stack([np.arange(11) * 0.2, np.zeros(11), np.zeros(11)])
        d = F.drift(P, 10)
        np.testing.assert_allclose(d[10], 0, atol=1e-12)
        self.assertAlmostEqual(d[0, 2], -2.0)                               # 2 m of driving: the first heading is 2 rad per rad/m behind
        self.assertAlmostEqual(d[0, 1], 2.0)                                # and its place 2 m back swings to the side: s^2/2

    def test_a_turned_camera_moves_the_box_as_predicted(self):
        q, v, e = box(0.3, 2.5, 0.4), view(), math.radians(0.5)
        turned = dict(v, R=np.array([[math.cos(e), -math.sin(e), 0], [math.sin(e), math.cos(e), 0], [0, 0, 1]]) @ v["R"])
        T = [F.Tracker([v]), F.Tracker([turned])]
        for x in np.arange(-2, 2.1, 0.2):
            ms = F.outlines(mask(q, v, (x, 0, 0)), v)
            for t in T:
                t.step([ms], (x, 0.0, 0.0))
        a, b = (t.finish()[0] for t in T)
        G = F.constant_errors(a, T[0].poses, 10, dict(F.NO_BUDGET, mount_yaw=e, fps=5.0))
        np.testing.assert_allclose(G[:2, 0], [b["x"] - a["x"], b["y"] - a["y"]], atol=0.01)

    def test_more_frames_do_not_shrink_them(self):
        sd = []
        for n in (11, 41):
            T, (b,) = drive([box(0.0, 2.5, 0.0, 0.5, 0.4)], np.linspace(-1.5, 1.5, n))
            G = F.constant_errors(b, T.poses, n // 2, dict(F.NO_BUDGET, mount_yaw=math.radians(1), fps=5.0))
            sd.append((np.linalg.norm(G[:2]), math.sqrt(np.trace(b["cov"][:2, :2]))))
        self.assertLess(abs(sd[1][0] / sd[0][0] - 1), 0.25)
        self.assertLess(sd[1][1], 0.75 * sd[0][1])

    def test_the_safe_distance(self):
        T, (b,) = drive([box(0.0, 2.5, 0.0, 0.5, 0.4)], np.arange(-2, 2.1, 0.2))
        a = F.near_surface(b, b["contact"], [0, 0], T.poses, 10)
        c = F.near_surface(b, b["contact"], [0, 0], T.poses, 10, self.BUDGET)
        self.assertEqual(a["near"], min(a["fit_not_for_clearance"], a["contact"]))
        self.assertLessEqual(c["near"], a["near"])
        self.assertGreater(c["fit_sd"], a["fit_sd"])
        self.assertAlmostEqual(a["fit_not_for_clearance"], 2.3, delta=0.05)
        self.assertLess(F.near_surface(b, None, [0, 0], T.poses, 10, self.BUDGET)["near"], a["fit_not_for_clearance"])

    def check(self, key, e, turned, q, xs, atol):
        """the box refitted through wrong cameras against the predicted move"""
        v = view()
        T = [F.Tracker([v]), F.Tracker([dict(v, **turned(v, e))])]
        for x in xs:
            ms = F.outlines(mask(q, v, (x, 0, 0)), v)
            for t in T:
                t.step([ms], (x, 0.0, 0.0))
        a, b = (t.finish()[0] for t in T)
        G = F.constant_errors(a, T[0].poses, len(xs) // 2, dict(F.NO_BUDGET, fps=5.0, **{key: e}))
        np.testing.assert_allclose(G[:2, 0], [b["x"] - a["x"], b["y"] - a["y"]], atol=atol)
        return G

    def test_roll_and_common_yaw_move_the_box_as_predicted(self):
        def roll(v, e):
            return dict(R=v["R"] @ np.array([[1, 0, 0], [0, math.cos(e), -math.sin(e)], [0, math.sin(e), math.cos(e)]]))

        def yaw(v, e):
            return dict(R=np.array([[math.cos(e), -math.sin(e), 0], [math.sin(e), math.cos(e), 0], [0, 0, 1]]) @ v["R"])
        q = box(0.3, 2.5, 0.4)
        self.check("roll", math.radians(0.5), roll, q, np.arange(-1.0, 2.1, 0.2), 0.015)
        self.check("yaw_all", math.radians(0.5), yaw, q, np.arange(-2, 2.1, 0.2), 0.01)


if __name__ == "__main__":
    unittest.main()
