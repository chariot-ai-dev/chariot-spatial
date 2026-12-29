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


if __name__ == "__main__":
    unittest.main()
