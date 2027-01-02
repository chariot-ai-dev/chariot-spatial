#!/usr/bin/env python3
"""course_reference.py COCKPIT > course_reference.txt: what chariot-workbench cockpit/course.py says about made walks; course_test.cc compares.
A line "w wheels seen x y", then for each measurement "x y dt  mu0..3  x y vx vy"."""
import math, sys
import numpy as np
sys.path.insert(0, sys.argv[1])
from course import Course

for k, (change, wheels, v) in enumerate([(None, 0, 1.2), ("left", 0, 1.2), ("right", 0, 0.9), ("stops", 0, 1.3), ("left", 1, 3.0), ("stops", 1, 2.0), (None, 0, 0.0)]):
    rng = np.random.default_rng(k); p = np.zeros(2); h = 0.4 * k; u = v * np.array([math.cos(h), math.sin(h)]); seen = 0.07; t = 0.0
    c = Course(*p, wheels=bool(wheels), seen=seen)
    print("w", wheels, seen, 0.0, 0.0)
    for i in range(45):
        dt = float(rng.choice([0.0667, 0.1, 0.05, 0.2])); t += dt
        if t > 2.5 and change:
            e = {"left": 1, "right": -1}.get(change, 0)
            to = np.zeros(2) if change == "stops" else u + 0.5 * e * np.array([-u[1], u[0]]) / v
            p = p + to * dt
        else:
            p = p + u * dt
        m = p + rng.normal(0, 0.05, 2)
        c.see(*m, dt)
        print(" ".join(f"{float(q):.9g}" for q in (*m, dt, *c.mu, *c.at)))
