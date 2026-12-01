"""Where a recording really started on the course map.

The recorded odometry path, in the frame of its first pose, is moved and
turned (x, y, theta) until its DN3 point is closest to the course centreline
(least squares). That pose is where the robot was put down for the recording;
the twin starts there for a like-for-like replay.
"""
import math
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
import path_error as pe   # noqa: E402

DN3_MM = 41.5
COURSE = np.loadtxt(ROOT / "bench/path_reproduction/course_a4x6/course_centreline.csv",
                    delimiter=",", skiprows=1)[:, 1:3]
TREE = cKDTree(COURSE)


def fit(recording, flag="signal"):
    """(x mm, y mm, theta deg) of the run's start on the map, and the
    centreline rms (mm) at the nominal start and at the fitted one.
    flag: "signal" for a follower run, "driving" for a replay."""
    d = pe.load(Path(recording))
    a, b = pe.section(d, flag)
    x, y, t = d["x_mm"][a:b], d["y_mm"][a:b], d["theta_rad"][a:b]
    c, s = math.cos(t[0]), math.sin(t[0])
    lx, ly = c * (x - x[0]) + s * (y - y[0]), -s * (x - x[0]) + c * (y - y[0])
    lt = t - t[0]

    def residual(p):
        ox, oy, oth = p
        co, so = math.cos(oth), math.sin(oth)
        th = lt + oth
        px = ox + co * lx - so * ly + DN3_MM * np.cos(th)
        py = oy + so * lx + co * ly + DN3_MM * np.sin(th)
        _, i = TREE.query(np.c_[px, py])
        dx, dy = COURSE[i, 0] - px, COURSE[i, 1] - py
        return -np.sin(th) * dx + np.cos(th) * dy

    rms = lambda v: float(np.sqrt(np.mean(v ** 2)))
    f = least_squares(residual, [0.0, 0.0, 0.0])
    return (f.x[0], f.x[1], math.degrees(f.x[2])), rms(residual([0, 0, 0])), rms(f.fun)
