import csv, math, numpy as np
from scipy.optimize import least_squares
L = "/data/robotic-science-systems/SLAMDunk/logs/"
N = 358.3; R0, B0 = 16.26, 84.43
wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi
pairs = {"acw_02": "213348", "acw_03": "214022", "acw_04": "214337", "acw_05": "214639", "acw_06": "214849",
         "cw_02": "220014", "cw_03": "220239", "cw_04": "220526", "cw_05": "220737", "cw_06": "220923"}
# (front, back) marks per run, start marks per direction
marks = {"acw_02": ((-2,-38),(6,58)), "acw_03": ((0,-45),(9,51)), "acw_04": ((-6,-38),(2,56)),
         "acw_05": ((0,-29),(7,65)), "acw_06": ((-4,-32),(8,63)),
         "cw_02": ((6,58),(-2,-38)), "cw_03": ((2,48),(-2,-49)), "cw_04": ((0,55),(-4,-40)),
         "cw_05": ((9,61),(-1,-36)), "cw_06": ((0,52),(-2,-43))}
starts = {"acw": ((0,-47),(0,50)), "cw": ((0,50),(0,-47))}

runs = []
for name, stamp in pairs.items():
    o = list(csv.DictReader(open(L + f"odom_rectangle/{name}.csv")))
    t0, t1 = float(o[0]["t_ms"]), float(o[-1]["t_ms"])
    rows = [r for r in csv.DictReader(open(L + f"run_20261119_{stamp}.csv")) if t0 <= float(r["t_ms"]) <= t1]
    el = np.array([float(r["enc_left"]) for r in rows]); er = np.array([float(r["enc_right"]) for r in rows])
    logged = [float(o[0][k]) for k in ("x_mm", "y_mm", "theta_rad")], [float(o[-1][k]) for k in ("x_mm", "y_mm", "theta_rad")]
    runs.append({"name": name, "dl": np.diff(el), "dr": np.diff(er), "logged": logged})

def odom(run, rl, rr, b):
    """closure (fwd, left, dtheta) in the start frame, firmware Euler integration"""
    sl = run["dl"] * 2 * np.pi * rl / N; sr = run["dr"] * 2 * np.pi * rr / N
    d = (sl + sr) / 2; th = np.concatenate([[0], np.cumsum((sr - sl) / b)])
    return np.array([np.sum(d * np.cos(th[:-1])), np.sum(d * np.sin(th[:-1])), th[-1]])

def pose(front, back):
    (fx, fy), (bx, by) = front, back
    return np.array([(fx + bx) / 2, (fy + by) / 2, math.atan2(fy - by, fx - bx)])

def real(name, noise=None):
    d = name.split("_")[0]
    pts = np.array([*starts[d], *marks[name]], float)
    if noise is not None: pts = pts + noise
    s, e = pose(pts[0], pts[1]), pose(pts[2], pts[3])
    c, sn = math.cos(s[2]), math.sin(s[2]); dx, dy = e[0] - s[0], e[1] - s[1]
    return np.array([c * dx + sn * dy, -sn * dx + c * dy, wrap(e[2] - s[2])])

# check the re-integration against the robot's own odometry
for r in runs:
    (x0, y0, a0), (x1, y1, a1) = r["logged"]
    c, s = math.cos(a0), math.sin(a0)
    lg = np.array([c * (x1 - x0) + s * (y1 - y0), -s * (x1 - x0) + c * (y1 - y0), a1 - a0])
    mine = odom(r, R0, R0, B0)
    assert np.allclose(lg[:2], mine[:2], atol=0.5) and abs(lg[2] - mine[2]) < 1e-3, (r["name"], lg, mine)
print("re-integration matches the robot's odometry on all 10 runs")

SIG_P, SIG_H = 1.0, 2 / 97   # weights: about what +-1 mm marks give
def resid(p, reals):
    k, b = p                      # k: right radius / left radius, mean radius kept at R0
    rl, rr = 2 * R0 / (1 + k), 2 * R0 * k / (1 + k)
    out = []
    for r, re in zip(runs, reals):
        o = odom(r, rl, rr, b); e = re - o; e[2] = wrap(e[2])
        out += [e[0] / SIG_P, e[1] / SIG_P, e[2] / SIG_H]
    return np.array(out)

def fit(reals):
    return least_squares(resid, [1.0, B0], args=(reals,), x_scale=[1e-3, 0.1]).x

def table(p, reals, label):
    k, b = p; rl, rr = 2 * R0 / (1 + k), 2 * R0 * k / (1 + k)
    E = []
    for r, re in zip(runs, reals):
        e = re - odom(r, rl, rr, b); e[2] = wrap(e[2]); E.append([r["name"][:3].rstrip("_"), *e])
    print(label, f"rL {rl:.3f} rR {rr:.3f} B {b:.2f}")
    for d in ("acw", "cw"):
        a = np.array([e[1:] for e in E if e[0] == d], float)
        print(f"   {d:3s} error fwd {a[:,0].mean():+5.1f}±{a[:,0].std(ddof=1):.1f}  left {a[:,1].mean():+5.1f}±{a[:,1].std(ddof=1):.1f} mm  heading {np.degrees(a[:,2]).mean():+5.2f}±{np.degrees(a[:,2]).std(ddof=1):.2f} deg")
    a = np.array([e[1:] for e in E], float)
    print(f"   all rms: position {np.sqrt((a[:,0]**2 + a[:,1]**2).mean()):.1f} mm, heading {np.degrees(np.sqrt((a[:,2]**2).mean())):.2f} deg")

reals = [real(r["name"]) for r in runs]
table([1.0, B0], reals, "now:   ")
best = fit(reals)
table(best, reals, "fitted:")

# leave one run out: fit on 9, predict the 10th
loo = []
for i in range(len(runs)):
    keep = [j for j in range(len(runs)) if j != i]
    sub = runs[:]; 
    saved = list(runs); runs[:] = [saved[j] for j in keep]
    p = fit([reals[j] for j in keep]); runs[:] = saved
    k, b = p; rl, rr = 2 * R0 / (1 + k), 2 * R0 * k / (1 + k)
    e = reals[i] - odom(runs[i], rl, rr, b); e[2] = wrap(e[2])
    e0 = reals[i] - odom(runs[i], R0, R0, B0); e0[2] = wrap(e0[2])
    loo.append([np.hypot(*e0[:2]), abs(np.degrees(e0[2])), np.hypot(*e[:2]), abs(np.degrees(e[2]))])
loo = np.array(loo)
print(f"leave-one-out, held-out run: position {loo[:,0].mean():.1f} -> {loo[:,2].mean():.1f} mm, heading {loo[:,1].mean():.2f} -> {loo[:,3].mean():.2f} deg (mean abs)")

# marking error: every mark coordinate (start and end, each run placed separately) off by up to +-1 mm
rng = np.random.default_rng(1)
draws = []
for _ in range(400):
    rr_ = [real(r["name"], rng.uniform(-1, 1, (4, 2))) for r in runs]
    draws.append(fit(rr_))
draws = np.array(draws)
k, b = draws.T; rl, rr = 2 * R0 / (1 + k), 2 * R0 * k / (1 + k)
for nm, v in (("rL", rl), ("rR", rr), ("rR/rL %", 100 * (k - 1)), ("B", b)):
    lo, hi = np.percentile(v, [2.5, 97.5])
    print(f"   {nm:8s} {np.median(v):8.3f}  95% range {lo:8.3f} .. {hi:8.3f}")

print("start marks off by up to +-1 mm the same way for every run, end marks +-1 mm each:")
def real2(name, start_noise, end_noise):
    d = name.split("_")[0]
    sp = np.array(starts[d], float)
    # same two physical points both ways round: acw (front, back) = cw (back, front)
    sp = sp + (start_noise if d == "acw" else start_noise[::-1])
    ep = np.array(marks[name], float) + end_noise
    s, e = pose(*sp), pose(*ep)
    c, sn = math.cos(s[2]), math.sin(s[2]); dx, dy = e[0] - s[0], e[1] - s[1]
    return np.array([c * dx + sn * dy, -sn * dx + c * dy, wrap(e[2] - s[2])])
draws = []
for _ in range(400):
    sn_ = rng.uniform(-1, 1, (2, 2))
    draws.append(fit([real2(r["name"], sn_, rng.uniform(-1, 1, (2, 2))) for r in runs]))
draws = np.array(draws)
k, b = draws.T; rl, rr = 2 * R0 / (1 + k), 2 * R0 * k / (1 + k)
for nm, v in (("rL", rl), ("rR", rr), ("rR/rL %", 100 * (k - 1)), ("B", b)):
    lo, hi = np.percentile(v, [2.5, 97.5])
    print(f"   {nm:8s} {np.median(v):8.3f}  95% range {lo:8.3f} .. {hi:8.3f}")
