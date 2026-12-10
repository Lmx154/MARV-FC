#!/usr/bin/env python3
"""Explicit MPC table generator for the controls lab (crates/fw-flight/src/lab/empc_table.rs).

Per axis, the QP of LQI's augmented model (integral, angle, rate, lag) over a move-blocked horizon:
    J(v) = sum_{k<N} x_k' Q x_k + r u_k^2 + x_N' P x_N,   x_{k+1} = A x_k + B u_k,   u = M v,   |v_i| <= E
with Q, r the LQI Bryson weights, P the DARE solution, M the blocking [1, 7, 34] on the 1.25 ms model.
Condensed: J = v' H v + 2 v' F p + const, p = (integral, angle, rate error, lag) in the law's signs
(the model state is x = S p, S = diag(-1, -1, -1, 1)).

The mp-QP is solved by enumerating the 27 active sets of the three box-constrained moves, solving the KKT
system of each, and keeping the critical regions with a Chebyshev ball inside the parameter box. A binary
search tree over region facets locates p. Only the first move u0 = g' p + h is stored per region.

The rate-error half width R is the smallest candidate for which every region whose u0 is not +E (resp. -E)
has no interior in {e >= R} (resp. {e <= -R}) with the other parameters in their box, the rate unbounded:
then u0 is saturated beyond the box and clipping the rate to it changes nothing.

Inputs: the constants of crates/fw-flight/src/lab/lqr.rs and lqi.rs (parsed), and the torque envelope
(ENVELOPE_NM_BITS below: marv-card's build output is not reachable from here; tests/lab_empc.rs asserts it
equals lab::ctl::TORQUE_ENVELOPE_NM bit for bit).

The same QP feeds the Linear MPC table (crates/fw-flight/src/lab/lmpc_table.rs), solved online by FISTA with
constant momentum (Beck's V-FISTA for a strongly convex objective) in the Jacobi-scaled moves w = D^-1 v,
D = diag(H)^-1/2: f(w) = w' Hs w + 2 w' D F p, Hs = D H D, L = 2 max eig(Hs), mu = 2 min eig(Hs), step 1/L,
momentum (sqrt(L/mu) - 1) / (sqrt(L/mu) + 1). Stored per axis: the step's iteration matrix I - 2 Hs / L, the
drive -2 D F / L (p to the step's constant), the box E/D in w, D, the momentum, L, mu and the certificate
D_0 L/mu: one projected-gradient step T from w gives |u0(w) - u0*| <= D_0 (L/mu) |w - T(w)|_2. The iteration
count is ITERATIONS (at most ITERATIONS_MAX); tests/lab_lmpc.rs holds u0 within 1 % of E of the exact QP.

The LTV-MPC table (crates/fw-flight/src/lab/ltv_table.rs): the same QP for the COUPLED 3-axis model (12 states, the
gyroscopic term w x Jw linearised at the rates w, its Jacobian in the rate rows), condensed exactly in f64 at w = 0, +-2 rad/s
on each axis and on each pair of axes, and expanded to second order in w (10 terms: 1, w_i, w_i^2, w_i w_j), each term
pre-scaled into LMPC's Jacobi-scaled step (gain 2/L_axis times D): core 1 sums the terms at its current w. The step factor
1/(1 + c|w|) and the convexity floor are bounds fitted (margin 1.25) on the eigenvalues of the scaled Hessian over rates up to
LTV_RATES_MAX_RADS on a grid of radii and directions; tests/lab_ltvmpc.rs checks both, and the expansion, against an exact
f64 condensing.

Usage: tools/empc-gen.py          write the tables
       tools/empc-gen.py --check  regenerate and byte-compare with the tracked tables (exit 1 on a difference)
Exit 2 on a generator failure (a bound exceeded, an input not found).
"""

import sys

sys.dont_write_bytecode = True
import argparse
import decimal
import math
import os
import re
import struct

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LQR_RS = os.path.join(ROOT, "crates", "fw-flight", "src", "lab", "lqr.rs")
LQI_RS = os.path.join(ROOT, "crates", "fw-flight", "src", "lab", "lqi.rs")
TABLE_RS = os.path.join(ROOT, "crates", "fw-flight", "src", "lab", "empc_table.rs")
LMPC_RS = os.path.join(ROOT, "crates", "fw-flight", "src", "lab", "lmpc_table.rs")

ENVELOPE_NM_BITS = (1086953964, 1085796836, 1062252445)
BLOCKS = (1, 7, 34)
ANGLE_HALF_RAD = 2.0
RATE_CANDIDATES_RADS = (10.0, 15.0, 20.0, 25.0, 30.0, 40.0, 50.0, 60.0, 80.0, 100.0, 120.0, 150.0, 200.0, 300.0, 400.0)
TABLE_BYTES_MAX = 12 * 1024
BST_DEPTH_CAP = 12
CHEB_TOL = 1e-7
LP_EPS = 1e-11
LEAF = 0x80
ITERATIONS = 20
ITERATIONS_MAX = 40
LTV_RS = os.path.join(ROOT, "crates", "fw-flight", "src", "lab", "ltv_table.rs")
LTV_STEP_RADS = 2.0
LTV_RATES_MAX_RADS = 8.0
LTV_BOUND_MARGIN = 1.25
LTV_RADII_RADS = (0.125, 0.5, 2.0, 8.0)


def fail(msg):
    print(f"empc-gen: ERROR: {msg}", file=sys.stderr)
    sys.exit(2)


def f32(x):
    return struct.unpack("<f", struct.pack("<f", x))[0]


def f32_bits(bits):
    return struct.unpack("<f", struct.pack("<I", bits))[0]


def rust_f32(x):
    x = f32(x)
    if x == 0.0:
        return "0.0"
    for p in range(1, 10):
        s = "%.*e" % (p - 1, x)
        if f32(float(s)) == x:
            break
    mant, exp = s.split("e")
    exp = int(exp)
    if -5 <= exp < 16:
        s = format(decimal.Decimal(s), "f")
        return s if "." in s else s + ".0"
    if "." not in mant:
        mant += ".0"
    return f"{mant}e{exp}"


def parse_consts(path):
    try:
        with open(path, encoding="utf-8") as f:
            src = f.read()
    except OSError as e:
        fail(f"{path}: {e}")
    out = {}
    for m in re.finditer(r"pub const ([A-Z0-9_]+): f32 = ([0-9_.eE+-]+);", src):
        out[m.group(1)] = f32(float(m.group(2).replace("_", "")))
    for m in re.finditer(r"pub const ([A-Z0-9_]+): \[f32; 3\] = \[([0-9_.eE+\-, ]+)\];", src):
        vals = [v.strip() for v in m.group(2).split(",") if v.strip()]
        if len(vals) == 3:
            out[m.group(1)] = [f32(float(v.replace("_", ""))) for v in vals]
    return out


def need(table, name, path):
    if name not in table:
        fail(f"{path}: pub const {name} not found")
    return table[name]


def inputs():
    lqr = parse_consts(LQR_RS)
    lqi = parse_consts(LQI_RS)
    g = lambda n: need(lqr, n, LQR_RS)
    h = lambda n: need(lqi, n, LQI_RS)
    lag = f32(0.5 * f32(g("LAG_UP_MARV_TOML_S") + g("LAG_DOWN_MARV_TOML_S")))
    env = [f32_bits(b) for b in ENVELOPE_NM_BITS]
    share = h("INTEGRAL_TORQUE_SHARE_FRAC")
    axes = []
    for i in range(3):
        k_int, k_lag = h("K_INTEGRAL_NM_PER_RAD")[i], h("K_LAG_RATIO")[i]
        limit = f32(f32(f32(f32(1.0 + k_lag) * share) * env[i]) / k_int)
        axes.append({
            "inertia": g("INERTIA_MARV_TOML_CAD_NM_PER_RADS2")[i],
            "angle_to_rate": f32(g("K_ANGLE_NM_PER_RAD")[i] / g("K_RATE_NM_PER_RADS")[i]),
            "bryson": (0.5 * g("BRYSON_ANGLE_RAD")[i], g("BRYSON_ANGLE_RAD")[i], g("BRYSON_RATE_RADS")[i]),
            "bryson_torque": g("BRYSON_TORQUE_NM")[i],
            "envelope": env[i],
            "integral_limit": limit,
            "k_lqi": (k_int, h("K_ANGLE_NM_PER_RAD")[i], h("K_RATE_NM_PER_RADS")[i], k_lag),
        })
    return g("DESIGN_PERIOD_S"), lag, axes


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(len(b))) for j in range(len(b[0]))] for i in range(len(a))]


def transpose(a):
    return [list(r) for r in zip(*a)]


def solve(a, b):
    n = len(a)
    m = [list(a[i]) + list(b[i]) for i in range(n)]
    w = len(m[0])
    for c in range(n):
        piv = max(range(c, n), key=lambda r: abs(m[r][c]))
        if abs(m[piv][c]) < 1e-300:
            fail("singular system")
        m[c], m[piv] = m[piv], m[c]
        for r in range(n):
            if r != c:
                f = m[r][c] / m[c][c]
                if f:
                    for k in range(c, w):
                        m[r][k] -= f * m[c][k]
    return [[m[i][k] / m[i][i] for k in range(n, w)] for i in range(n)]


def expm(m):
    n = len(m)
    e = [[float(i == j) for j in range(n)] for i in range(n)]
    term = [row[:] for row in e]
    for k in range(1, 40):
        term = [[v / k for v in row] for row in mat_mul(term, m)]
        e = [[e[i][j] + term[i][j] for j in range(n)] for i in range(n)]
    return e


def augmented(inertia, lag_s, c, h_s):
    m = [[0.0] * 5 for _ in range(5)]
    m[0][1] = c * h_s
    m[0][2] = h_s
    m[1][2] = h_s
    m[2][3] = h_s / inertia
    m[3][3] = -h_s / lag_s
    m[3][4] = h_s / lag_s
    e = expm(m)
    return [row[:4] for row in e[:4]], [e[i][4] for i in range(4)]


def dare(a, b, q, r):
    n = 4
    p = [[q[i] if i == j else 0.0 for j in range(n)] for i in range(n)]
    for _ in range(1_000_000):
        pa = mat_mul(p, a)
        pb = [sum(p[i][k] * b[k] for k in range(n)) for i in range(n)]
        s = r + sum(b[i] * pb[i] for i in range(n))
        bpa = [sum(b[i] * pa[i][j] for i in range(n)) for j in range(n)]
        nxt = [[(q[i] if i == j else 0.0) + sum(a[k][i] * pa[k][j] for k in range(n)) - bpa[i] * bpa[j] / s for j in range(n)] for i in range(n)]
        change = max(abs(nxt[i][j] - p[i][j]) for i in range(n) for j in range(n))
        size = max(abs(nxt[i][j]) for i in range(n) for j in range(n))
        p = nxt
        if change <= 1e-15 * size:
            return p, [v / s for v in bpa]
    fail("the Riccati iteration did not converge")


def condensed(a, b, q, r, p, blocks):
    nv = len(blocks)
    owner = [j for j, n in enumerate(blocks) for _ in range(n)]
    steps = len(owner)
    w = [[0.0] * nv for _ in range(4)]
    phi = [[float(i == j) for j in range(4)] for i in range(4)]
    hess = [[r * blocks[i] if i == j else 0.0 for j in range(nv)] for i in range(nv)]
    lin = [[0.0] * 4 for _ in range(nv)]
    for k in range(steps):
        w = mat_mul(a, w)
        for i in range(4):
            w[i][owner[k]] += b[i]
        phi = mat_mul(a, phi)
        weight = [[q[i] if i == j else 0.0 for j in range(4)] for i in range(4)] if k + 1 < steps else p
        wt = mat_mul(transpose(w), weight)
        hk, fk = mat_mul(wt, w), mat_mul(wt, phi)
        for i in range(nv):
            for j in range(nv):
                hess[i][j] += hk[i][j]
            for j in range(4):
                lin[i][j] += fk[i][j]
    return hess, lin


def lp_max(c, rows, rhs):
    n, m = len(c), len(rows)
    d = [[rhs[i]] + [-v for v in rows[i]] for i in range(m)]
    nonb = list(range(n))
    basic = list(range(n, n + m))

    def pivot(dd, z, r, s):
        row = dd[r]
        a = row[s + 1]
        new = [-v / a for v in row]
        new[s + 1] = 1.0 / a
        dd[r] = new
        for i in range(len(dd)):
            if i != r:
                coef = dd[i][s + 1]
                if coef != 0.0:
                    di = dd[i]
                    di[s + 1] = 0.0
                    for k in range(len(di)):
                        di[k] += coef * new[k]
        coef = z[s + 1]
        if coef != 0.0:
            z[s + 1] = 0.0
            for k in range(len(z)):
                z[k] += coef * new[k]
        nonb[s], basic[r] = basic[r], nonb[s]

    def run(dd, z):
        for _ in range(10_000):
            enter = None
            for j in sorted(range(len(nonb)), key=lambda j: nonb[j]):
                if z[j + 1] > LP_EPS:
                    enter = j
                    break
            if enter is None:
                return True
            leave, best = None, None
            for i in range(len(dd)):
                a = dd[i][enter + 1]
                if a < -LP_EPS:
                    ratio = -dd[i][0] / a
                    if best is None or ratio < best - 1e-15 or (abs(ratio - best) <= 1e-15 and basic[i] < basic[leave]):
                        leave, best = i, ratio
            if leave is None:
                return False
            pivot(dd, z, leave, enter)
        fail("simplex did not terminate")

    if m and min(rhs) < 0.0:
        aux = n + m
        for row in d:
            row.append(1.0)
        nonb.append(aux)
        z = [0.0] * (n + 1) + [-1.0]
        r0 = min(range(m), key=lambda i: rhs[i])
        pivot(d, z, r0, n)
        run(d, z)
        if z[0] < -1e-9:
            return None
        if aux in basic:
            r = basic.index(aux)
            s = max(range(len(nonb)), key=lambda j: abs(d[r][j + 1]) if nonb[j] != aux else -1.0)
            pivot(d, z, r, s)
        col = nonb.index(aux)
        for row in d:
            del row[col + 1]
        del nonb[col]
    z = [0.0] * (len(nonb) + 1)
    for j, var in enumerate(nonb):
        if var < n:
            z[j + 1] += c[var]
    for i, var in enumerate(basic):
        if var < n and c[var] != 0.0:
            for k in range(len(z)):
                z[k] += c[var] * d[i][k]
    if not run(d, z):
        return float("inf")
    return z[0]


def chebyshev(cons, lo, hi):
    n = len(lo)
    rows, rhs = [], []
    for a, b in cons:
        norm = math.sqrt(sum(v * v for v in a))
        rows.append(list(a) + [norm])
        rhs.append(b - sum(a[j] * lo[j] for j in range(n)))
    for j in range(n):
        e = [0.0] * n
        e[j] = -1.0
        rows.append(e + [1.0])
        rhs.append(0.0)
        if hi[j] is not None:
            e = [0.0] * n
            e[j] = 1.0
            rows.append(e + [1.0])
            rhs.append(hi[j] - lo[j])
    best = lp_max([0.0] * n + [1.0], rows, rhs)
    return -1.0 if best is None else best


def unit_rows(cons):
    out = []
    for a, b in cons:
        norm = math.sqrt(sum(v * v for v in a))
        if norm < 1e-12:
            if b < -1e-12:
                return None
            continue
        out.append(([v / norm for v in a], b / norm))
    return out


def regions(hess, gn):
    found = []
    for code in range(27):
        sets = [(code // 3 ** i) % 3 for i in range(3)]
        free = [i for i in range(3) if sets[i] == 0]
        fixed = {i: (1.0 if sets[i] == 1 else -1.0) for i in range(3) if sets[i] != 0}
        kw = [[0.0] * 4 for _ in range(3)]
        cw = [0.0] * 3
        for i, val in fixed.items():
            cw[i] = val
        if free:
            hff = [[hess[i][j] for j in free] for i in free]
            rhs = [[-gn[i][k] for k in range(4)] + [-sum(hess[i][j] * fixed[j] for j in fixed)] for i in free]
            sol = solve(hff, rhs)
            for r, i in enumerate(free):
                kw[i] = sol[r][:4]
                cw[i] = sol[r][4]
        grad_k = [[sum(hess[i][j] * kw[j][k] for j in range(3)) + gn[i][k] for k in range(4)] for i in range(3)]
        grad_c = [sum(hess[i][j] * cw[j] for j in range(3)) for i in range(3)]
        cons = []
        for i in range(3):
            if sets[i] == 0:
                cons.append((kw[i], 1.0 - cw[i]))
                cons.append(([-v for v in kw[i]], 1.0 + cw[i]))
            elif sets[i] == 1:
                cons.append((grad_k[i], -grad_c[i]))
            else:
                cons.append(([-v for v in grad_k[i]], grad_c[i]))
        cons = unit_rows(cons)
        if cons is None:
            continue
        found.append({"active": sets, "kw": kw, "cw": cw, "cons": cons})
    return found


BOX_LO = [-1.0] * 4
BOX_HI = [1.0] * 4


def rate_saturates(all_regions):
    for reg in all_regions:
        sat = reg["active"][0]
        for sign, want in ((1.0, 1), (-1.0, 2)):
            if sat == want:
                continue
            lo = [-1.0, -1.0, 1.0, -1.0]
            hi = [1.0, 1.0, None, 1.0]
            cons = reg["cons"]
            if sign < 0:
                cons = [([a[0], a[1], -a[2], a[3]], b) for a, b in cons]
            if chebyshev(cons, lo, hi) > CHEB_TOL:
                return False
    return True


def canonical(a, b):
    k = next(i for i, v in enumerate(a) if abs(v) > 1e-12)
    if a[k] < 0:
        a, b = [-v for v in a], -b
    return tuple(a), b


def facets(regs):
    seen = []
    for reg in regs:
        for a, b in reg["cons"]:
            ca, cb = canonical(a, b)
            if not any(max(abs(x - y) for x, y in zip(ca, sa)) < 1e-9 and abs(cb - sb) < 1e-9 for sa, sb in seen):
                seen.append((ca, cb))
    return seen


def build_tree(regs):
    planes = facets(regs)
    nodes = []

    def meets(r, node_cons, extra):
        return chebyshev(regs[r]["cons"] + node_cons + [extra], BOX_LO, BOX_HI) > CHEB_TOL

    def grow(cands, node_cons, depth):
        if len(cands) == 1:
            return LEAF | cands[0], depth
        if depth >= BST_DEPTH_CAP:
            fail(f"tree deeper than {BST_DEPTH_CAP}")
        best = None
        for a, b in planes:
            lo = [r for r in cands if meets(r, node_cons, (list(a), b))]
            if not lo:
                continue
            hi = [r for r in cands if meets(r, node_cons, ([-v for v in a], -b))]
            if not hi:
                continue
            if len(lo) == len(cands) and len(hi) == len(cands):
                continue
            score = (max(len(lo), len(hi)), len(lo) + len(hi))
            if best is None or score < best[0]:
                best = (score, a, b, lo, hi)
        if best is None:
            fail(f"no facet splits the regions {cands}")
        _, a, b, lo, hi = best
        index = len(nodes)
        nodes.append(None)
        left, dl = grow(lo, node_cons + [(list(a), b)], depth + 1)
        right, dr = grow(hi, node_cons + [([-v for v in a], -b)], depth + 1)
        nodes[index] = (a, b, left, right)
        return index, max(dl, dr)

    root, depth = grow(list(range(len(regs))), [], 0)
    return root, nodes, depth


def closed_loop_decays(a, b, k):
    m = [[a[i][j] - b[i] * k[j] for j in range(4)] for i in range(4)]
    for _ in range(14):
        m = mat_mul(m, m)
    return max(abs(v) for row in m for v in row) < 1e-6


def axis_table(h_s, lag_s, ax, blocks):
    a, b = augmented(ax["inertia"], lag_s, ax["angle_to_rate"], h_s)
    q = [1.0 / v ** 2 for v in ax["bryson"]] + [0.0]
    r = 1.0 / ax["bryson_torque"] ** 2
    p, k_lqr = dare(a, b, q, r)
    hess, lin_x = condensed(a, b, q, r, p, blocks)
    sign = [-1.0, -1.0, -1.0, 1.0]
    lin = [[lin_x[i][j] * sign[j] for j in range(4)] for i in range(len(blocks))]
    term = [[p[i][j] * sign[i] * sign[j] for j in range(4)] for i in range(4)]
    return a, b, p, k_lqr, hess, lin, term


def eig_sym(m):
    n = len(m)
    a = [row[:] for row in m]
    for _ in range(100):
        off = max(abs(a[i][j]) for i in range(n) for j in range(n) if i != j)
        if off <= 1e-15 * max(abs(a[i][i]) for i in range(n)):
            return sorted(a[i][i] for i in range(n))
        for p in range(n):
            for q in range(p + 1, n):
                if a[p][q] == 0.0:
                    continue
                th = 0.5 * math.atan2(2.0 * a[p][q], a[q][q] - a[p][p])
                c, s = math.cos(th), math.sin(th)
                for k in range(n):
                    a[k][p], a[k][q] = c * a[k][p] - s * a[k][q], s * a[k][p] + c * a[k][q]
                for k in range(n):
                    a[p][k], a[q][k] = c * a[p][k] - s * a[q][k], s * a[p][k] + c * a[q][k]
    fail("the Jacobi eigenvalue iteration did not converge")


def fista_axis(hess, lin, half, env):
    n = len(hess)
    d = [1.0 / math.sqrt(hess[i][i]) for i in range(n)]
    hs = [[d[i] * hess[i][j] * d[j] for j in range(n)] for i in range(n)]
    ev = eig_sym(hs)
    if ev[0] <= 0.0:
        fail(f"the scaled Hessian is not positive definite: {ev}")
    lip, mu = 2.0 * ev[-1], 2.0 * ev[0]
    root = math.sqrt(lip / mu)
    return {
        "box": half,
        "drive": [[-2.0 * d[i] * lin[i][j] / lip for j in range(4)] for i in range(n)],
        "iterate": [[float(i == j) - 2.0 * hs[i][j] / lip for j in range(n)] for i in range(n)],
        "bound": [env / d[i] for i in range(n)],
        "scale": d,
        "momentum": (root - 1.0) / (root + 1.0),
        "lip": lip,
        "mu": mu,
        "certify": d[0] * lip / mu,
        "env": env,
    }


def generate():
    h_s, lag_s, axes = inputs()
    out_axes = []
    for n, ax in enumerate(axes):
        a, b, p, k_lqr, hess, lin, term = axis_table(h_s, lag_s, ax, BLOCKS)
        if [f32(v) for v in k_lqr] != list(ax["k_lqi"]):
            fail(f"axis {n}: the DARE gain {k_lqr} is not lqi.rs's {ax['k_lqi']}")
        unc = solve(hess, lin)
        k_mpc = [unc[0][j] * s for j, s in enumerate((-1.0, -1.0, -1.0, 1.0))]
        if not closed_loop_decays(a, b, k_mpc):
            fail(f"axis {n}: the unconstrained first-move loop does not decay")
        env = ax["envelope"]
        chosen = None
        for rate in RATE_CANDIDATES_RADS:
            half = [ax["integral_limit"], ANGLE_HALF_RAD, rate, env]
            gn = [[lin[i][j] * half[j] / env for j in range(4)] for i in range(3)]
            every = regions(hess, gn)
            if rate_saturates(every):
                chosen = (half, every)
                break
        if chosen is None:
            fail(f"axis {n}: u0 is not saturated beyond any candidate rate box")
        half, every = chosen
        kept = [reg for reg in every if chebyshev(reg["cons"], BOX_LO, BOX_HI) > CHEB_TOL]
        if len(kept) > 27:
            fail(f"axis {n}: {len(kept)} regions")
        root, nodes, depth = build_tree(kept)
        if len(nodes) >= LEAF:
            fail(f"axis {n}: {len(nodes)} tree nodes")
        planes = [[a_s[j] / half[j] for j in range(4)] + [b_s] for a_s, b_s, _, _ in nodes]
        nexts = [(l, r_) for _, _, l, r_ in nodes]
        gains = []
        for reg in kept:
            if reg["active"][0] == 1:
                gains.append([0.0, 0.0, 0.0, 0.0, env])
            elif reg["active"][0] == 2:
                gains.append([0.0, 0.0, 0.0, 0.0, -env])
            else:
                gains.append([env * reg["kw"][0][j] / half[j] for j in range(4)] + [env * reg["cw"][0]])
        out_axes.append({
            "root": root, "half": half, "planes": planes, "next": nexts, "gains": gains,
            "active": [reg["active"] for reg in kept], "hess": hess, "lin": lin, "term": term,
            "env": env, "depth": depth, "lmpc": fista_axis(hess, lin, half, env),
        })
    return out_axes


def table_bytes(ax):
    return 1 + 16 + 22 * len(ax["planes"]) + 23 * len(ax["gains"]) + 36 + 48 + 64 + 4


def arr(vals):
    return "[" + ", ".join(rust_f32(v) for v in vals) + "]"


def emit(out_axes):
    depth = max(ax["depth"] for ax in out_axes)
    total = sum(table_bytes(ax) for ax in out_axes)
    if total > TABLE_BYTES_MAX:
        fail(f"the 3-axis table is {total} B, more than {TABLE_BYTES_MAX} B")
    lines = ["use super::empc::AxisTable;", ""]
    lines.append(f"pub const BLOCKS: [usize; 3] = [{', '.join(str(b) for b in BLOCKS)}];")
    lines.append("")
    lines.append(f"pub const BST_DEPTH_MAX: usize = {depth};")
    lines.append("")
    lines.append(f"pub const TABLE_BYTES: usize = {total};")
    lines.append("")
    lines.append("pub const TABLES: [AxisTable; 3] = [")
    for ax in out_axes:
        lines.append("    AxisTable {")
        lines.append(f"        root: {ax['root']},")
        lines.append(f"        box_any: {arr(ax['half'])},")
        lines.append("        plane_any: &[")
        for pl in ax["planes"]:
            lines.append(f"            {arr(pl)},")
        lines.append("        ],")
        lines.append("        next: &[")
        for l, r in ax["next"]:
            lines.append(f"            [{l}, {r}],")
        lines.append("        ],")
        lines.append("        gain_any: &[")
        for g in ax["gains"]:
            lines.append(f"            {arr(g)},")
        lines.append("        ],")
        lines.append("        active: &[")
        for s in ax["active"]:
            lines.append(f"            [{s[0]}, {s[1]}, {s[2]}],")
        lines.append("        ],")
        lines.append("        hessian_any: [")
        for row in ax["hess"]:
            lines.append(f"            {arr(row)},")
        lines.append("        ],")
        lines.append("        linear_any: [")
        for row in ax["lin"]:
            lines.append(f"            {arr(row)},")
        lines.append("        ],")
        lines.append("        terminal_any: [")
        for row in ax["term"]:
            lines.append(f"            {arr(row)},")
        lines.append("        ],")
        lines.append(f"        envelope_nm: {rust_f32(ax['env'])},")
        lines.append("    },")
    lines.append("];")
    return "\n".join(lines) + "\n"


def emit_lmpc(out_axes):
    if not 1 <= ITERATIONS <= ITERATIONS_MAX:
        fail(f"ITERATIONS {ITERATIONS} is not in 1..={ITERATIONS_MAX}")
    lines = ["use super::lmpc::LmpcAxis;", ""]
    lines.append(f"pub const ITERATIONS: usize = {ITERATIONS};")
    lines.append("")
    lines.append(f"pub const ITERATIONS_MAX: usize = {ITERATIONS_MAX};")
    lines.append("")
    lines.append("pub const TABLES: [LmpcAxis; 3] = [")
    for ax in out_axes:
        m = ax["lmpc"]
        lines.append("    LmpcAxis {")
        lines.append(f"        box_any: {arr(m['box'])},")
        lines.append("        drive_any: [")
        for row in m["drive"]:
            lines.append(f"            {arr(row)},")
        lines.append("        ],")
        lines.append("        iterate_any: [")
        for row in m["iterate"]:
            lines.append(f"            {arr(row)},")
        lines.append("        ],")
        lines.append(f"        bound_any: {arr(m['bound'])},")
        lines.append(f"        scale_any: {arr(m['scale'])},")
        lines.append(f"        momentum_ratio: {rust_f32(m['momentum'])},")
        lines.append(f"        lipschitz_any: {rust_f32(m['lip'])},")
        lines.append(f"        convexity_any: {rust_f32(m['mu'])},")
        lines.append(f"        certify_any: {rust_f32(m['certify'])},")
        lines.append(f"        envelope_nm: {rust_f32(m['env'])},")
        lines.append("    },")
    lines.append("];")
    return "\n".join(lines) + "\n"


def coupled_qp(h_s, lag_s, axes, terms, w):
    j = [ax["inertia"] for ax in axes]
    p, q, r = w
    g = [[0.0, (j[2] - j[1]) * r, (j[2] - j[1]) * q],
         [(j[0] - j[2]) * r, 0.0, (j[0] - j[2]) * p],
         [(j[1] - j[0]) * q, (j[1] - j[0]) * p, 0.0]]
    m = [[0.0] * 18 for _ in range(18)]
    for a, ax in enumerate(axes):
        i = 4 * a
        m[i][i + 1] = ax["angle_to_rate"] * h_s
        m[i][i + 2] = h_s
        m[i + 1][i + 2] = h_s
        for b in range(3):
            m[i + 2][4 * b + 2] = -g[a][b] / j[a] * h_s
        m[i + 2][i + 3] = -h_s / j[a]
        m[i + 2][15 + a] = -h_s / j[a]
        m[i + 3][i + 3] = -h_s / lag_s
        m[i + 3][12 + a] = h_s / lag_s
    e = expm(m)
    q_w = [[1.0 / v ** 2 for v in ax["bryson"]] + [0.0] for ax in axes]
    x = [[1.0 if c == 9 + i else 0.0 for c in range(24)] for i in range(12)]
    hess = [[0.0] * 9 for _ in range(9)]
    lin = [[0.0] * 15 for _ in range(9)]
    for a, ax in enumerate(axes):
        for jb, n in enumerate(BLOCKS):
            hess[3 * a + jb][3 * a + jb] = n / ax["bryson_torque"] ** 2
    owner = [jb for jb, n in enumerate(BLOCKS) for _ in range(n)]
    steps = len(owner)
    for k in range(steps):
        nxt = [[sum(e[i][l] * x[l][c] for l in range(12) if e[i][l] != 0.0) for c in range(24)] for i in range(12)]
        for i in range(12):
            for b in range(3):
                nxt[i][3 * b + owner[k]] += e[i][12 + b]
                nxt[i][21 + b] += e[i][15 + b]
        x = nxt
        wx = [[0.0] * 24 for _ in range(12)]
        for a in range(3):
            for s in range(4):
                for c in range(24):
                    if k + 1 < steps:
                        wx[4 * a + s][c] = q_w[a][s] * x[4 * a + s][c]
                    else:
                        wx[4 * a + s][c] = sum(terms[a][s][t] * x[4 * a + t][c] for t in range(4))
        for rr in range(9):
            for c in range(24):
                v = sum(x[i][rr] * wx[i][c] for i in range(12))
                if c < 9:
                    hess[rr][c] += v
                else:
                    lin[rr][c - 9] += v
    return hess, lin


LTV_TERMS = ((), (0,), (1,), (2,), (0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2))


def eig_sym_loose(m):
    n = len(m)
    a = [row[:] for row in m]
    for _ in range(200):
        off = max(abs(a[i][j]) for i in range(n) for j in range(n) if i != j)
        if off <= 1e-12 * max(abs(a[i][i]) for i in range(n)):
            return sorted(a[i][i] for i in range(n))
        for p in range(n):
            for q in range(p + 1, n):
                if a[p][q] == 0.0:
                    continue
                th = 0.5 * math.atan2(2.0 * a[p][q], a[q][q] - a[p][p])
                c, s = math.cos(th), math.sin(th)
                for k in range(n):
                    a[k][p], a[k][q] = c * a[k][p] - s * a[k][q], s * a[k][p] + c * a[k][q]
                for k in range(n):
                    a[p][k], a[q][k] = c * a[p][k] - s * a[q][k], s * a[p][k] + c * a[q][k]
    fail("the 9 x 9 Jacobi eigenvalue iteration did not converge")


def ltv_generate(out_axes):
    h_s, lag_s, axes = inputs()
    terms = [ax["term"] for ax in out_axes]
    d = LTV_STEP_RADS

    def at(w):
        return coupled_qp(h_s, lag_s, axes, terms, w)

    def lin_comb(pairs):
        h = [[sum(c * pr[0][i][j] for c, pr in pairs) for j in range(9)] for i in range(9)]
        f = [[sum(c * pr[1][i][j] for c, pr in pairs) for j in range(15)] for i in range(9)]
        return h, f

    base = at((0.0, 0.0, 0.0))
    first, square = [], []
    for i in range(3):
        wp = [0.0] * 3
        wp[i] = d
        plus, minus = at(tuple(wp)), at(tuple(-v for v in wp))
        first.append(lin_comb([(0.5 / d, plus), (-0.5 / d, minus)]))
        square.append(lin_comb([(0.5 / d ** 2, plus), (0.5 / d ** 2, minus), (-1.0 / d ** 2, base)]))
    cross = []
    for i, k in ((0, 1), (0, 2), (1, 2)):
        wp = [0.0] * 3
        wp[i] = d
        wp[k] = d
        plus, minus = at(tuple(wp)), at(tuple(-v for v in wp))
        cross.append(lin_comb([(0.5 / d ** 2, plus), (0.5 / d ** 2, minus), (-1.0 / d ** 2, base),
                               (-1.0, square[i]), (-1.0, square[k])]))
    coeffs = [base] + first + square + cross
    scale = [ax["lmpc"]["scale"][jb] for ax in out_axes for jb in range(3)]
    gain = [2.0 / ax["lmpc"]["lip"] for ax in out_axes for _ in range(3)]
    iterate = [[[gain[i] * scale[i] * h[i][j] * scale[j] for j in range(9)] for i in range(9)] for h, _ in coeffs]
    drive = [[[gain[i] * scale[i] * f[i][j] for j in range(15)] for i in range(9)] for _, f in coeffs]

    def metric(w):
        mono = [1.0] + [w[t[0]] if len(t) == 1 else w[t[0]] * w[t[1]] for t in LTV_TERMS[1:]]
        h = [[sum(c * hh[0][i][j] for c, hh in zip(mono, coeffs)) for j in range(9)] for i in range(9)]
        root = [math.sqrt(gain[i]) * scale[i] for i in range(9)]
        return eig_sym_loose([[root[i] * h[i][j] * root[j] for j in range(9)] for i in range(9)])

    ev0 = metric((0.0, 0.0, 0.0))
    grow, loss = 0.0, 0.0
    unit = (-1.0, -0.5, 0.0, 0.5, 1.0)
    for w in ((r * a, r * b, r * c) for r in LTV_RADII_RADS for a in unit for b in unit for c in unit):
        n2 = math.sqrt(sum(v * v for v in w))
        if n2 == 0.0:
            continue
        ev = metric(w)
        grow = max(grow, (ev[-1] - ev0[-1]) / n2)
        loss = max(loss, (ev0[0] - ev[0]) / n2)
    grow *= LTV_BOUND_MARGIN
    loss *= LTV_BOUND_MARGIN
    floor = ev0[0] - loss * math.sqrt(3.0) * LTV_RATES_MAX_RADS
    if floor <= 0.0:
        fail(f"the convexity bound reaches {floor} inside the rate box")
    widest = max(math.sqrt(1.0 / g) for g in gain)
    certify = [scale[3 * a] * math.sqrt(gain[3 * a]) * widest for a in range(3)]
    return {"iterate": iterate, "drive": drive, "grow": grow, "loss": loss, "convexity": ev0[0], "top": ev0[-1],
            "certify": certify, "floor": floor}


def emit_ltv(ltv):
    lines = ["use super::ltv::{AXES, EXPANSION_TERMS, MOVES, PARAMS};", ""]
    lines.append(f"pub const EXPANSION_STEP_RADS: f32 = {rust_f32(LTV_STEP_RADS)};")
    lines.append("")
    lines.append(f"pub const RATES_LIN_MAX_RADS: f32 = {rust_f32(LTV_RATES_MAX_RADS)};")
    lines.append("")
    lines.append(f"pub const STEP_GROWTH_ANY: f32 = {rust_f32(ltv['grow'])};")
    lines.append("")
    lines.append(f"pub const CONVEXITY_ANY: f32 = {rust_f32(ltv['convexity'])};")
    lines.append("")
    lines.append(f"pub const CONVEXITY_LOSS_ANY: f32 = {rust_f32(ltv['loss'])};")
    lines.append("")
    lines.append(f"pub const CERTIFY_BASE_ANY: [f32; AXES] = {arr(ltv['certify'])};")
    lines.append("")
    lines.append("pub const ITERATE_ANY: [[[f32; MOVES]; MOVES]; EXPANSION_TERMS] = [")
    for mat in ltv["iterate"]:
        lines.append("    [")
        for row in mat:
            lines.append(f"        {arr(row)},")
        lines.append("    ],")
    lines.append("];")
    lines.append("")
    lines.append("pub const DRIVE_ANY: [[[f32; PARAMS]; MOVES]; EXPANSION_TERMS] = [")
    for mat in ltv["drive"]:
        lines.append("    [")
        for row in mat:
            lines.append(f"        {arr(row)},")
        lines.append("    ],")
    lines.append("];")
    return "\n".join(lines) + "\n"


def main():
    ap = argparse.ArgumentParser(description="Generate the Explicit and Linear MPC tables of the controls lab.")
    ap.add_argument("--check", action="store_true", help="regenerate and byte-compare with the tracked tables")
    args = ap.parse_args()
    out_axes = generate()
    text = emit(out_axes)
    lmpc_text = emit_lmpc(out_axes)
    ltv = ltv_generate(out_axes)
    ltv_text = emit_ltv(ltv)
    ltv_summary = (f"step growth {ltv['grow']:.4g} per rad/s, convexity {ltv['convexity']:.4g} losing {ltv['loss']:.4g} "
                   f"per rad/s (floor {ltv['floor']:.4g}), top {ltv['top']:.6f}")
    lmpc_summary = "; ".join(
        f"axis {n}: L/mu {ax['lmpc']['lip'] / ax['lmpc']['mu']:.3f}, momentum {ax['lmpc']['momentum']:.4f}"
        for n, ax in enumerate(out_axes))
    summary = "; ".join(
        f"axis {n}: {len(ax['gains'])} regions, {len(ax['planes'])} nodes, depth {ax['depth']}, rate box {ax['half'][2]:g} rad/s"
        for n, ax in enumerate(out_axes))
    total = sum(table_bytes(ax) for ax in out_axes)
    if args.check:
        for path, want in ((TABLE_RS, text), (LMPC_RS, lmpc_text), (LTV_RS, ltv_text)):
            try:
                with open(path, encoding="utf-8") as f:
                    have = f.read()
            except OSError as e:
                print(f"empc-gen: FAIL: {path}: {e}")
                return 1
            if have != want:
                print(f"empc-gen: FAIL: {os.path.relpath(path, ROOT)} differs from the generator's output: run tools/empc-gen.py")
                return 1
        print(f"empc-gen: table matches ({total} B; {summary})")
        print(f"empc-gen: lmpc table matches ({ITERATIONS} iterations; {lmpc_summary})")
        print(f"empc-gen: ltv table matches ({ltv_summary})")
        return 0
    with open(TABLE_RS, "w", encoding="utf-8") as f:
        f.write(text)
    print(f"empc-gen: wrote {os.path.relpath(TABLE_RS, ROOT)} ({total} B; {summary})")
    with open(LMPC_RS, "w", encoding="utf-8") as f:
        f.write(lmpc_text)
    print(f"empc-gen: wrote {os.path.relpath(LMPC_RS, ROOT)} ({ITERATIONS} iterations; {lmpc_summary})")
    with open(LTV_RS, "w", encoding="utf-8") as f:
        f.write(ltv_text)
    print(f"empc-gen: wrote {os.path.relpath(LTV_RS, ROOT)} ({ltv_summary})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
