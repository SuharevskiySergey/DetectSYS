"""Подбор нагрузок половины корпуса (м, с, кН, кН·м). Запуск вне UE.

Параметр 0 — с верха на стену, 1 — со стены на низ. Второй аргумент —
каталог для численного решения. При отрыве и захвате скорости непрерывны,
а ускорения и реакции рассчитываются с обеих сторон границы.
"""

import json
import math
import sys
from pathlib import Path
import numpy as np
import casadi as c
from math import pi

if len(sys.argv) != 3 or sys.argv[1] not in ("0", "1"):
    raise SystemExit("python swing_edge.py 0|1 <каталог решения>")
folder = Path(sys.argv[2])
folder.mkdir(exist_ok=True, parents=True)
wall = int(sys.argv[1])
args = dict(order=7, posspin=1, cone=0.22)
if wall:
    args.update(
        steps="36,19,15,10,27",
        early=155,
        width=1.04,
        last=84,
        imp=0.18,
        energy=0.145,
        balance=1.1,
        start=36,
        cluster=0.32,
        smooth=2.5,
        spin=0.225,
        fast=0.14,
        near=1.46,
        back=1.62,
        rw=0.78,
        direct=0.9,
        rad=0.24,
        angle=0.09,
        interval=0.0004,
    )
    args.update({"in": 0.04, "out": 0.03})
else:
    args.update(
        steps="32,20,18,16,34",
        early=151,
        end=1.25,
        back=1.75,
        open=54,
        imp=0.46,
        energy=0.55,
        depth=1.75,
        hw=0.52,
        col=2400,
        tall=1.2,
        balance=1.45,
        start=46,
        gate=50.15,
        finish=103,
        cluster=0.595,
        smooth=1.2,
        rad=0.5,
        spin=0.15,
        side=0.42,
        angle=0.075,
        direct=0.09,
        interval=0.001,
    )
    args.update({"in": 0.06, "out": 0.028})


def p(name, x):
    return float(args.get(name, x))


def cross(a, b):
    return a[0] * b[1] - a[1] * b[0]


def perp(a):
    return cat(-a[1], a[0], 0.0)


def sq(x):
    return c.sumsqr(x)


def eq(a, b):
    o.subject_to(a == b)


def gt(a, b):
    o.subject_to(a >= b)


def bound(x, a, b):
    o.subject_to(o.bounded(a, x, b))


cat = c.vertcat
o = c.Opti()
V = o.variable
set0 = o.set_initial
R = 0.27537853240966797
L = R * math.sqrt(2)
H = 0.0696
deg = pi / 180
g = cat(9.8, 0.0, 0.0) if wall else cat(0.0, 9.8, 0.0)
inset = p("inset", 0.16)
depth = p("depth", 1.55)
back = p("back", 1.62 if wall else 1.82)
side = p("side", 0.56)
rw = p("rw", 0.73)
hw = p("hw", 0.65)
tip = cat(-inset, -H, side)
rear = cat(-back, -H, rw)
hook = cat(H, depth, hw)
times = [2.85, 1.52, 0.72, 0.4, 1.4] if wall else [1.95, 0.73, 0.49, 0.45, 1.35]
steps = [int(z) for z in args.get("steps", "26,12,10,8,19").split(",")]
marks = np.cumsum([0] + steps).tolist()
_, A, B, C, D, E = marks
if wall:
    A, B = B, A
C = int(p("seat", C))
D = int(p("catch", D))
dt = V(5)
bound(dt, 0.19, 3.8)
set0(dt, times)
gt(p("duration", 9.0), c.sum1(dt))
gt(p("gap", 2.8), dt[1] + dt[2] + dt[3])
duration = [0] + [
    dt[i] / n * (1 + p("cluster", 0.83) * ((2 * j + 1) / n - 1) if i == 4 else 1)
    for i, n in enumerate(steps)
    for j in range(n)
]
pos = V(3, E + 1)
vel = V(3, E + 1)
acc = V(3, E + 1)
other = V(3, 2)


def interp(x):
    return np.interp(np.arange(E + 1), marks, x)


th0 = interp([0, 64, 83, 121, 155, 180] if wall else [0, 47, 66, 95, 155, 180]) * deg
r0 = interp([1.25, 0.72, 0.79, 1.02, 1.03, 1.29])
set0(pos[0, :], r0 * np.cos(th0 - 135 * deg) - inset)
set0(pos[1, :], r0 * np.sin(th0 - 135 * deg))
set0(pos[2, :], th0)
set0(vel[2, :], interp([0, 0.55, 0.98, 1.53, 2.0, 0]))
eq(pos[2, 0], 0.0)
eq(pos[2, -1], pi)
bound(pos[2, A], deg * p("release", 38), deg * p("last", 88 if wall else 69))
bound(pos[2, B], deg * p("open", 60), deg * 104)
bound(pos[2, D], deg * p("early", 151), deg * 162)
bound(vel[2, 1:-1], 0.0, 4.85)
gt(vel[2, min(A, B) : D + 1], p("spin", 0.24))
gt(vel[2, D + 1 : -1], p("taper", 0.78) * (pi - pos[2, D + 1 : -1]))
for i, vs in [(0, p("in", 0.015)), (E, p("out", 0.015))]:
    eq(vel[:, i], cat(vs, vs, 0.0))
    eq(acc[:, i], 0.0)
bound(-pos[1, 0], 0.82, p("height", 0.97))
bound(pos[1, -1], 0.82, p("end", 1.02))

# После отрыва — только к новой грани. У стены гравитация уже
# разгоняет вдоль хода, вынос принимающих кистей предшествует отрыву.
gt(vel[1, A:D+1], 0.02 if wall else 0.01)
if wall:
    gt(vel[2, A], 0.93)
    gt(vel[0, A], 0.62)
    gt(vel[2, A:C+1], 0.8 * vel[2, A])
    gt(1.1, dt[2])
else:
    gt(vel[2, A], 0.81)
    gt(vel[0, A], 0.78)
    gt(vel[2, A:D+1], 0.59 * vel[2, A])
    gt(vel[0, A:C+1], 0.51 * vel[0, A])
    gt(1.4, dt[1] + dt[2])


def integrate(X, Y, U, x, y, u, h):
    eq(y, Y + h * (U + u) * 0.5)
    eq(x, X + h * Y + h * h * (U * 2.0 + u) / 6)


def free(start, end, first, last, bow):
    count = end - start + 1
    P, U, W = [V(3, count) for j in range(3)]
    t = np.linspace(0.0, 1.0, count)[None, :]
    set0(P, np.outer(first, 1.0 - t) + np.outer(last, t) + np.outer(bow, t * (1.0 - t) * 4.0))
    for j in range(1, count):
        integrate(P[:, j - 1], U[:, j - 1], W[:, j - 1], P[:, j], U[:, j], W[:, j], duration[start + j])
    return P, U, W


tr = free(A, C, [-back, -H, rw], [0.2, -0.93, R], [0, -0.26, 0.22])
th = free(B, D, [0.45, -0.65, R], [H, depth, hw], [0.3, 0.0, 0.16])
F = int(p("start", min(A, B) + 2))
G = int(p("finish", E - 3))
if "balance" in args:
    tb = free(F, G, [-0.17, -1.0, R], [1.1, 0.95, R], [0.85, -0.25, 0.38])
    gt(pos[2, F], p("gate", 52) * deg)
push = V(2, A + 1)
catch = V(2, E - D + 1)
eq(push[:, -1], 0.01 * g[:2])
eq(catch[:, 0], 0.01 * g[:2])
set0(push[1, :], np.linspace(1.4 if wall else -1.4, 0.0, A + 1))
set0(catch[0, :], np.linspace(0.0, -1.36, E - D + 1))
hook_damper = V(1, E - D + 1)
bound(hook_damper, 0.0, p("shock", 16.0))
eq(hook_damper[-1], 0.0)
pivot_damper = V(1, E + 1)
bound(pivot_damper, 0.0, 7.0)
eq(pivot_damper[0], 0.0)
eq(pivot_damper[-1], 0.0)
rate = V()
bound(rate, 0.1, 3.5)
set0(rate, 3.5)
extra = V()
bound(extra, 0.0, 5.0)
err = V()
bound(err, 0.0, 0.1)
cost = (
    8.0 * rate
    + 65.0 * extra
    + p("col", 2000) * err
    + 0.52 * c.sum1(dt)
    + 0.001 * (pos[2, A] / deg - 48) ** 2
    + 0.003 * (pos[2, B] / deg - 88) ** 2
    + 0.005 * (pos[2, D] / deg - 159) ** 2
)


def limit(f, d):
    lever = c.sqrt(sq(c.cross(f, d)) / (1.0e-7 + sq(f)) + 1.0e-10)
    gt(4.80 + extra, c.sqrt(sq(f) + 1.0e-7) + 1.964 * lever)


def load(f, old, h):
    global cost
    gt((rate * h) ** 2, sq(f - old))
    cost += 0.003 * sq((f - old) / h)


def align(dx, radial, bal=False):
    if "angle" in args:
        d = c.sqrt(sq(dx) + 1.0e-10) - 0.00001
        gt(c.dot(dx, radial), p("angle", 0.12) * d)
        cost_pad = p("cone", 0.22)
        gt(c.dot(dx, radial), cost_pad * d / (1.0 + (d / 0.17) ** 2))
    gt(c.dot(dx, radial), p("alignbal", 0.12) * sq(dx) if bal else p("align", 0.018) * sq(dx))


def hand(i, tr, l, r, X, U, W, fixed, isRear):
    global cost
    j = i - l
    P, V, A = (k[:, j] for k in tr)
    if i in (l, r):
        if (i == r) == isRear:
            eq(P, X)
            eq(V, U)
            eq(A, W)
        else:
            eq(P, fixed)
            eq(V, 0.0)
            eq(A, 0.0)
    else:
        dx = P - X
        bound(P[2], R, 1.27)
        gt(2.11**2, sq(dx))
        align(dx, X - x)
        weight = c.sin(pi * j / (r - l)) ** 2
        if isRear:
            # В момент освобождения скорость кисти нулевая, гнездо
            # ещё уходит от неё. После разгона хорда только сокращается:
            # d|P-X|²/dt = 2 (P-X)·(V-U). У гнезда совпадают и ускорения.
            if j >= (3 if wall else 4):
                gt(-c.dot(dx, V - U), 0.05 * sq(dx))
            gt(V[0], 0.0)
            cost += 0.00001 * sq(A - tr[2][:, j-1])
            gt(-P[1], H + 0.18 * weight)
            gt(P[2], R + 0.17 * weight)
            cost += 0.09 * sq(dx)
            if i <= l + 1:
                gt(-P[1] - H, 0.45 * c.fabs(P[0] + back))
        else:
            gt(P[0], H + 0.19 * weight)
            gt(P[2], R + 0.18 * weight)
            gt(depth + 0.06, P[1])
            if "near" in args:
                gt(p("near", 1.05), P[0])
                gt(V[1], -0.35)
                cost += 0.05 * sq(P[0] - H)
            if "chase" in args:
                gt(p("chase", 1.3), V[0])
                gt(p("rise", 1.5), -V[1])
            cost += 0.038 * sq(P - hook)
            if i >= r - 2:
                gt(P[0] - H, 0.5 * c.fabs(P[1] - depth))
        cost += p("smooth", 1.0) * (0.002 * sq(V) + 0.00005 * sq(A))
        if "direct" in args:
            cost += p("direct", 0.1) * c.sqrt(sq(V) + 0.0001) * duration[i]
            gt(p("reach", 2.11) ** 2, sq(dx))
    return P, V, 0.01 * (g - A)


rows = []
controls = []
analysis = []
work = imp = stop = spin = angular_impulse = 0.0
for i in range(E + 1):
    h = duration[i]
    if i and "order" not in args:
        integrate(pos[:, i - 1], vel[:, i - 1], prior, pos[:, i], vel[:, i], acc[:, i], h)
    x = cat(pos[:2, i], 0.0)
    v = cat(vel[:2, i], 0.0)
    a = pos[2, i]
    w = vel[2, i]
    n = cat(c.cos(a - 135 * deg), c.sin(a - 135 * deg), 0.0)
    b = perp(n)
    r = x + cat(inset, 0.0, 0.0)
    gap = c.dot(r, b)
    gt(err, gap)
    gt(err, -gap)
    cost += 1000.0 * gap**2 + 0.015 * sq(r)
    gt(p("width", 1.25), x[0])
    gt(c.fmax(0.0, x[0]) ** 2 + c.fmin(0.0, x[1]) ** 2, p("room", 0.635) ** 2)
    if i <= A and i:
        gt(v[0], 0.012)
    if "rad" in args:
        cost += p("rad", 2.0) * sq(c.dot(n, v)) * h
    if i >= D and i < E:
        gt(v[1], 0.009)
    if "tall" in args:
        gt(p("tall", 1.05), -x[1])
    if "fast" in args and i > D and i < E:
        gt(w, p("fast", 0.16) * (1.0 - (i - D) / (E - D)))
    for t in range(2 if i in (A, D) else 1):
        prior = acc[:, i] if not t else other[:, int(i == D)]
        u = cat(prior[:2], 0.0)
        dw = prior[2]

        def root(Ra):
            return (x + Ra + cat(0.0, 0.0, R), v + w * perp(Ra), u + dw * perp(Ra) - w * w * Ra)

        pr, pv, pa = root(-L * n)
        rr, rv, ra = root(-L * b)
        hr, hv, ha = root(L * b)
        sr, sv, sa = root(L * n)
        old = i < A or i == A and not t
        new = i > D or i == D and t
        if old:
            rx, ru, fr = rear, cat(0.0, 0.0, 0.0), cat(push[:, i], 0.0)
        elif i <= C:
            rx, ru, fr = hand(i, tr, A, C, rr, rv, ra, rear, True)
        else:
            rx, ru, fr = rr, rv, 0.01 * (g - ra)
        if new:
            hx, hu, fh = hook, cat(0.0, 0.0, 0.0), cat(catch[:, i - D], 0.0)
        elif i >= B:
            hx, hu, fh = hand(i, th, B, D, hr, hv, ha, hook, False)
        else:
            hx, hu, fh = hr, hv, 0.01 * (g - ha)
        fs = 0.01 * (g - sa)
        sx, su = sr, sv
        if "balance" in args and F <= i <= G:
            sx, su, sw = [z[:, i - F] for z in tb]
            fs = 0.01 * (g - sw)
            if i == F or i == G:
                eq(sx, sr)
                eq(su, sv)
                eq(sw, sa)
            else:
                delta = sx - sr
                gt(sx[2], R + 0.12 * c.sin(pi * (i - F) / (G - F)) ** 2)
                align(delta, sr - x, True)
                gt(p("balance", 1.2) ** 2, sq(delta))
                gt(sx[0], x[0] - 0.55)
                gt(c.fmax(0.0, sx[0]) ** 2 + c.fmin(0.0, sx[1]) ** 2, 0.13**2)
                cost += 0.09 * sq(delta) + p("smooth", 1.0) * (0.001 * sq(su) + 0.00001 * sq(sw))
                if "direct" in args:
                    cost += p("direct", 0.1) * c.sqrt(sq(su) + 0.0001) * h
            limit(fs, sx - sr)
        drag = cat(0.0, 0.0, 0.0)
        if new:
            axis = (hr - hx) / c.norm_2(hr - hx)
            drag = axis * hook_damper[i - D]
            gt(p("drag", 8.0) * c.fmax(0.0, -c.dot(axis, hv)), hook_damper[i - D])
            if "margin" in args:
                gt(p("drag", 8.0) * c.fmax(0.0, -c.dot(axis, hv) - p("margin", 0.04)), hook_damper[i - D])
            cost += 0.006 * sq(drag)
        along = (pr - tip) / c.norm_2(pr - tip)
        hold = along * pivot_damper[i]
        gt(p("damping", 7.0) * c.fmax(0.0, -c.dot(along, pv)), pivot_damper[i])
        if "margin" in args:
            gt(p("damping", 7.0) * c.fmax(0.0, -c.dot(along, pv) - p("margin", 0.04)), pivot_damper[i])
        if "interval" in args:

            def compressed(axis, velocity, z):
                for j in (0, 1):
                    gt(20.0 * c.fmax(0.0, -c.dot(axis, velocity) - p("interval", 0.002)), z[j])

            if i and not t:
                compressed(along, pv, [pivot_damper[i - 1], pivot_damper[i]])
                compressed(prev_along, prev_pv, [pivot_damper[i - 1], pivot_damper[i]])
                if i > D:
                    compressed(axis, hv, [hook_damper[i - D - 1], hook_damper[i - D]])
                    compressed(prev_axis, prev_hv, [hook_damper[i - D - 1], hook_damper[i - D]])
            prev_along, prev_pv = along, pv
            if new:
                prev_axis, prev_hv = axis, hv
        cost += 0.012 * sq(hold)
        total = 0.25 * (u - g) - fs - fr - fh - drag - hold
        fp = cat(total[:2], 0.0)
        eq(
            0.025 * dw,
            cross(pr - x, fp + hold)
            + cross((rr if old else rx) - x, fr)
            + cross((hr if new else hx) - x, fh + drag)
            + cross(sx - x, fs),
        )
        for f, arm in [(fp, pr - tip), (fr, rr - rx), (fh, hr - hx)]:
            limit(f, arm)
        forces = [fp, fr, fh, fs]
        if old:
            moment = cross(rr-x, fr)
            if not wall and i == A // 3:
                # Толчок в первой трети разгона, пока ещё есть плечо.
                gt(moment, 0.39)
                gt(fr[0], 0.39)
        if not wall and A <= i <= D:
            cost += 0.05 * sq(v) * h
        if i and not t:
            load(fp, previous[0], h)
            if i <= C:
                load(fr, previous[1], h)
            if i > B:
                load(fh, previous[2], h)
            if "balance" in args and F < i <= G:
                load(fs, previous[3], h)
            if old:
                work += 0.5 * h * (c.dot(fr, rv) + oldwork)
                imp += 0.5 * h * (fr[0] + previous[1][0])
                angular_impulse += 0.5 * h * (moment + old_moment)
            if new:
                stop += h * c.fmin(0.0, c.dot(fh + drag, hv))
                spin += h * c.fmin(0.0, cross(hr - x, fh + drag) * w)
        if t:
            eq(fp, previous[0])
        if i and not t and "posspin" in args:
            gt(
                vel[2, i - 1]
                + 0.5 * h * (acc[2, i - 1] if i - 1 not in (A, D) else other[2, int(i - 1 == D)]),
                0.0,
            )
        oldwork = c.dot(fr, rv)
        if old:
            old_moment = moment
        cost += 0.002 * (sq(fp) + sq(fr) + sq(fh)) + 0.00016 * sq(prior)
        previous = forces
        rows.append(cat(i, t, a / deg, x[:2], w, v[:2], fp[:2], fr[:2], fh[:2], c.norm_2(drag), rx, hx, gap))
        controls.append(cat(i, t, h, fp[:2], fr, fh, fs[:2], drag, hold, fs[2]))
        analysis.append(cat(pos[:, i], vel[:, i], prior, rx, ru, hx, hu, rr, hr, pr, rv, hv, sx, su, sr))
if "order" in args:
    # На сгущённой сетке вычисляем момент именно при текущих плечах.
    # Линейны только тяга, амортизаторы и ускорения свободных кистей.
    # Втянутые кисти вращаются с гнёздами, реакция посадки неизвестна.
    order = int(args["order"])
    nodes = 0.5 * (1.0 - np.cos(np.linspace(0.0, pi, order)))
    powers = np.arange(order)
    matrix = np.linalg.inv(nodes[:, None] ** powers)
    acc_inner = V(3, E * (order - 2))
    for i in range(1, E + 1):
        j = i - 1 + int(i > A) + int(i > D)
        dt_i = duration[i]
        x0, v0 = pos[:, i - 1], vel[:, i - 1]
        inner = acc_inner[:, (i - 1) * (order - 2) : i * (order - 2)]
        poly = c.horzcat(analysis[j][6:9], inner, analysis[j + 1][6:9])

        def integral(u, n):
            basis = u ** (powers + n) / (powers + 1)
            if n == 2:
                basis = basis / (powers + 2)
            return (poly @ (basis @ matrix)) * dt_i**n

        eq(x0 + dt_i * v0 + integral(1.0, 2), pos[:, i])
        eq(v0 + integral(1.0, 1), vel[:, i])
        if not wall and i > D:
            # При гашении на стене одной проверки скоростей на концах
            # недостаточно: ускорение успевает поменять знак внутри шага.
            gt(v0[1] + integral(0.5, 1)[1], 0.003)
            # В начале сжатия плечо меняется заметно и внутри интервала.
            mid = x0 + 0.5 * dt_i * v0 + integral(0.5, 2)
            phi = mid[2] - 135 * deg
            bound((mid[0] + inset) * c.sin(phi) - mid[1] * c.cos(phi), -0.00074, 0.00074)
        for k, t in enumerate(nodes[1:-1]):
            T = dt_i * t
            q = x0 + T * v0 + integral(t, 2)
            centre = cat(q[:2], 0.0)
            speed = v0 + integral(t, 1)
            u = inner[:, k]
            lin = cat(u[:2], 0.0)
            axis = L * cat(c.cos(q[2] - 135 * deg), c.sin(q[2] - 135 * deg), 0.0)
            arms = [-axis, -perp(axis), perp(axis), axis]
            force = cat(0.0, 0.0, 0.0)
            torque = 0.0
            values = controls[j] * (1.0 - t) + t * controls[j + 1]
            for r, (arm, f) in enumerate(
                zip(
                    arms,
                    [
                        cat(values[3:5], 0.0) + values[16:19],
                        values[5:8],
                        values[8:11] + values[13:16],
                        cat(values[11:13], values[19]),
                    ],
                )
            ):
                if r == 1 and i > C or r == 2 and i <= B or r == 3 and not F < i <= G:
                    f = 0.01 * (g - lin - u[2] * perp(arm) + speed[2] ** 2 * arm)
                elif r and not (r == 1 and i <= A or r == 2 and i > D):
                    bundle, start = {1: (tr, A), 2: (th, B), 3: (tb, F)}[r]
                    P, U, W = bundle
                    z = i - 1 - start
                    arm = (
                        P[:, z]
                        + T * U[:, z]
                        + 0.5 * T * T * (W[:, z] + t * (W[:, z + 1] - W[:, z]) / 3)
                        - centre
                    )
                force += f
                torque += cross(arm, f)
            eq(0.25 * (u[:2] - g[:2]), force[:2])
            eq(0.025 * u[2], torque)
if p("work", 1):
    gt(work, p("energy", 0.045))
    gt(imp, p("imp", 0.06))
    if not wall:
        gt(angular_impulse, 0.39)
    gt(-0.03, stop)
    gt(-0.004, spin)
o.minimize(cost)
seed = json.loads(Path(__file__).with_name(f"swing_seed{wall}.json").read_text("utf8"))
history = np.asarray(seed["acceleration"])
inner_seed = np.array(
    [
        history[j] + t * (history[j + 1] - history[j])
        for j in range(len(history) - 1)
        if j != A and j != D + 1
        for t in nodes[1:-1]
    ]
)
set0(o.x, np.r_[np.concatenate(seed["initial"]), inner_seed.ravel()])
o.solver(
    "ipopt",
    {"expand": True, "print_time": False},
    {
        "print_level": 0,
        "max_iter": int(p("iter", 700)),
        "tol": 1.0e-8,
        "sb": "yes",
        "bound_relax_factor": 1.0e-12,
    },
)
sol = o.solve()
out = sol.value
print(
    wall,
    o.stats()["return_status"],
    o.stats()["iter_count"],
    "rate, extra, error, work, impulse, stop, spin",
    out(cat(rate, extra, err, work, imp, stop, spin)),
    out(dt),
)
Y = out(c.horzcat(*rows)).T
for j, z in enumerate(Y):
    if int(z[0]) in [0, A, B, C, D, E] or j == np.argmin(abs(Y[:, 2] - 90)) or "full" in args:
        print("%3d" % z[0], " ".join("%6.3f" % v for v in z[2:8]), "damp %.3f" % z[14])
np.savez(
    folder / f"edge_{wall}.npz",
    initial=out(o.x)[: -acc_inner.numel()],
    interior=out(acc_inner).T,
    controls=out(c.horzcat(*controls)).T,
    analysis=out(c.horzcat(*analysis)).T,
    rows=Y,
    solved=o.stats()["success"],
    params=[inset, back, depth, side, rw, hw],
    events=[A, B, C, D, E],
    times=out(dt),
    steps=steps,
    bal=[F, G],
    args=sys.argv,
)
