"""Узлы усилий в системе двух граней. Нет координат траектории или поворотов поз."""

from pathlib import Path
import sys
import numpy as np


def vec(v):
    return "{" + ",".join("0." if abs(x) < 1.0e-12 else format(x, ".17g") for x in v) + "}"


def polynomials(f):
    y, c = f["analysis"], f["controls"]
    active = np.flatnonzero(c[1:, 1] == 0)
    order = len(f["interior"]) // len(active) + 2
    assert order == 7
    nodes = 0.5 * (1.0 - np.cos(np.linspace(0.0, np.pi, order)))
    inverse = np.linalg.inv(nodes[:, None] ** np.arange(order))
    values = np.concatenate(
        [y[active, None, 6:9], f["interior"].reshape(len(active), order - 2, 3), y[active + 1, None, 6:9]],
        axis=1,
    )
    return inverse @ values


def state(y, i, coef, h, t):
    powers = np.arange(len(coef))

    def terms(n):
        a = t ** (powers + n)
        for j in range(1, n + 1):
            a = a / (powers + j)
        return a @ coef * h**n

    return y[i, :3] + t * h * y[i, 3:6] + terms(2), y[i, 3:6] + terms(1), terms(0)


def min_speed(y, i, coef, h, axis, end=1.0):
    # Скорость достигает минимума на границе или в нуле ускорения.
    roots = np.polynomial.polynomial.polyroots(coef[:, axis])
    inside = [x.real for x in roots if abs(x.imag) < 1e-7 and 0 < x.real < end]
    t = np.asarray([0.0, *inside, end])[:, None]
    return state(y, i, coef, h, t)[1][:, axis].min()


def check_release(f, poly, times, gravity):
    """Ход на двух опорах и уборка кисти. Проверка до округления узлов для UE."""
    y, controls = f["analysis"], f["controls"]
    release, _, stow, grip, _ = f["events"]
    before90 = np.full(2, np.inf)
    spans = []
    radius = 0.27537853240966797
    t = np.linspace(0.0, 1.0, 65)[:, None]
    gap = 0.0
    for i, h in enumerate(np.diff(times)):
        if not h:
            continue
        step = int(controls[i, 0])
        coef = poly[step]
        x = state(y, i, coef, h, t)[0]
        phi = x[:, 2] - 0.75 * np.pi
        lateral = (x[:, 0] + f["params"][0]) * np.sin(phi) - x[:, 1] * np.cos(phi)
        gap = max(gap, np.max(abs(lateral)))
        if step < release or step >= grip:
            continue
        if y[i, 2] < np.pi / 2:
            end = 1.0
            if y[i+1, 2] > np.pi / 2:
                # Вращение монотонно, у границы остаётся только часть интервала.
                lo = 0.0
                for _ in range(48):
                    mid = 0.5 * (lo + end)
                    if state(y, i, coef, h, mid)[0][2] < np.pi / 2:
                        lo = mid
                    else:
                        end = mid
            for j, axis in enumerate((0, 2)):
                before90[j] = min(before90[j], min_speed(y, i, coef, h, axis, end))
        if step >= stow:
            continue
        # Ускорение свободного навершия линейно: минимум продольной
        # скорости возможен также в единственном внутреннем нуле ускорения.
        a, b = gravity - 100.0 * controls[i:i+2, 5:8]
        u = a[0] / (a[0]-b[0]) if a[0]*b[0] < 0.0 else 0.0
        assert min(y[i, 12], y[i+1, 12], y[i, 12] + 0.5*h*u*a[0]) >= -1e-7
        wrist = y[i, 9:12] + h*t*(y[i, 12:15] + h*t*(a/2 + t*(b-a)/6))
        socket = np.column_stack((x[:, :2] + radius*np.sqrt(2)*np.c_[np.sin(phi), -np.cos(phi)],
                                  np.full(len(t), radius)))
        spans.extend(np.linalg.norm(wrist-socket, axis=1))
    # Не искать глобальный максимум: вторая вытяжка может быть длиннее первой.
    peak = np.flatnonzero(np.diff(spans) < -1e-8)[0]
    after = np.asarray(spans[peak:])
    repeat = np.max(after-np.minimum.accumulate(after))
    print("min forward/spin to 90", before90, "line/re-extension (m)", gap, repeat)
    assert np.isfinite(before90).all() and (before90 > 0.5*y[release, [3, 5]]).all()
    assert gap < 0.001 and repeat < 0.0001 and after[-1] < 1e-6


def profile(name, file):
    f = np.load(file)
    y, c = f["analysis"], f["controls"]
    a, b, d, e, m = f["events"]
    j, l = f["bal"]
    assert f["solved"] and f["initial"][-3] <= 3.5 and f["initial"][-2] < 1e-6
    g = np.zeros(3)
    g[int(not int(file.stem[-1]))] = 9.8
    z = np.zeros(len(y))
    T = np.cumsum(np.where(c[:, 1] == 0, c[:, 2], 0))
    poly = polynomials(f)
    minima = [np.inf] * 3
    for i, h in enumerate(np.diff(T)):
        if not h:
            continue
        step = int(c[i, 0])
        for axis in range(3):
            if axis == 0 and step >= a or axis == 1 and step < a:
                continue
            minima[axis] = min(minima[axis], min_speed(y, i, poly[step], h, axis))
    print(file, "min push, descent, spin", minima)
    assert min(minima[:2]) > 0.0 and minima[2] > -1e-8
    check_release(f, poly, T, g)
    q = np.stack([np.c_[c[:, 3:5], z], c[:, 5:8], c[:, 8:11], c[:, [11, 12, 19]]], axis=1)
    damping = np.stack([c[:, 16:19], c[:, 13:16]], axis=1)
    # Если на участке скорость сжатия меняет знак, передать малую
    # добавку на обоих концах активному приводу, сохраняя сумму сил.
    for k, role in enumerate((0, 2)):
        tangent_speed = {}
        t = np.linspace(0.0, 1.0, 65)[:, None]
        for i, h in enumerate(np.diff(T)):
            if h == 0:
                continue
            x, v, _ = state(y, i, poly[int(c[i, 0])], h, t)
            phi = x[:, 2:3] - 0.75 * np.pi
            assert np.max(abs(x[-1] - y[i + 1, :3])) < 1.0e-7 and np.max(abs(v[-1] - y[i + 1, 3:6])) < 1.0e-7
            tangent = np.hstack((np.sin(phi), -np.cos(phi)))
            if k:
                tangent = np.column_stack((tangent[:, 1], -tangent[:, 0]))
            tangent_speed[i] = v[:, :2] + tangent * (v[:, 2:3] * 0.27537853240966797 * np.sqrt(2))
        # Снятие одного конца меняет направление интерполированной силы
        # на соседнем участке. Повторять до проверки уже экспортируемых сил.
        while True:
            switch = set()
            for i, speed in tangent_speed.items():
                shock = damping[i, k, :2] + t * (damping[i + 1, k, :2] - damping[i, k, :2])
                if np.max(np.sum(speed * shock, axis=1)) > 1.0e-9:
                    switch.update((i, i + 1))
            if not switch:
                break
            for i in switch:
                q[i, role] += damping[i, k]
                damping[i, k] = 0.0
    active = q.copy()
    idx = c[:, 0]
    for k, i, h in [(1, d, m), (2, 0, b), (3, 0, j), (3, l, m)]:
        s, t = np.where(idx == i)[0][-1], np.where(idx == h)[0][0]
        alpha = (T[s : t + 1] - T[s]) / (T[t] - T[s])
        active[s : t + 1, k] = q[s, k] + alpha[:, None] * (q[t, k] - q[s, k])
    print(file, "initial", y[0, :6], "last", y[-1, :6])
    times = np.diff(T)
    rates = np.linalg.norm(np.diff(active, axis=0), axis=2)
    print("rate", np.max(rates[times > 0] / times[times > 0, None], axis=0), np.max(rates[times == 0]))
    assert np.max(rates[times > 0] / times[times > 0, None]) <= 3.5 and np.max(rates[times == 0]) < 1e-7
    txt = "static constexpr FLoad " + name + "Loads[]={\n"
    for i, (x, r) in enumerate(zip(y, c)):
        row = [
            format(times[i - 1], ".17g") if i else "0.",
            "{" + ",".join(vec(v) for v in q[i]) + "}",
            "{" + ",".join(vec(v) for v in (q[i] - active[i])[1:]) + "}",
            vec(damping[i, 0]),
            vec(damping[i, 1]),
        ]
        txt += "    {" + ",".join(row) + "},\n"
    txt += "};\nstatic constexpr FWrenchCurve " + name + "Curves[]={\n"
    for coefficients in poly:
        # Коэффициенты результирующих усилий для половины корпуса.
        # Возвращаем вес в постоянную часть внешней силы.
        values = coefficients.copy()
        values[0, :2] -= g[:2]
        values *= np.array([0.25, 0.25, 0.025])
        txt += "    {{" + ",".join(vec(v) for v in values) + "}},\n"
    txt += "};\nstatic constexpr FProfile " + name + "={" + name + "Loads," + name + "Curves,"
    txt += ",".join(str(t) for t in [a, b, d, e, j, l, m]) + ",\n    "
    txt += ",".join(format(x, ".17g") for x in [*f["params"], *y[0, :2], y[0, 3], y[-1, 3]]) + "};\n"
    return txt


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("python export_edge.py <каталог решения>")
    root = Path(sys.argv[1])
    header = "// Численное решение из tools/native-staging/swing_edge.py. СИ: с, кН.\n"
    data = header + profile("FromFloor", root / "edge_0.npz") + profile("FromSide", root / "edge_1.npz")
    (root / "GaitEdgeLoads.inl").write_text(data, encoding="utf8")
