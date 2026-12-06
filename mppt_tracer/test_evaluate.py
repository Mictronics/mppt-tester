"""Checks evaluate() against a single-diode model with a known MPP.
Run: python3 mppt_tracer/test_evaluate.py   (also works with pytest)"""
import numpy as np

from mppt_tracer import evaluate

ISC, VOC, A = 1.2, 21.0, 1.5          # A: diode voltage scale in V
I0 = ISC / (np.exp(VOC / A) - 1)       # makes I(Voc) = 0


def curve(v):
    return ISC - I0 * (np.exp(v / A) - 1)


def true_mpp():
    v = np.linspace(0, VOC, 200001)
    p = v * curve(v)
    return v[p.argmax()], p.max()


def make(n=80, noise=0.0, seed=0):
    v = np.linspace(VOC, 0.15, n)       # sweep order: Voc -> Isc
    i = curve(v) + np.random.default_rng(seed).normal(0, noise, n) if noise else curve(v)
    return np.column_stack([np.arange(n), v, i])


def check(r, tol):
    vm, pm = true_mpp()
    assert abs(r["Vmpp"] - vm) < tol * vm, (r["Vmpp"], vm)
    assert abs(r["Pmpp"] - pm) < tol * pm, (r["Pmpp"], pm)
    assert abs(r["Isc"] - ISC) < 0.01 * ISC, r["Isc"]
    assert abs(r["k"] - r["Vmpp"] / VOC) < 1e-9


def test_clean():
    check(evaluate(make(), VOC), 0.005)


def test_noisy():
    check(evaluate(make(noise=0.002), VOC), 0.02)


def test_order_independent():
    d = make()
    assert evaluate(d[::-1], VOC)["Pmpp"] == evaluate(d, VOC)["Pmpp"]


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
