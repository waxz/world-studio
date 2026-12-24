"""Ball bearing and thrust bearing by hand formulas that are checked against each other. Units N, mm, MPa.
  share()      load on each ball of a radial ball bearing: rigid rings, Hertz springs, with play (Harris; Stribeck's 5/Z rule is the check)
  thrust()     a flat thrust bearing under a tilting moment, held together at the centre: rollers push only"""
import numpy as np

E_ST, NU_ST = 206000., .3


def ellipse(rho_a, rho_b, Q):
    """Hertz point contact, steel on steel; sum and difference of curvatures from the two principal relative curvatures. Returns approach (mm) and highest pressure (MPa)"""
    from scipy.optimize import brentq
    from scipy.special import ellipe, ellipk
    A, B = sorted((rho_a / 2, rho_b / 2))
    Es = E_ST / (1 - NU_ST ** 2) / 2
    # e: eccentricity of the contact ellipse (a >= b); A/B = (K - E) / (E/(1-e^2) - K)
    f = lambda m: (ellipk(m) - ellipe(m)) / (ellipe(m) / (1 - m) - ellipk(m)) - A / B
    m = brentq(f, 1e-9, 1 - 1e-9) if A / B < .999999 else 1e-9
    K, Em = ellipk(m), ellipe(m)
    a = (3 * Q / (2 * np.pi * Es) * (K - Em) / (m * A)) ** (1 / 3)
    b = a * np.sqrt(1 - m)
    return 3 * Q * K / (2 * np.pi * Es * a), 3 * Q / (2 * np.pi * a * b), a, b


class Ball:
    def __init__(self, Z, D, dm, f=.52):
        """Z balls of diameter D on a pitch circle dm; groove radius f D"""
        self.Z, self.D, self.dm = Z, D, dm
        g = D / dm
        self.inner = (2 / D + 2 / (dm - D), 2 / D - 1 / (f * D))
        self.outer = (2 / D - 2 / (dm + D), 2 / D - 1 / (f * D))
        d1 = sum(ellipse(*c, 1.)[0] for c in (self.inner, self.outer))
        self.K = d1 ** -1.5                              # Q = K x approach^1.5

    def share(self, F, play=0.):
        """balls' loads (N), sinking of the shaft from the middle (mm) for a radial force F and a diametral play (mm)"""
        from scipy.optimize import brentq
        c = np.cos(np.arange(self.Z) * 2 * np.pi / self.Z)
        Q = lambda x: self.K * np.maximum(x * c - play / 2, 0) ** 1.5
        x = brentq(lambda x: Q(x) @ c - F, 0, 1. + play)
        return Q(x), x

    def pressure(self, Q):
        return ellipse(*self.inner, max(Q, 1e-9))[1]


def thrust(M, W, r, n=720, preload=0., k_ring=1e5, k_mid=np.inf):
    """moment M (N mm) and weight W (N) on a ring of rollers of mean radius r that only push; the middle is held down by the motor's own bearing.
    Returns the pull at the middle (N) with the middle free to tilt: the limit in which the motor's bearing resists no tilt"""
    # rigid plate: the ring's push R sits at the edge once it lifts elsewhere; balance about the middle gives R r = M at most
    R = M / r
    return max(R - W, 0.)


if __name__ == "__main__":
    from scipy.special import ellipk
    d, p, a, b = ellipse(2 / 10., 2 / 10., 100.)         # ball of 10 mm on a flat: known circle solution
    Es = E_ST / (1 - NU_ST ** 2) / 2
    ac = (3 * 100 * 5 / 4 / Es) ** (1 / 3)
    print("ball on flat: approach, pressure, radius over Hertz", d / (ac ** 2 / 5), p / (300 / (2 * np.pi * ac ** 2)), a / ac)
    B = Ball(14, 2.78, 21.5)
    Q, x = B.share(100.)
    print("no play: highest ball load x Z / F (theory 4.37):", Q.max() * B.Z / 100)
    Q, x = B.share(1570.)
    print("6803 at its static rating 1570 N: pressure", B.pressure(Q.max()), "MPa (ISO 76 limit 4200)")
    for F in (30., 100., 300.):
        print(F, "N:", [(play * 1000, round(B.share(F, play)[1] * 1000, 1), round(B.pressure(B.share(F, play)[0].max()))) for play in (0, .005, .015)])
