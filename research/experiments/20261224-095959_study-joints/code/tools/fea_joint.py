"""Finite elements for a screwed joint: two parts that press on each other, may open and may slip (Coulomb friction), held by preloaded screws and pins.

What the studio's strength check (worldstudio/fea_part.py) leaves out: it glues touching parts together. Units N, mm, MPa.
  parts     quadratic tetrahedra (gmsh, scikit-fem), linear elastic, small movements; both parts share the mesh pattern on the contact face
  contact   a stiff layer at the integration points of the face: pressure = KN x overlap, never tension; friction up to mu x pressure (return mapping)
  screw     a beam from the seat under the head to the thread, joined to the mean movement and turning of both surfaces; first tightened to its preload, then locked
  pin       a shear spring between its two holes, optionally with clearance
Newton's method, one direct solve (Pardiso) a step. `python tools/fea_joint.py` runs the checks against known answers."""
from __future__ import annotations

import hashlib
import logging
import os
from dataclasses import dataclass, field
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "5")
os.environ.setdefault("MKL_NUM_THREADS", "5")
import gmsh
import numpy as np
import scipy.linalg as sla
import scipy.sparse as sps
import skfem as fem
from pypardiso import PyPardisoSolver
from skfem.models.elasticity import lame_parameters, linear_elasticity

logging.disable(logging.WARNING)
E_AL, E_ST, NU = 70000., 205000., .33
Z = np.array([0., 0., 1.])


@dataclass
class Flange:
    """Part A (above z = 0, thickness ta) screwed on part B (below, thickness tb); round, on one axis."""
    ra: float; rb: float; ri: float                     # outer radius of A and B, bore of both
    ta: float; tb: float
    d: float; n: int; r: float                          # screws: thread, number, radius of their circle
    hole: float; head: float; thread: float             # clearance hole and head diameter, length of thread in B
    pins: int = 0; dp: float = 4.; lp: tuple = (6., 4.); pin_at: float = 30.   # pins on the same circle: diameter, length in A and B, angle of the first
    size: float = 4.; curve: int = 8; Ea: float = E_AL; Eb: float = E_AL
    at: list = field(init=False); pin_xy: list = field(init=False)

    def __post_init__(self):
        a = np.arange(self.n) * 2 * np.pi / self.n
        self.at = [(self.r * np.cos(t), self.r * np.sin(t)) for t in a]
        self.pin_xy = [(self.r * np.cos(t), self.r * np.sin(t)) for t in np.radians(self.pin_at) + np.arange(self.pins) * 2 * np.pi / max(self.pins, 1)]


def mesh(g: Flange):
    """[(points, tetrahedra, original node numbers)] of A and B"""
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    o = gmsh.model.occ
    A, B = [(3, o.addCylinder(0, 0, 0, 0, 0, g.ta, g.ra))], [(3, o.addCylinder(0, 0, -g.tb, 0, 0, g.tb, g.rb))]
    ca = [(3, o.addCylinder(x, y, 0, 0, 0, g.ta, g.hole / 2)) for x, y in g.at] + [(3, o.addCylinder(x, y, 0, 0, 0, g.lp[0], g.dp / 2)) for x, y in g.pin_xy]
    cb = [(3, o.addCylinder(x, y, -g.thread, 0, 0, g.thread, g.d / 2)) for x, y in g.at] + [(3, o.addCylinder(x, y, -g.lp[1], 0, 0, g.lp[1], g.dp / 2)) for x, y in g.pin_xy]
    if g.ri:
        ca.append((3, o.addCylinder(0, 0, 0, 0, 0, g.ta, g.ri)))
        cb.append((3, o.addCylinder(0, 0, -g.tb, 0, 0, g.tb, g.ri)))
    A = o.cut(A, ca)[0] if ca else A
    B = o.cut(B, cb)[0] if cb else B
    _, back = o.fragment(A, B)
    o.synchronize()
    for k, v in dict(MeshSizeMax=g.size, MeshSizeMin=g.size / 4, MeshSizeFromCurvature=g.curve, Algorithm3D=1).items():
        gmsh.option.setNumber("Mesh." + k, v)
    gmsh.model.mesh.generate(3)
    tag, xyz, _ = gmsh.model.mesh.getNodes()
    P = np.zeros((int(tag.max()) + 1, 3))
    P[tag.astype(int)] = xyz.reshape(-1, 3)
    out = []
    for part in back:
        T = np.vstack([gmsh.model.mesh.getElementsByType(4, t)[1].astype(int).reshape(-1, 4) for _, t in part])
        used, T = np.unique(T, return_inverse=True)     # ascending, so both parts order the nodes of a shared face the same way
        out.append((P[used], T.reshape(-1, 4), used))
    gmsh.finalize()
    return out


def sample(m, e, facets, order=4):
    """3 x points rows giving the movement at the integration points of some faces, their weights and places"""
    b = fem.FacetBasis(m, e, facets=facets, intorder=order)
    nf, nq = b.dx.shape
    r, c, v = [], [], []
    for i in range(b.Nbfun):
        val = np.asarray(b.basis[i][0].value)           # (3, faces, points)
        for k in range(3):
            r.append((3 * np.arange(nf * nq) + k))
            c.append(np.repeat(b.element_dofs[i], nq))
            v.append(np.broadcast_to(val[k], (nf, nq)).ravel())
    r, c, v = map(np.concatenate, (r, c, v))
    keep = np.abs(v) > 1e-14
    return sps.csr_matrix((v[keep], (r[keep], c[keep])), shape=(3 * nf * nq, b.N)), b.dx.ravel(), np.asarray(b.global_coordinates()).reshape(3, -1).T


def cross_rows(r):
    """matrices X with X @ v = r x v"""
    X = np.zeros((len(r), 3, 3))
    X[:, 0, 1], X[:, 0, 2], X[:, 1, 0], X[:, 1, 2], X[:, 2, 0], X[:, 2, 1] = -r[:, 2], r[:, 1], r[:, 2], -r[:, 0], -r[:, 1], r[:, 0]
    return X


class Joint:
    def __init__(self, g: Flange, mu=.15, KN=4e5, gap=None, tied=False):
        self.g, self.mu, self.KN, self.KT, self.tied = g, mu, KN, KN * .5, tied
        self.parts, off, K = [], 0, []
        for (P, T, orig), E in zip(mesh(g), (g.Ea, g.Eb)):
            m, e = fem.MeshTet(P.T, T.T), fem.ElementVector(fem.ElementTetP2())
            b = fem.Basis(m, e, intorder=2)
            K.append(fem.asm(linear_elasticity(*lame_parameters(E, NU)), b))
            self.parts.append(dict(m=m, e=e, b=b, off=off, orig=orig))
            off += b.N
        self.N = off
        self.K = sps.block_diag(K).tocsr()
        a, b = self.parts
        fa, fb = (self.faces(p, lambda x: np.abs(x[2]) < 1e-6) for p in (a, b))
        key = lambda p, f: [tuple(q) for q in p["orig"][p["m"].facets[:, f]].T]
        kb = {k: f for k, f in zip(key(b, fb), fb)}
        pair = [(f, kb[k]) for k, f in zip(key(a, fa), fa) if k in kb]
        a["pair"], b["pair"] = np.array([p[0] for p in pair]), np.array([p[1] for p in pair])
        Sa, w, xa = sample(a["m"], a["e"], np.array([p[0] for p in pair]))
        Sb, _, xb = sample(b["m"], b["e"], np.array([p[1] for p in pair]))
        assert np.abs(xa - xb).max() < 1e-7, "the faces do not match"
        self.C, self.w, self.xc = (self.wide(Sa, a) - self.wide(Sb, b)).tocsr(), w, xa
        self.g0 = gap(xa) if gap else np.zeros(len(w))
        self.fixed = b["off"] + self.dofs(b, lambda x: x[2] < -g.tb + 1e-6)
        self.links = []                                 # (rows, stiffness, movement at which it was locked, force then, clearance)
        d = np.hypot
        for x, y in g.at:                               # the thread takes the force over its first turns: half its length at most two diameters
            seat = self.mean(a, lambda q: (np.abs(q[2] - g.ta) < 1e-6) & (d(q[0] - x, q[1] - y) < g.head / 2 + .3), (x, y, g.ta))
            th = self.mean(b, lambda q: (np.abs(d(q[0] - x, q[1] - y) - g.d / 2) < .12 * g.d) & (q[2] < -1e-6) & (q[2] > -g.thread - 1e-6), (x, y, -g.thread / 2))
            self.links.append(dict(kind="screw", R=(seat - self.shift(th, g.ta + g.thread / 2)).tocsr(), k=self.beam(g.d, g.ta), q0=np.zeros(6), f0=np.zeros(6), at=(x, y)))
        for x, y in g.pin_xy:
            f = lambda s: (lambda q: (np.abs(d(q[0] - x, q[1] - y) - g.dp / 2) < .1 * g.dp) & (s * q[2] > 1e-6) & (s * q[2] < g.lp[0 if s > 0 else 1] - 1e-6))
            R = (self.mean(a, f(1), (x, y, 0))[:3] - self.mean(b, f(-1), (x, y, 0))[:3])[:2].tocsr()
            self.links.append(dict(kind="pin", R=R, k=.9 * np.pi * g.dp ** 2 / 4 * E_ST / 2.6 / (g.dp * 1.), q0=np.zeros(2), slack=0., at=(x, y)))
        self.tau = np.zeros((len(w), 2))
        self.loads = {}

    def faces(self, p, f):
        return p["m"].facets_satisfying(f, boundaries_only=True)

    def dofs(self, p, f):
        return np.unique(p["b"].get_dofs(facets=self.faces(p, f)).all())

    def wide(self, S, p):
        S = S.tocoo()
        return sps.csr_matrix((S.data, (S.row, S.col + p["off"])), shape=(S.shape[0], self.N))

    def mean(self, p, f, ref):
        """6 rows: the mean movement and the mean turning of a face about a point"""
        F = self.faces(p, f)
        assert len(F) > 3, "no face there"
        S, w, x = sample(p["m"], p["e"], F, 3)
        S, r = self.wide(S, p), x - ref
        c = (w[:, None] * r).sum(0) / w.sum()
        X = cross_rows(r - c)
        I = np.einsum("i,ijk,ijl->kl", w, X, X)
        n = len(w)
        ii, jj = np.meshgrid(np.arange(3), np.arange(3), indexing="ij")
        T = sps.csr_matrix((np.einsum("i,ijk->ijk", w, np.linalg.solve(I, X.transpose(1, 0, 2).reshape(3, -1)).reshape(3, n, 3).transpose(1, 0, 2)).ravel(),
                            (np.tile(ii.ravel(), n), (3 * np.arange(n)[:, None] + jj.ravel()).ravel())), shape=(3, 3 * n))
        M = sps.csr_matrix((np.repeat(w, 3) / w.sum(), (np.tile(np.arange(3), n), np.arange(3 * n))), shape=(3, 3 * n))
        turn = T @ S
        return sps.vstack([M @ S + sps.csr_matrix(cross_rows(c[None])[0]) @ turn, turn]).tocsr()   # u(ref) = u(c) - turn x c

    @staticmethod
    def shift(R, h):
        """the same rigid body's movement at a point h higher"""
        G = np.eye(6)
        G[:3, 3:] = -cross_rows(np.array([[0., 0., h]]))[0]
        return sps.csr_matrix(G) @ R

    def beam(self, d, clamp):
        """stiffness at the head end of a screw (steel, stress area, half a diameter added at each end), the thread end held"""
        P = {3: .5, 4: .7, 5: .8, 6: 1.}[round(d)]
        ds = d - .9382 * P
        A, I, L = np.pi * ds ** 2 / 4, np.pi * ds ** 4 / 64, clamp + d
        G, k = E_ST / 2.6, np.zeros((6, 6))
        phi = 12 * E_ST * I / (G * .9 * A * L ** 2)
        s = E_ST * I / (L ** 3 * (1 + phi))
        k[2, 2], k[5, 5] = E_ST * A / L, G * 2 * I / L
        k[0, 0] = k[1, 1] = 12 * s
        k[3, 3] = k[4, 4] = (4 + phi) * s * L ** 2
        k[0, 4] = k[4, 0] = -6 * L * s
        k[1, 3] = k[3, 1] = 6 * L * s
        return k

    # ---- loads on the outside of A ----
    def pull(self, name, field, where=None):
        """a load given as forces per area on the outer side of A"""
        a, g = self.parts[0], self.g
        S, w, x = sample(a["m"], a["e"], self.faces(a, where or (lambda q: np.hypot(q[0], q[1]) > g.ra * .995)))
        t = field(x)
        self.loads[name] = self.wide(S, a).T @ (t * w[:, None]).ravel()
        return (t * w[:, None]).sum(0), (np.cross(x, t) * w[:, None]).sum(0)

    def standard(self):
        """unit loads: torque about the axis, bending about y (1 N mm), pull along the axis, push along x at z = 0 (1 N)"""
        for name, f, k in (("torque", lambda x: np.cross(Z, x), ("m", 2)), ("bend", lambda x: np.outer(-x[:, 0], Z), ("m", 1)), ("axial", lambda x: np.tile(Z, (len(x), 1)), ("f", 2)), ("shear", lambda x: np.tile([1., 0, 0], (len(x), 1)), ("f", 0))):
            F, M = self.pull(name, f)
            self.loads[name] /= (M if k[0] == "m" else F)[k[1]]
        self.loads["shear"] = self.loads["shear"] - self.g.ta / 2 * self.loads["bend"]
        self.reduce()

    # ---- the nonlinear solve ----
    # Only the contact face and the screws are nonlinear. Everything else is eliminated once: unknowns are d (movement of A's face against B's) and q (the
    # movements the screws, pins and loads see).  u = (response to d) + (response to forces);  one dense solve of a few thousand unknowns an iteration.
    def reduce(self):
        a, b = self.parts
        ia, ib = [], []
        for p, out in ((a, ia), (b, ib)):               # the dofs of the shared face, in the same order for both parts: sorted by place
            B, f = p["b"], p["pair"]
            t = p["m"].facets[:, f]
            nod = np.unique(t)
            edg = np.unique(p["m"].t2e[:, p["m"].f2t[0, f]])
            on = np.isin(p["m"].edges[:, edg], nod).all(0)
            edg = edg[on]
            fe = {tuple(sorted(x)) for q in t.T for x in ((q[0], q[1]), (q[0], q[2]), (q[1], q[2]))}
            edg = np.array([e for e in edg if tuple(sorted(p["m"].edges[:, e])) in fe])
            D = np.concatenate([B.nodal_dofs[:, nod], B.edge_dofs[:, edg]], axis=1)
            x = np.round(B.doflocs[:, D[0]], 6)
            out.append((D[:, np.lexsort(x)] + p["off"]).T.ravel())
        ia, ib = ia[0], ib[0]
        assert len(ia) == len(ib)
        nd = len(ia)
        keep = np.setdiff1d(np.arange(self.N), np.union1d(self.fixed, ia))
        P1 = sps.csr_matrix((np.ones(len(keep)), (keep, np.arange(len(keep)))), shape=(self.N, len(keep)))
        at = np.full(self.N, -1)
        at[keep] = np.arange(len(keep))
        h = at[ib] >= 0
        P1 = P1 + sps.csr_matrix((np.ones(h.sum()), (ia[h], at[ib[h]])), shape=P1.shape)
        P2 = sps.csr_matrix((np.ones(nd), (ia, np.arange(nd))), shape=(self.N, nd))
        self.B = (self.C @ P2).tocsr()
        assert abs(self.C @ P1).max() < 1e-9            # the common movement of the face presses nothing
        self.names = list(self.loads)
        R = sps.vstack([L["R"] for L in self.links] + [self._rim()]).tocsr()
        F = np.column_stack([self.loads[k] for k in self.names])
        Kvv, Kvd = (P1.T @ self.K @ P1).tocsr(), (P1.T @ self.K @ P2).tocsc()
        Rv = (R @ P1).toarray()
        nq = R.shape[0]
        key = hashlib.sha256(repr((nq, self.N)).encode() + Kvv.data.tobytes() + Kvd.data.tobytes() + R.data.tobytes() + F.tobytes()).hexdigest()[:24]
        store = Path.home() / ".cache/fea_joint" / f"{key}.npz"                                    # the same equations give the same reduction: kept outside the project
        if store.exists() and not os.environ.get("FEA_JOINT_FRESH"):
            with np.load(store) as z:
                self.S, self.G, self.Cq, self.qF, self.dF = (z[k] for k in "abcde")
            return self._ready(nd, nq)
        Kvv = sps.triu(Kvv).tocsr()
        s = PyPardisoSolver(mtype=2)
        s.factorize(Kvv)
        Y = s.solve(Kvv, np.column_stack([Rv.T, P1.T @ F]))
        self.S, self.G = (P2.T @ self.K @ P2).toarray(), (R @ P2).toarray()
        Kdv = Kvd.T.tocsr()
        for i in range(0, nd, 400):
            X = s.solve(Kvv, Kvd[:, i:i + 400].toarray())
            self.S[:, i:i + 400] -= Kdv @ X
            self.G[:, i:i + 400] -= Rv @ X
        s.free_memory(everything=True)
        self.Cq, self.qF = Rv @ Y[:, :nq], Rv @ Y[:, nq:]                                          # movement of q per force on q, per load
        self.dF = P2.T @ F - Kdv @ Y[:, nq:]                                                       # what a load does to the face
        store.parent.mkdir(parents=True, exist_ok=True)
        tmp = store.with_suffix(f".{os.getpid()}.npz")
        np.savez(tmp, a=self.S, b=self.G, c=self.Cq, d=self.qF, e=self.dF)
        tmp.replace(store)
        self._ready(nd, nq)

    def _ready(self, nd, nq):
        self.nd, self.nq = nd, nq
        self.d, self.q = np.zeros(nd), np.zeros(nq)
        i = 0
        for L in self.links:
            n = L["R"].shape[0]
            L["i"] = slice(i, i + n)
            i += n
        del self.K, self.C

    def _rim(self):
        g = self.g
        return self.mean(self.parts[0], (lambda q: np.hypot(q[0], q[1]) > g.ra * .995) if g.n else (lambda q: q[2] > g.ta - 1e-6), (0, 0, 0))

    def _contact(self, d3):
        n = len(d3)
        D = np.zeros((n, 3, 3))
        if self.tied:
            D[:, 0, 0] = D[:, 1, 1] = self.KT
            D[:, 2, 2] = self.KN
            return np.einsum("ijk,ik->ij", D, d3), D
        p = self.KN * np.maximum(-(d3[:, 2] + self.g0), 0)
        on = p > 0
        t = np.zeros((n, 3))
        t[:, 2] = -p
        D[on, 2, 2] = self.KN
        tr = self.tau + self.KT * (d3[:, :2] - self.d0[:, :2])
        s, cap = np.linalg.norm(tr, axis=1), self.mu * p
        slip = on & (s > cap)
        stick = on & ~slip
        t[stick, :2] = tr[stick]
        D[stick, 0, 0] = D[stick, 1, 1] = self.KT
        e = tr[slip] / s[slip, None]
        t[slip, :2] = cap[slip, None] * e
        D[slip, :2, :2] = (self.KT * cap[slip] / s[slip])[:, None, None] * (np.eye(2) - np.einsum("ij,ik->ijk", e, e))
        D[slip, :2, 2] = -self.mu * self.KN * e
        self.state = on, slip, p
        return t, D

    def _links(self, q, lock):
        f, k = np.zeros(self.nq), np.zeros((self.nq,) * 2)
        for L in self.links:
            i = L["i"]
            v = q[i] - L["q0"]
            if L["kind"] == "screw":
                kk = L["k"] if lock else 0 * L["k"]
                L["f"] = kk @ v + L["f0"]
            else:
                s, c = np.linalg.norm(v), L["slack"]
                if not lock:                             # the pins are pushed in after tightening
                    L["f"], kk = np.zeros(2), np.zeros((2, 2))
                elif s > c:
                    e = v / s
                    L["f"], kk = L["k"] * (s - c) * e, L["k"] * ((1 - c / s) * (np.eye(2) - np.outer(e, e)) + np.outer(e, e))
                else:
                    L["f"], kk = np.zeros(2), (0. if c else L["k"]) * np.eye(2)
            f[i], k[i, i] = L["f"], kk
        return f, k

    def step(self, lock=True, tol=1e-6, most=60, **load):
        """bring the joint to balance with loads such as torque=5000. (N mm), axial=100. (N); friction remembers the last step.
        Returns the number of iterations, or None: no balance found (the joint slides or opens without end)"""
        c = np.array([load.get(k, 0.) for k in self.names])
        W, W3, B = np.repeat(self.w, 3), self.w[:, None, None], self.B
        self.d0 = (B @ self.d).reshape(-1, 3)
        Fd, Fq = self.dF @ c, self.qF @ c
        big = max(sum(np.abs(L["f0"]).sum() for L in self.links if L["kind"] == "screw"), np.abs(Fd).sum(), 1.)
        n3 = len(self.w) * 3
        ii, jj = np.repeat(np.arange(n3), 3), (3 * np.arange(len(self.w))[:, None, None] + np.arange(3)[None, None, :] + np.zeros((1, 3, 1), int)).ravel()

        def residual(d, q):
            t, D = self._contact((B @ d).reshape(-1, 3))
            f, k = self._links(q, lock)
            return np.concatenate([self.S @ d + B.T @ (W * t.ravel()) + self.G.T @ f - Fd, q - self.G @ d + self.Cq @ f - Fq]), t, D, k
        d, q = self.d.copy(), self.q.copy()
        r, t, D, k = residual(d, q)
        size = lambda r: np.hypot(np.linalg.norm(r[:self.nd]) / big, np.linalg.norm(r[self.nd:]))
        for it in range(most):
            Dt = B.T @ sps.csr_matrix(((D * W3).ravel(), (ii, jj)), shape=(n3, n3)) @ B
            I = np.linalg.inv(np.eye(self.nq) + self.Cq @ k)                                       # q eliminated: dq = I (G dd - rq)
            A = self.S + Dt.toarray() + self.G.T @ (k @ I) @ self.G
            try:
                dd = sla.solve(A, -r[:self.nd] + self.G.T @ (k @ (I @ r[self.nd:])), check_finite=False)
            except np.linalg.LinAlgError:
                return None
            dq = I @ (self.G @ dd - r[self.nd:])
            if np.abs(dd).max() > 3:
                return None
            a, old = 1., size(r)
            for _ in range(6):                          # shorter steps while the balance gets worse
                new = residual(d + a * dd, q + a * dq)
                if size(new[0]) < old or it == 0:
                    break
                a /= 2
            d, q = d + a * dd, q + a * dq
            r, t, D, k = new
            if size(r) < tol:
                self.d, self.q = d, q
                if not self.tied:
                    self.tau = t[:, :2].copy()
                return it + 1
        return None

    def tighten(self, F):
        """all screws to the preload F (N), then locked"""
        for L in self.links:
            if L["kind"] == "screw":
                L["f0"] = np.array([0, 0, F, 0, 0, 0.])
        self.d[2::3] = -self.g.n * F / self.KN / self.w.sum()                                    # start with the whole face closed
        mu, self.mu = self.mu, 0.                        # the wrench does not leave the parts sheared against each other
        n = self.step(lock=False)
        self.mu = mu
        assert n, "tightening did not balance"
        for L in self.links:
            L["q0"] = self.q[L["i"]].copy()
        self.tau[:] = 0
        return n

    def screws(self):
        return np.array([L["f"] for L in self.links if L["kind"] == "screw"])

    def pins(self):
        return np.array([np.linalg.norm(L["f"]) for L in self.links if L["kind"] == "pin"])

    def turn(self):
        """turning of A's outer side against B's fixed underside (rad about x, y, z) and its mean movement (mm)"""
        return self.q[-6:]


# ---- known answers --------------------------------------------------------------------------------------------------------
def preload(d, Rp, mu=.12, use=.9):
    """assembly preload (N) and torque (N m) of a metric screw at `use` of its yield strength, thread and head friction mu (VDI 2230)"""
    P = {3: .5, 4: .7, 5: .8, 6: 1.}[d]
    d2, d3 = d - .6495 * P, d - 1.2269 * P
    ds = (d2 + d3) / 2
    kt = P / (2 * np.pi) + d2 / 2 * mu / np.cos(np.radians(30))
    F = use * Rp * np.pi * ds ** 2 / 4 / np.sqrt(1 + 3 * (kt * 16 / (np.pi * ds ** 3) * np.pi * ds ** 2 / 4) ** 2)
    Dk = {3: 4.5, 4: 5.65, 5: 7., 6: 8.25}[d]
    return F, F * (kt + mu * Dk / 2) / 1000


def check_pull(size=4.):
    """six preloaded M4: pull A off B. After it opens fully the screws must carry exactly the load"""
    J = Joint(Flange(22, 26, 5, 10, 12, 4, 6, 12, 4.3, 7, 6, size=size))
    J.standard()
    J.tighten(3000.)
    rows = []
    for F in (0, 3000., 9000., 15000., 21000., 24000.):
        n = J.step(axial=F)
        on, _, p = J.state
        rows.append((F, J.screws()[:, 2].sum(), (p * J.w).sum(), float((J.w * on).sum() / J.w.sum()), n))
    return rows, J.N


def check_slip(size=4., mu=.15, F=3000.):
    """turn A on B without pins until it slides: near n mu F r"""
    J = Joint(Flange(22, 26, 5, 10, 12, 4, 6, 12, 4.3, 7, 6, size=size), mu=mu)
    J.standard()
    J.tighten(F)
    T0 = 6 * mu * F * 12
    out = []
    for f in (.5, .8, .9, .95, 1., 1.05, 1.1, 1.2):
        n = J.step(torque=f * T0)
        on, slip, p = J.state
        s = J.screws()
        out.append((f, n, float((J.w * slip).sum() / max((J.w * on).sum(), 1e-9)), J.turn()[5], float(np.hypot(s[:, 0], s[:, 1]).max())))
    return out


def check_hertz(R=60., F=3000., size=1.0):
    """a ball of radius R pressed on a flat, both aluminium: contact radius and highest pressure after Hertz"""
    g = Flange(9, 9, 0, 9, 9, 4, 0, 0, 0, 0, 0, size=size)
    J = Joint(g, mu=0., KN=3e6, gap=lambda x: (x[:, 0] ** 2 + x[:, 1] ** 2) / 2 / R)
    J.pull("push", lambda x: np.tile(-Z, (len(x), 1)) / (np.pi * 81), where=lambda q: q[2] > 9 - 1e-6)
    side = J.dofs(J.parts[0], lambda q: q[2] > 9 - 1e-6)
    X = J.parts[0]["b"].doflocs[:, side]                 # the top may only sink
    keep = np.zeros(J.N, bool)
    A = J.parts[0]["b"]
    for dofs in (A.nodal_dofs, A.edge_dofs):
        for k in (0, 1):
            keep[np.intersect1d(dofs[k], side)] = True
    J.fixed = np.union1d(J.fixed, np.flatnonzero(keep))
    J.reduce()
    J.d[2::3] = -.002
    for k in (.05, .2, .5, 1.):
        n = J.step(push=k * F, tol=1e-7)
        assert n, "no balance"
    on, _, p = J.state
    Es = E_AL / (1 - NU ** 2) / 2
    a = (3 * F * R / 4 / Es) ** (1 / 3)
    r2 = J.xc[:, 0] ** 2 + J.xc[:, 1] ** 2
    fit = r2 < (.7 * a) ** 2                             # Hertz: p^2 falls linearly with r^2
    c = np.polyfit(r2[fit], p[fit] ** 2, 1, w=np.sqrt(J.w[fit]))
    return dict(force=float((p * J.w).sum()) / F, radius_from_area=float(np.sqrt((J.w * on).sum() / np.pi)) / a, pressure=float(np.sqrt(c[1])) / (3 * F / (2 * np.pi * a * a)), a_mm=a, dofs=J.N)


CHECKS = dict(pull=check_pull, slip=check_slip, hertz=check_hertz)


def _one(k):
    return k, CHECKS[k]()


if __name__ == "__main__":
    import multiprocessing as mp
    import time
    t = time.time()
    import sys
    if len(sys.argv) > 1:
        CHECKS = {k: CHECKS[k] for k in sys.argv[1:]}
    print("preload M4 8.8, M4 A2-70, M3 8.8, M3 A2-70 (N, N m):", [tuple(np.round(preload(d, Rp), 2)) for d in (4, 3) for Rp in (640, 450)])
    with mp.get_context("spawn").Pool(3) as pool:
        for k, r in pool.imap_unordered(_one, list(CHECKS)):
            print(k, f"{time.time() - t:.0f} s")
            for q in (r if isinstance(r, list) else r[0] if isinstance(r, tuple) else [r]):
                print("   ", q if isinstance(q, dict) else [round(float(x), 5) if x is not None else None for x in q], flush=True)
