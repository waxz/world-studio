"""Design check: from a URDF (exported from any CAD) to a verdict on the mass, the motors and the strength of an arm.

    python -m worldstudio design-check SPEC.yaml [--out report.md] [--json out.json] [--no-fem] [--sweep LINK=2,3,4]

What it answers, in the order a mechanical design goes:

  mass      every link's mass (the URDF's), the motors' and gearboxes', the payload: the budget and its split
  torque    each joint's worst torque over the workspace: holding (speed 0), and moving at the motion limits, with the
            payload at the tip, against the motor's peak torque x gear ratio x efficiency (peak) and its rated torque
            (continuous, against the RMS torque of a pick-and-place-like cycle); the speed against the motor's
  strength  each link as a voxel finite-element model (below) under the worst load its joint torques put on it
  capacity  the heaviest payload every motor and every link carries (with the safety factor asked)
  trade-off a link's wall thickness (and material): its mass, its stress and deflection, and what the lighter link
            does to the torque budget and the payload capacity

The loads are exact rigid-body dynamics (Pinocchio's RNEA): at a sampled pose, velocity and acceleration, each link's
proximal joint carries the force and moment of everything beyond it; the link's own mass is loaded by the acceleration
field (gravity included); the motors' and the payload's as point loads where they sit. The FEM supports the link at
its proximal joint (a ball of nodes around the joint's origin, rigid) and loads each child joint's wrench on the nodes
around it. The check of the load path: the FEM's support reaction against the RNEA's proximal wrench (printed).

The finite elements: an 8-node brick with incompatible modes (Wilson-Taylor; no shear locking in bending, so a few
elements through a wall are enough; tested against beam theory) on a voxel grid of the link's mesh, all bricks
the same cube. A link's CAD mass is kept: with `shell: auto` the wall thickness is the one whose material (at the
material's density) weighs what the URDF says (a cast or machined housing weighs a fraction of its solid); a solid
whose material would weigh less than the URDF says gets that heavier density. Stresses are von Mises at the bricks'
Gauss points: the 99.5th percentile (the support and load patches are stress singularities of the model, not of
the part) and the peak are both reported; the safety factor is yield over the percentile. A screening tool for
the weight / strength / torque trade-off, not a certification: bolts, fatigue, buckling of thin walls, stress
concentrations at holes and fillets finer than the voxels are not in it.

The linear solver (LinkFEM.factor): the first that works of cuDSS (NVIDIA GPU, direct), Pardiso (MKL, direct), AMG-CG
(pyamg); an incomplete-LU CG only when asked for (it does not converge on every part). Direct solvers are the right ones for thin walls (about 4x faster than AMG-CG on a 112k-dof
forearm, 40x or more on a 300k-dof sheet bracket) and solve each further load case almost for free:
pip install pypardiso nvmath-python[cu13] pyamg. WORLDSTUDIO_FEM_SOLVER=cudss|pardiso|pyamg|ilu picks one.
"""

from __future__ import annotations

import copy
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

G = 9.81

# E Pa, nu, rho kg/m^3, yield Pa (typical handbook values; set your own in the spec's `materials`)
MATERIALS = {
    "aluminium 6061-T6": dict(E=68.9e9, nu=0.33, rho=2700.0, yield_=276e6),
    "aluminium 7075-T6": dict(E=71.7e9, nu=0.33, rho=2810.0, yield_=503e6),
    "aluminium A356-T6 (cast)": dict(E=72.4e9, nu=0.33, rho=2670.0, yield_=165e6),
    "steel S355": dict(E=210e9, nu=0.30, rho=7850.0, yield_=355e6),
    "stainless 304": dict(E=193e9, nu=0.29, rho=8000.0, yield_=215e6),
    "titanium Ti-6Al-4V": dict(E=114e9, nu=0.34, rho=4430.0, yield_=880e6),
    "magnesium AZ91D": dict(E=45e9, nu=0.35, rho=1810.0, yield_=160e6),
    "PA12 (printed)": dict(E=1.7e9, nu=0.40, rho=1010.0, yield_=48e6),
    # 3D-printed and fibre materials. A printed part is not isotropic: it is strongest along its layers and weak across them
    # (the layers peel apart). The solver is isotropic, so each is listed twice: the stiffness of the layer plane, and the yield
    # of the direction the load pulls (pick "across layers" when the load pulls layers apart: the safe side). Typical datasheet
    # values of a common filament at 100 % infill; a real print is weaker (infill, nozzle, temperature, moisture): test a coupon.
    "PLA (printed, along layers)": dict(E=3.5e9, nu=0.36, rho=1240.0, yield_=50e6, note="FDM, 100 % infill, loaded along the layers. Brittle, creeps above 50 C."),
    "PLA (printed, across layers)": dict(E=3.0e9, nu=0.36, rho=1240.0, yield_=30e6, note="FDM, the load pulls the layers apart: about 60 % of the strength along them."),
    "PETG (printed, along layers)": dict(E=2.1e9, nu=0.38, rho=1270.0, yield_=45e6, note="FDM, 100 % infill, along the layers. Tougher than PLA, creeps less."),
    "PETG (printed, across layers)": dict(E=1.8e9, nu=0.38, rho=1270.0, yield_=28e6, note="FDM, across the layers."),
    "ABS (printed, along layers)": dict(E=2.2e9, nu=0.35, rho=1050.0, yield_=40e6, note="FDM, 100 % infill, along the layers."),
    "ABS (printed, across layers)": dict(E=1.9e9, nu=0.35, rho=1050.0, yield_=24e6, note="FDM, across the layers."),
    "PA-CF, short carbon fibre (printed, along layers)": dict(E=7.0e9, nu=0.38, rho=1200.0, yield_=70e6, note="Chopped carbon fibre in nylon (PA12-CF, PA6-CF), FDM: the fibres line up along the road, so it is stiff along the layers."),
    "PA-CF, short carbon fibre (printed, across layers)": dict(E=2.5e9, nu=0.38, rho=1200.0, yield_=35e6, note="Chopped carbon fibre in nylon, across the layers: the fibres do not help here, little better than plain nylon."),
    "PLA-CF, short carbon fibre (printed, along layers)": dict(E=5.0e9, nu=0.36, rho=1300.0, yield_=55e6, note="Chopped carbon fibre in PLA: stiffer than PLA, but brittle."),
    "PLA-CF, short carbon fibre (printed, across layers)": dict(E=3.2e9, nu=0.36, rho=1300.0, yield_=28e6, note="Chopped carbon fibre in PLA, across the layers."),
    "CFRP quasi-isotropic laminate": dict(E=50e9, nu=0.30, rho=1550.0, yield_=350e6, note="Carbon-fibre sheet, layers in 0/45/90/-45: about equal in the plane. It does not yield: it breaks, so 350 MPa is a design strength (about half the failure). Not valid across the thickness. A unidirectional layup is not isotropic: do not use this for it."),
}


# ============================================================ the finite element: a brick with incompatible modes
_CORNERS = np.array([(-1, -1, -1), (1, -1, -1), (1, 1, -1), (-1, 1, -1), (-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)], float)


def _strain(H: np.ndarray) -> np.ndarray:
    """Strain [xx yy zz xy yz zx] (engineering shear) from a displacement gradient H[d, k] = du_d/dx_k."""
    return np.array([H[0, 0], H[1, 1], H[2, 2], H[0, 1] + H[1, 0], H[1, 2] + H[2, 1], H[2, 0] + H[0, 2]])


def hooke(E: float, nu: float) -> np.ndarray:
    c = E / ((1 + nu) * (1 - 2 * nu))
    D = np.zeros((6, 6))
    D[:3, :3] = c * nu
    D[[0, 1, 2], [0, 1, 2]] = c * (1 - nu)
    D[[3, 4, 5], [3, 4, 5]] = c * (1 - 2 * nu) / 2
    return D


class Brick:
    """The cube element of side h: its condensed stiffness (24x24), and the strain at its Gauss points from the nodal
    displacements (B, 8x6x24) and the condensed incompatible modes (G, 8x6x9, and alpha = A u)."""

    def __init__(self, E: float, nu: float, h: float):
        self.D = hooke(E, nu)
        gp = np.array([-1.0, 1.0]) / math.sqrt(3)
        pts = [(a, b, c) for c in gp for b in gp for a in gp]
        s = 2.0 / h
        B, G = [], []
        for xi, eta, zeta in pts:
            Bg = np.zeros((6, 24))
            for i, (a, b, c) in enumerate(_CORNERS):
                dN = np.array([a * (1 + b * eta) * (1 + c * zeta), b * (1 + a * xi) * (1 + c * zeta),
                               c * (1 + a * xi) * (1 + b * eta)]) / 8.0 * s
                for d in range(3):
                    H = np.zeros((3, 3))
                    H[d, :] = dN
                    Bg[:, 3 * i + d] = _strain(H)
            B.append(Bg)
            Gg = np.zeros((6, 9))
            phi_d = [-2 * xi * s, -2 * eta * s, -2 * zeta * s]  # d(1 - xi^2)/dx, ...
            for d in range(3):
                for m in range(3):
                    H = np.zeros((3, 3))
                    H[d, m] = phi_d[m]
                    Gg[:, 3 * d + m] = _strain(H)
            G.append(Gg)
        B, G = np.array(B), np.array(G)
        G = G - G.mean(axis=0)  # Taylor's correction: the patch test passes
        w = (h / 2.0) ** 3
        Kuu = w * sum(b.T @ self.D @ b for b in B)
        Kua = w * sum(b.T @ self.D @ g for b, g in zip(B, G))
        Kaa = w * sum(g.T @ self.D @ g for g in G)
        self.A = -np.linalg.solve(Kaa, Kua.T)  # alpha = A u
        self.K = Kuu + Kua @ self.A
        self.K = (self.K + self.K.T) / 2
        self.B, self.G = B, G


# ============================================================ a link as voxels
@dataclass
class Voxels:
    """occupied cubes of side h: grid origin (the corner of cell (0,0,0)) in the joint frame, a boolean array."""
    occ: np.ndarray
    origin: np.ndarray
    h: float

    @property
    def count(self) -> int:
        return int(self.occ.sum())

    def centres(self) -> np.ndarray:
        idx = np.argwhere(self.occ)
        return self.origin + (idx + 0.5) * self.h


def voxelize(meshes, h: float) -> Voxels:
    import trimesh

    allm = trimesh.util.concatenate(meshes) if len(meshes) > 1 else meshes[0]
    vg = allm.voxelized(h).fill()
    occ = np.asarray(vg.matrix, bool)
    c0 = np.asarray(vg.transform)[:3, 3]  # the centre of cell (0, 0, 0)
    return Voxels(occ, c0 - h / 2.0, h)


def hollow(vox: Voxels, k: int, keep: list[tuple[np.ndarray, float]] | None = None) -> Voxels:
    """Keep the outer k layers of cubes (a wall of k h), and everything near the given (point, radius) spots
    (flanges, bearing seats: left solid)."""
    from scipy import ndimage

    pad = np.pad(vox.occ, 1)
    depth = ndimage.distance_transform_cdt(pad, metric="taxicab")[1:-1, 1:-1, 1:-1]  # 1 at the surface layer
    shell = vox.occ & (depth <= k)
    if keep:
        c = vox.centres()
        idx = np.argwhere(vox.occ)
        solid = np.zeros(len(idx), bool)
        for p, r in keep:
            solid |= np.linalg.norm(c - np.asarray(p), axis=1) <= r
        shell[tuple(idx[solid].T)] = True
    return Voxels(shell, vox.origin, vox.h)


def largest_component(vox: Voxels) -> tuple[Voxels, int]:
    """The cubes of the largest piece that is joined by faces, edges or corners (a node in common), and how many cubes
    the others held: a CAD link of several bodies (a motor inside a housing, without the bolts) gives floating pieces,
    whose stiffness matrix is singular."""
    from scipy import ndimage

    lab, n = ndimage.label(vox.occ, structure=np.ones((3, 3, 3), bool))
    if n <= 1:
        return vox, 0
    sizes = np.bincount(lab.ravel())[1:]
    keep = int(sizes.argmax()) + 1
    return Voxels(lab == keep, vox.origin, vox.h), int(sizes.sum() - sizes.max())


def voxel_inertial(vox: Voxels, rho: float):
    """(mass, centre of mass, inertia about it) of the cubes at density rho."""
    c = vox.centres()
    m1 = rho * vox.h ** 3
    m = m1 * len(c)
    com = c.mean(axis=0)
    d = c - com
    I = m1 * (np.eye(3) * (d ** 2).sum() - d.T @ d) + len(c) * m1 * (vox.h ** 2 / 6.0) * np.eye(3)
    return m, com, I


class LinkFEM:
    """One link (a moving joint's body) as bricks, ready to take load cases."""

    def __init__(self, vox: Voxels, mat: dict, rho_eff: float, support: np.ndarray, support_r: float):
        self.vox, self.mat, self.rho = vox, mat, rho_eff
        h = vox.h
        self.brick = Brick(mat["E"], mat["nu"], h)
        idx = np.argwhere(vox.occ)
        self.idx = idx
        ny1, nz1 = vox.occ.shape[1] + 1, vox.occ.shape[2] + 1
        off = np.array([(int(a > 0), int(b > 0), int(c > 0)) for a, b, c in _CORNERS])
        corner = idx[:, None, :] + off[None, :, :]
        gid = (corner[..., 0] * ny1 + corner[..., 1]) * nz1 + corner[..., 2]
        uniq, inv = np.unique(gid.ravel(), return_inverse=True)
        self.nn = len(uniq)
        self.enode = inv.reshape(-1, 8)
        cg = np.stack(np.unravel_index(uniq, (vox.occ.shape[0] + 1, ny1, nz1)), axis=1)
        self.xyz = vox.origin + cg * h
        self.edof = (3 * self.enode[:, :, None] + np.arange(3)).reshape(-1, 24)
        self.ndof = 3 * self.nn
        self.centres = vox.origin + (idx + 0.5) * h
        self.support = self.ball(support, support_r)
        fixed = (3 * self.support[:, None] + np.arange(3)).ravel()
        self.free = np.setdiff1d(np.arange(self.ndof), fixed)
        self._lu = None

    def ball(self, centre, radius: float, at_least: int = 27) -> np.ndarray:
        d = np.linalg.norm(self.xyz - np.asarray(centre, float), axis=1)
        sel = np.flatnonzero(d <= radius)
        if len(sel) < at_least:
            sel = np.argsort(d)[:at_least]
        return sel

    def _assemble(self):
        from scipy import sparse

        ne = len(self.edof)
        K = None
        Ke = self.brick.K
        for s in range(0, ne, 4000):
            e = self.edof[s:s + 4000]
            rows = np.repeat(e, 24, axis=1).ravel()
            cols = np.tile(e, (1, 24)).ravel()
            vals = np.tile(Ke.ravel(), len(e))
            part = sparse.csr_matrix((vals, (rows, cols)), shape=(self.ndof, self.ndof))
            K = part if K is None else K + part
        return K

    last_solver = None  # the one that worked last, for the report
    SOLVERS = ("cudss", "pardiso", "pyamg")  # tried in this order; WORLDSTUDIO_FEM_SOLVER=name picks one (or "ilu")

    def factor(self):
        """Factor (or set up) the free-dof stiffness with the first solver that works: cuDSS (NVIDIA GPU direct, via
        nvmath-python and torch), Pardiso (MKL direct, pypardiso), smoothed-aggregation AMG as a CG preconditioner
        (pyamg, with the six rigid-body modes). A direct solver does not mind a thin wall, and
        solves each further load case in a fraction of a second; AMG-CG needs many iterations on thin parts."""
        if self._lu is not None:
            return self._lu
        import os

        K = self._assemble().tocsr()
        self.K = K
        Kff = K[self.free][:, self.free].tocsr()
        self._Kff = Kff
        want = os.environ.get("WORLDSTUDIO_FEM_SOLVER")
        order = (want,) if want else self.SOLVERS
        errors = []
        for name in order:
            try:
                getattr(self, "_setup_" + name)(Kff)
                self.solver = LinkFEM.last_solver = name
                return self._lu
            except Exception as e:  # not installed, no GPU, out of memory: the next one
                errors.append(f"{name}: {type(e).__name__}: {str(e)[:80]}")
        raise RuntimeError("no linear solver worked: " + "; ".join(errors))

    def _setup_cudss(self, Kff) -> None:
        import torch
        from scipy import sparse
        from nvmath.sparse.advanced import DirectSolver, DirectSolverMatrixType, DirectSolverMatrixViewType

        if not torch.cuda.is_available():
            raise RuntimeError("no CUDA device")
        Ku = sparse.triu(Kff).tocsr()
        Kg = torch.sparse_csr_tensor(torch.tensor(Ku.indptr, dtype=torch.int32), torch.tensor(Ku.indices, dtype=torch.int32),
                                     torch.tensor(Ku.data), size=Ku.shape, device="cuda")
        b0 = torch.zeros(Ku.shape[0], dtype=torch.float64, device="cuda")
        s = DirectSolver(Kg, b0, options=dict(sparse_system_type=DirectSolverMatrixType.SPD,
                                              sparse_system_view=DirectSolverMatrixViewType.UPPER))
        s.plan()
        s.factorize()
        self._lu = s
        self._torch = torch

    def _setup_pardiso(self, Kff) -> None:
        from pypardiso import PyPardisoSolver
        from scipy import sparse

        s = PyPardisoSolver(mtype=2)  # real symmetric positive definite, upper triangle
        Ku = sparse.triu(Kff).tocsr()
        s.factorize(Ku)
        self._lu = (s, Ku)

    def _setup_pyamg(self, Kff) -> None:
        import pyamg

        x = self.xyz.copy()
        x -= x.mean(axis=0)
        B = np.zeros((self.ndof, 6))
        for d in range(3):
            B[d::3, d] = 1.0
        B[0::3, 3], B[1::3, 3] = -x[:, 1], x[:, 0]
        B[1::3, 4], B[2::3, 4] = -x[:, 2], x[:, 1]
        B[0::3, 5], B[2::3, 5] = x[:, 2], -x[:, 0]
        ml = pyamg.smoothed_aggregation_solver(Kff, B=B[self.free], max_coarse=500)
        self._lu = ml.aspreconditioner(cycle="V")

    def _setup_ilu(self, Kff) -> None:
        from scipy.sparse.linalg import LinearOperator, spilu

        ilu = spilu(Kff.tocsc(), drop_tol=1e-3, fill_factor=20)
        self._lu = LinearOperator(Kff.shape, ilu.solve)

    def _solve_free(self, rhs: np.ndarray) -> np.ndarray:
        self.factor()
        if self.solver == "cudss":
            t = self._torch
            self._lu.reset_operands(b=t.tensor(rhs, dtype=t.float64, device="cuda"))
            return self._lu.solve().cpu().numpy().copy()
        if self.solver == "pardiso":
            s, Ku = self._lu
            return np.asarray(s.solve(Ku, rhs))
        from scipy.sparse.linalg import cg

        x, info = cg(self._Kff, rhs, M=self._lu, rtol=1e-8, maxiter=3000)
        if info != 0:  # an answer that did not converge is not an answer
            raise RuntimeError(f"{self.solver}: CG did not converge ({info}); install pypardiso or nvmath-python")
        return x

    def release(self) -> None:
        """Free the GPU factorization (cuDSS) or the Pardiso memory."""
        lu, self._lu = self._lu, None
        try:
            if self.solver == "cudss" and lu is not None:
                lu.free()
            elif self.solver == "pardiso" and lu is not None:
                lu[0].free_memory(everything=True)
        except Exception:
            pass

    # ---- loads ----
    def spread_wrench(self, f: np.ndarray, centre, force, moment, radius: float) -> None:
        """Add a force and a moment (about centre) to the nodes within radius of it."""
        nodes = self.ball(centre, radius)
        force = np.asarray(force, float)
        r = self.xyz[nodes] - np.asarray(centre, float)
        rc = r.mean(axis=0)  # the nodes' centroid: the forces must sum to `force` and turn about it
        r = r - rc
        fk = np.tile(force / len(nodes), (len(nodes), 1))
        m_c = np.asarray(moment, float) - np.cross(rc, force)  # the wrench moved to the centroid
        if np.linalg.norm(m_c) > 0:
            A = (r ** 2).sum() * np.eye(3) - r.T @ r
            w = np.linalg.lstsq(A, m_c, rcond=None)[0]
            fk += np.cross(w, r)
        f[(3 * nodes[:, None] + np.arange(3)).ravel()] += fk.ravel()

    def body_force(self, f: np.ndarray, field_fn) -> None:
        """field_fn(points) -> force per volume (N/m^3) at the points: the cubes' share to their nodes."""
        fv = field_fn(self.centres) * self.vox.h ** 3 / 8.0
        for c in range(8):
            np.add.at(f, (3 * self.enode[:, c][:, None] + np.arange(3)), fv)

    def solve(self, f: np.ndarray) -> dict:
        u = np.zeros(self.ndof)
        u[self.free] = self._solve_free(f[self.free])
        react = self.K @ u - f
        resid = float(np.linalg.norm(react[self.free]) / max(np.linalg.norm(f), 1e-12))
        sup = (3 * self.support[:, None] + np.arange(3)).ravel()
        R = react[sup].reshape(-1, 3)
        P = self.xyz[self.support]
        reaction_force = R.sum(axis=0)
        reaction_moment = np.cross(P, R).sum(axis=0)  # about the joint frame's origin
        ue = u[self.edof]
        alpha = ue @ self.brick.A.T
        eps = np.einsum("gij,ej->egi", self.brick.B, ue) + np.einsum("gij,ej->egi", self.brick.G, alpha)
        sig = eps @ self.brick.D.T
        vm = np.sqrt(0.5 * ((sig[..., 0] - sig[..., 1]) ** 2 + (sig[..., 1] - sig[..., 2]) ** 2
                            + (sig[..., 2] - sig[..., 0]) ** 2) + 3 * (sig[..., 3] ** 2 + sig[..., 4] ** 2 + sig[..., 5] ** 2))
        vme = vm.max(axis=1)
        vm_mean = vm.mean(axis=1)
        # an element touching the support or a load patch is a singularity of the model: its stress is peak only
        return dict(u=u, vm=vme, vm_mean=vm_mean, residual=resid, reaction_force=reaction_force, reaction_moment=reaction_moment)

    def deflection(self, u: np.ndarray, point=None) -> float:
        """The largest node displacement (m), the support held."""
        return float(np.linalg.norm(u.reshape(-1, 3), axis=1).max())


# ============================================================ the arm
def _rot(R, v):
    return np.asarray(R) @ np.asarray(v, float)


@dataclass
class JointRow:
    name: str
    jid: int
    link: str
    idx_q: int
    idx_v: int
    nq: int
    lower: float
    upper: float
    velocity: float
    effort: float


class Design:
    """The spec's robot: Pinocchio's model with motors and payload added, its links' meshes, its motors."""

    def __init__(self, spec: dict, base: Path = Path(".")):
        import pinocchio as pin

        from robotnode.actuator import per_joint
        from robotnode.model import PinURDF
        from robotnode.urdf.prepare import prepare

        self.pin, self.spec, self.base = pin, spec, Path(base)
        urdf = Path(spec["urdf"]).expanduser()
        urdf = urdf if urdf.is_absolute() else (self.base / urdf).resolve()
        prep = prepare(urdf)
        self.urdf = prep.urdf
        self.warnings = [f"missing file {u}: {why}" for u, why in prep.missing] + list(prep.warnings)
        self.kin = PinURDF.load(prep.urdf)
        self.model = self.kin.model
        self.model.gravity.linear = np.array([0.0, 0.0, -float(spec.get("gravity", G))])
        self.names = [j["name"] for j in self.kin.joints if j["nv"] == 1]
        child = self._child_links(prep.urdf)
        self.rows: list[JointRow] = []
        for n in self.names:
            j = self.kin.by_name[n]
            i = j["id"]
            self.rows.append(JointRow(n, i, child.get(n, n), j["idx_q"], j["idx_v"], j["nq"], j["lower"], j["upper"],
                                      float(self.model.velocityLimit[j["idx_v"]]), float(self.model.effortLimit[j["idx_v"]])))
        n = len(self.rows)
        self.n = n
        mo = spec.get("motion", {})
        self.vfrac = float(mo.get("speed_fraction", 1.0))
        self.synchronised = str(mo.get("profile", "synchronised")) != "independent"  # see samples()
        self.vmax = np.array([r.velocity for r in self.rows]) * self.vfrac
        if mo.get("speed") is not None:   # the speeds asked for, rad/s (or m/s) per joint, in place of fraction x the URDF's limits (which are often placeholders)
            self.vmax = per_joint(mo["speed"], self.names, 1.0)
        self.amax = per_joint(mo.get("accel", 8.0), self.names, 8.0)
        self.struct = {r.jid: copy.deepcopy(self.model.inertias[r.jid]) for r in self.rows}
        self.root_inertia = {i: copy.deepcopy(self.model.inertias[i]) for i in range(self.model.njoints)
                             if i not in {r.jid for r in self.rows}}
        self._motors()
        self.tip = spec.get("tip") or self.rows[-1].link
        pl = spec.get("payload", {}) or {}
        self.payload = (float(pl.get("mass", 0.0)), np.asarray(pl.get("com", [0, 0, 0]), float))
        self.tip_row = next((r for r in self.rows if r.link == self.tip), self.rows[-1])
        self.q_cache = None
        self.override: dict[int, tuple] = {}  # jid -> (mass, com, I): a redesigned link
        self.apply()

    # ---- model assembly ----
    @staticmethod
    def _child_links(urdf: Path) -> dict[str, str]:
        return {j.get("name"): j.find("child").get("link") for j in ET.parse(urdf).getroot().iterfind("joint")}

    def _motors(self) -> None:
        sp = self.spec.get("motors", {}) or {}
        cat = sp.get("catalog", {}) or {}
        self.included = bool(sp.get("included_in_links", False))
        self.motor: dict[str, dict] = {}
        for r in self.rows:
            m = (sp.get("joints", {}) or {}).get(r.name)
            if not m:
                continue
            d = dict(cat.get(m.get("motor"), {})) if m.get("motor") else {}
            d.update({k: v for k, v in m.items() if k != "motor"})
            d.setdefault("gear", 1.0)
            d.setdefault("efficiency", 0.9)
            d["name"] = m.get("motor", r.name)
            self.motor[r.name] = d

    def extras(self, r: JointRow) -> list[tuple[float, np.ndarray, str]]:
        """Point masses on a joint's body: (kg, position in the joint's frame, what)."""
        out = []
        for jr in self.rows:
            d = self.motor.get(jr.name)
            if not d or self.included:
                continue
            m = float(d.get("mass", 0.0)) + float(d.get("gear_mass", 0.0))
            if m <= 0:
                continue
            mount = d.get("mount", "parent")
            at = np.asarray(d.get("at", [0, 0, 0]), float)
            if mount == "child" and jr.jid == r.jid:
                out.append((m, at, f"{jr.name} drive"))
            elif mount != "child":
                par = self.model.parents[jr.jid]
                if par == r.jid:  # on the parent's body at the joint's origin
                    out.append((m, np.asarray(self.model.jointPlacements[jr.jid].translation) + at, f"{jr.name} drive"))
        if r.jid == self.tip_row.jid and self.payload[0] > 0:
            out.append((self.payload[0], self.payload[1], "payload"))
        return out

    def apply(self) -> None:
        pin = self.pin
        for r in self.rows:
            I = self.struct[r.jid]
            if r.jid in self.override:
                m, c, Ic = self.override[r.jid]
                I = pin.Inertia(m, np.asarray(c, float), np.asarray(Ic, float))
            for m, p, _ in self.extras(r):
                I = I + pin.Inertia(m, np.asarray(p, float), np.zeros((3, 3)))
            self.model.inertias[r.jid] = I
        # a motor on the root body (the first joint's parent is the universe): its mass is on the fixed base: no load
        self.data = self.model.createData()
        self.motor_arrays()

    def motor_arrays(self) -> None:
        n = self.n
        self.N = np.ones(n)
        self.eta = np.ones(n)
        self.cap_peak = np.full(n, np.nan)
        self.cap_cont = np.full(n, np.nan)
        self.cap_speed = np.full(n, np.nan)
        self.refl = np.zeros(n)
        for k, r in enumerate(self.rows):
            d = self.motor.get(r.name)
            if not d:
                continue
            N, eta = float(d["gear"]), float(d["efficiency"])
            self.N[k], self.eta[k] = N, eta
            pk = float(d.get("peak_torque", d.get("rated_torque", np.nan))) * N * eta
            ct = float(d.get("rated_torque", np.nan)) * N * eta
            if "gear_peak_torque" in d:
                pk = min(pk, float(d["gear_peak_torque"]))
            if "gear_rated_torque" in d:
                ct = min(ct, float(d["gear_rated_torque"]))
            self.cap_peak[k], self.cap_cont[k] = pk, ct
            if "max_speed" in d:
                self.cap_speed[k] = float(d["max_speed"]) / N
            self.refl[k] = float(d.get("rotor_inertia", 0.0)) * N * N

    # ---- configurations and torques ----
    def q_of(self, qj: np.ndarray) -> np.ndarray:
        q = self.pin.neutral(self.model)
        for r, v in zip(self.rows, qj):
            if r.nq == 2:
                q[r.idx_q:r.idx_q + 2] = [math.cos(v), math.sin(v)]
            else:
                q[r.idx_q] = v
        return q

    def v_of(self, vj: np.ndarray) -> np.ndarray:
        v = np.zeros(self.model.nv)
        for r, x in zip(self.rows, vj):
            v[r.idx_v] = x
        return v

    def tau(self, qj, vj=None, aj=None) -> np.ndarray:
        z = np.zeros(self.n)
        vj = z if vj is None else vj
        aj = z if aj is None else aj
        t = self.pin.rnea(self.model, self.data, self.q_of(qj), self.v_of(vj), self.v_of(aj))
        return np.array([t[r.idx_v] for r in self.rows]) + self.refl * aj

    def limits(self):
        lo = np.array([r.lower if r.nq == 1 else -math.pi for r in self.rows])
        hi = np.array([r.upper if r.nq == 1 else math.pi for r in self.rows])
        return lo, hi

    def samples(self, n: int, seed: int = 0):
        rng = np.random.default_rng(seed)
        lo, hi = self.limits()
        Q = rng.uniform(lo, hi, (n, self.n))
        # the corners of the range too: the arm stretched out, folded
        Q[: min(n, 2 ** min(self.n, 6))] = np.array([[lo[j] if (i >> j) & 1 == 0 else hi[j] for j in range(self.n)]
                                                    for i in range(min(n, 2 ** min(self.n, 6)))])
        Vs = rng.choice([-1.0, 1.0], (n, self.n)) * self.vmax
        As = rng.choice([-1.0, 1.0], (n, self.n)) * self.amax
        if self.synchronised:
            # a joint-synchronised move speeds up (or slows down) every joint together: the acceleration of each joint
            # has the sign of its speed (all of them), or the opposite (all of them): not an independent sign per joint
            As = rng.choice([-1.0, 1.0], (n, 1)) * np.sign(Vs) * self.amax
        return Q, Vs, As

    def worst_case(self, n: int = 3000, seed: int = 0) -> dict:
        Q, Vs, As = self.samples(n, seed)
        stat = np.array([self.tau(q) for q in Q])
        dyn = np.array([self.tau(q, v, a) for q, v, a in zip(Q, Vs, As)])
        ks, kd = np.abs(stat).argmax(axis=0), np.abs(dyn).argmax(axis=0)
        j = np.arange(self.n)
        return dict(static=np.abs(stat)[ks, j], static_q=Q[ks], dynamic=np.abs(dyn)[kd, j], dynamic_q=Q[kd],
                    Q=Q, V=Vs, A=As, tau_static=stat, tau_dynamic=dyn)

    def cycle_rms(self, moves: int = 60, dwell: float = 0.3, seed: int = 1, dt: float = 0.01) -> np.ndarray:
        """RMS torque over a cycle of point-to-point moves (trapezoidal speed, joint-synchronised, at the limits)
        between random poses, each followed by a dwell."""
        rng = np.random.default_rng(seed)
        lo, hi = self.limits()
        # poses over the middle of the range: the work area, not the corners
        mid, span = (lo + hi) / 2, (hi - lo) / 2
        pts = mid + rng.uniform(-0.5, 0.5, (moves + 1, self.n)) * span
        ss, T = 0.0, 0.0
        for a, b in zip(pts[:-1], pts[1:]):
            d = np.abs(b - a)
            with np.errstate(divide="ignore", invalid="ignore"):
                Vs = float(np.nanmin(np.where(d > 1e-9, self.vmax / d, np.inf)))
                As = float(np.nanmin(np.where(d > 1e-9, self.amax / d, np.inf)))
            tr = Vs / As
            if Vs * tr >= 1.0:  # triangular
                tr = math.sqrt(1.0 / As)
                Vs = As * tr
                tf = 2 * tr
            else:
                tf = 1.0 / Vs + tr
            ts = np.arange(0, tf, dt)
            for t in ts:
                if t < tr:
                    s, sd, sdd = 0.5 * As * t * t, As * t, As
                elif t < tf - tr:
                    s, sd, sdd = 0.5 * As * tr * tr + Vs * (t - tr), Vs, 0.0
                else:
                    td = tf - t
                    s, sd, sdd = 1 - 0.5 * As * td * td, As * td, -As
                tau = self.tau(a + s * (b - a), sd * (b - a), sdd * (b - a))
                ss += tau * tau * dt
            T += tf
            hold = self.tau(b)
            ss += hold * hold * dwell
            T += dwell
        return np.sqrt(ss / T)

    # ---- the report's numbers ----
    def mass_table(self) -> dict:
        rows = []
        for r in self.rows:
            ms = self.struct[r.jid].mass
            if r.jid in self.override:
                ms = self.override[r.jid][0]
            mo = sum(m for m, _, w in self.extras(r) if w != "payload")
            rows.append(dict(link=r.link, joint=r.name, structure=ms, drives=mo))
        base = sum(I.mass for i, I in self.root_inertia.items())
        # drives mounted on the root body are not in any row: count them
        rooted = 0.0
        if not self.included:
            for jr in self.rows:
                d = self.motor.get(jr.name)
                if d and d.get("mount", "parent") != "child" and self.model.parents[jr.jid] not in {x.jid for x in self.rows}:
                    rooted += float(d.get("mass", 0.0)) + float(d.get("gear_mass", 0.0))
        return dict(rows=rows, base=base + rooted, payload=self.payload[0],
                    total=base + rooted + sum(x["structure"] + x["drives"] for x in rows) + self.payload[0])

    def budget(self, n: int = 3000, seed: int = 0, cycle: bool = True) -> dict:
        w = self.worst_case(n, seed)
        out = dict(joints=[], worst=w)
        rms = self.cycle_rms(seed=seed + 1) if cycle else np.full(self.n, np.nan)
        for k, r in enumerate(self.rows):
            pk, ct, sp = self.cap_peak[k], self.cap_cont[k], self.cap_speed[k]
            peak = max(w["static"][k], w["dynamic"][k])
            row = dict(joint=r.name, link=r.link, static=float(w["static"][k]), dynamic=float(w["dynamic"][k]),
                       peak=float(peak), rms=float(rms[k]), urdf_effort=r.effort, cap_peak=float(pk), cap_cont=float(ct),
                       speed=float(self.vmax[k]), cap_speed=float(sp), gear=float(self.N[k]))
            row["peak_margin"] = float(pk / peak) if np.isfinite(pk) and peak > 0 else float("nan")
            row["cont_margin"] = float(ct / rms[k]) if np.isfinite(ct) and rms[k] > 0 else float("nan")
            row["hold_margin"] = float(ct / w["static"][k]) if np.isfinite(ct) and w["static"][k] > 0 else float("nan")
            row["speed_margin"] = float(sp / self.vmax[k]) if np.isfinite(sp) and self.vmax[k] > 0 else float("nan")
            row["urdf_margin"] = float(r.effort / peak) if r.effort > 0 and peak > 0 else float("nan")
            out["joints"].append(row)
        return out

    def capacity(self, need_sf: float, seed: int = 0, n: int = 1500, hi: float = 200.0) -> dict:
        """The heaviest payload (kg) the motors carry: the peak torque, over the samples, stays within each joint's
        capability (bisection). Limit joint named."""
        base = self.payload
        res = {}

        def peak(m):
            self.payload = (m, base[1])
            self.apply()
            w = self.worst_case(n, seed)
            return np.maximum(w["static"], w["dynamic"])

        def ok(m):
            p = peak(m)
            return np.all(~np.isfinite(self.cap_peak) | (p <= self.cap_peak))

        try:
            if not ok(0.0):
                res = dict(motor=0.0, joint=None)
            elif ok(hi):
                res = dict(motor=hi, joint=None)
            else:
                a, b = 0.0, hi
                for _ in range(14):
                    mid = (a + b) / 2
                    a, b = (mid, b) if ok(mid) else (a, mid)
                p = peak(b)
                ratio = np.where(np.isfinite(self.cap_peak), p / self.cap_peak, 0)
                res = dict(motor=a, joint=self.rows[int(np.argmax(ratio))].name)
        finally:
            self.payload = base
            self.apply()
        return res


# ============================================================ links: geometry and the FEM load cases
def _geometry(design: Design, shapes: str = "collision") -> dict[int, list]:
    """jid -> [(mesh path, scale (3), 4x4 transform from the mesh to the joint's frame)]."""
    pin, model = design.pin, design.model
    root = ET.parse(design.urdf).getroot()
    out: dict[int, list] = {}
    for link in root.iterfind("link"):
        name = link.get("name")
        if not model.existFrame(name):
            continue
        fr = model.frames[model.getFrameId(name)]
        items = link.findall(shapes) or link.findall("visual")
        for it in items:
            mesh = it.find("geometry/mesh")
            if mesh is None:
                continue
            o = it.find("origin")
            xyz = [float(x) for x in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
            rpy = [float(x) for x in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
            Rg = pin.rpy.rpyToMatrix(*rpy)
            M = fr.placement * pin.SE3(Rg, np.array(xyz))
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = M.rotation, M.translation
            sc = [float(x) for x in mesh.get("scale", "1 1 1").split()]
            out.setdefault(fr.parentJoint, []).append((mesh.get("filename"), np.array(sc), T))
    return out


def _meshes(items) -> list:
    import trimesh

    out = []
    for fn, sc, T in items:
        m = trimesh.load(fn, force="mesh", process=False)
        m = m.copy()
        if not np.allclose(sc, 1.0):
            m.apply_transform(np.diag([*sc, 1.0]))
        m.apply_transform(T)
        if m.volume < 0:  # a mirrored mesh (a left arm from the right one's), or one wound the other way: inside out
            m.invert()
        out.append(m)
    return out


class Structure:
    """Every moving joint's body as a FEM model, and the load cases the worst samples give."""

    def __init__(self, design: Design, max_elems: int = 60000, shapes: str = "collision"):
        self.d = design
        self.max_elems = max_elems
        self.geom = _geometry(design, shapes)
        self.mesh_cache: dict[int, list] = {}

    def material(self, link: str) -> tuple[str, dict]:
        sp = self.d.spec.get("materials", {}) or {}
        cat = {**MATERIALS, **{k: {**v, "yield_": v.get("yield", v.get("yield_"))} for k, v in (sp.get("catalog", {}) or {}).items()}}
        name = (sp.get("links", {}) or {}).get(link, sp.get("default", "aluminium 6061-T6"))
        return name, cat[name]

    def body_meshes(self, r: JointRow) -> list:
        if r.jid not in self.mesh_cache:
            self.mesh_cache[r.jid] = _meshes(self.geom.get(r.jid, []))
        return self.mesh_cache[r.jid]

    def attach_points(self, r: JointRow) -> list[np.ndarray]:
        return [np.zeros(3)] + [np.asarray(self.d.model.jointPlacements[c.jid].translation, float)
                               for c in self.d.rows if self.d.model.parents[c.jid] == r.jid]

    def build(self, r: JointRow, shell: float | str | None = "auto", material: str | None = None,
              pitch: float | None = None) -> dict:
        """The link's FEM model with a wall (mm; 'auto': matches the CAD mass; None: solid). Returns the model and its
        numbers: the mass the cubes weigh, and the density used."""
        d = self.d
        meshes = self.body_meshes(r)
        if not meshes:
            return {}
        mname, mat = self.material(r.link)
        if material:
            mname, mat = material, {**MATERIALS}[material]
        m_cad = float(d.struct[r.jid].mass)
        lo = np.min([m.bounds[0] for m in meshes], axis=0)
        hi = np.max([m.bounds[1] for m in meshes], axis=0)
        ext = hi - lo
        area = float(sum(m.area for m in meshes))
        vol_surf = float(sum(abs(m.volume) for m in meshes))
        rho = mat["rho"]
        t_mm = None
        if shell == "auto":
            t_est = min(m_cad / (rho * max(area, 1e-9)), float(ext.min()) / 2) if m_cad < rho * vol_surf else None
            t_mm = None if t_est is None else t_est * 1e3
        elif shell not in (None, 0):
            t_mm = float(shell)
        t = None if t_mm is None else t_mm / 1e3
        h = pitch or (float(ext.max()) / 40.0)
        if t is not None:
            h = min(h, t / 2.0) if pitch is None else h
        warn = []
        lo_h = float(ext.max()) / 220.0
        h = max(h, lo_h)
        # keep the count of bricks in range
        for _ in range(8):
            vox = voxelize(meshes, h)
            if t is None:
                nel = vox.count
            else:
                nel = hollow(vox, max(1, round(t / h)), []).count
            if nel <= self.max_elems:
                break
            h *= (nel / self.max_elems) ** (1 / 3 if t is None else 1 / 2) * 1.02
        else:
            warn.append(f"{r.link}: more than {self.max_elems} bricks")
        keep_r = max(2.5 * h, 0.5 * float(np.sort(ext)[1]))
        spots = [(p, min(keep_r, 0.35 * float(ext.max()))) for p in self.attach_points(r)]
        if t is None:
            body = vox
            k = None
        else:
            k = max(1, round(t / h))
            body = hollow(vox, k, spots)
            if t < 1.5 * h:
                warn.append(f"{r.link}: wall {t * 1e3:.1f} mm is under 1.5 bricks ({h * 1e3:.1f} mm): raise max_elems")
        body, dropped = largest_component(body)
        if dropped:
            warn.append(f"{r.link}: {dropped} of {dropped + body.count} bricks are in pieces not joined to the main body "
                        f"({100 * dropped / (dropped + body.count):.1f}%): left out (the CAD has bodies that touch only through bolts)")
        vol = body.count * h ** 3
        if t is None and rho * vol < m_cad:  # the CAD says heavier than the material: a denser one
            rho_eff = m_cad / vol
            warn.append(f"{r.link}: CAD mass {m_cad:.2f} kg is over the solid {mname} ({rho * vol:.2f} kg): density raised")
        else:
            rho_eff = m_cad / vol if shell == "auto" else rho
        support_r = min(max(2.5 * h, 0.5 * float(np.sort(ext)[1])), 0.35 * float(ext.max()))
        fem = LinkFEM(body, mat, rho_eff, np.zeros(3), support_r)
        m, com, I = voxel_inertial(body, rho_eff)
        return dict(fem=fem, h=h, wall=None if k is None else k * h, material=mname, rho=rho_eff, mass=m, com=com,
                    inertia=I, warnings=warn, support_r=support_r, bricks=body.count, mat=mat)

    # ---- the load case of a pose ----
    def loads(self, r: JointRow, qj, vj, aj) -> dict:
        """The wrench the neighbours put on this body at a sample, the acceleration field, the point masses."""
        d, pin = self.d, self.d.pin
        model, data = d.model, d.data
        pin.rnea(model, data, d.q_of(qj), d.v_of(vj), d.v_of(aj))
        f = data.f[r.jid]
        prox = (np.array(f.linear), np.array(f.angular))
        a = data.a_gf[r.jid]
        v = data.v[r.jid]
        a0 = np.array(a.linear) + np.cross(v.angular, v.linear)
        alpha, om = np.array(a.angular), np.array(v.angular)
        children = []
        for c in d.rows:
            if model.parents[c.jid] == r.jid:
                fc = data.f[c.jid]
                Rc = data.liMi[c.jid].rotation
                p = np.array(data.liMi[c.jid].translation)
                children.append((p, -(Rc @ np.array(fc.linear)), -(Rc @ np.array(fc.angular))))
        return dict(prox=prox, a0=a0, alpha=alpha, om=om, children=children)

    def case(self, built: dict, r: JointRow, ld: dict) -> dict:
        fem: LinkFEM = built["fem"]
        rho = built["rho"]
        f = np.zeros(fem.ndof)

        def acc(pts):
            return ld["a0"] + np.cross(ld["alpha"], pts) + np.cross(ld["om"], np.cross(ld["om"], pts))

        fem.body_force(f, lambda pts: -rho * acc(pts))  # d'Alembert, gravity inside Pinocchio's accelerations
        for p, F, M in ld["children"]:
            fem.spread_wrench(f, p, F, M, built["support_r"])
        for m, p, _what in self.d.extras(r):
            fem.spread_wrench(f, p, -m * acc(p[None, :])[0], np.zeros(3), built["support_r"])
        out = fem.solve(f)
        # the support's reaction against the RNEA's proximal wrench (the load path's check)
        Fp, Mp = ld["prox"]
        out["load_path_force_err"] = float(np.linalg.norm(out["reaction_force"] - Fp) / max(np.linalg.norm(Fp), 1e-9))
        out["load_path_moment_err"] = float(np.linalg.norm(out["reaction_moment"] - Mp) / max(np.linalg.norm(Mp), 1e-9))
        out["prox"] = (float(np.linalg.norm(Fp)), float(np.linalg.norm(Mp)))
        return out

    def pick_cases(self, w: dict, r: JointRow, how_many: int = 2) -> list[int]:
        """The samples that load this body most (the moment and the force of its proximal wrench, with its length)."""
        d = self.d
        L = max(float(np.linalg.norm(self.attach_points(r)[-1])), 0.1)
        score = []
        sel = list(range(0, len(w["Q"]), max(1, len(w["Q"]) // 400)))
        for k in sel:
            ld = self.loads(r, w["Q"][k], w["V"][k], w["A"][k])
            score.append(np.linalg.norm(ld["prox"][1]) + L * np.linalg.norm(ld["prox"][0]))
        # also the static ones: slow, the arm out
        order = np.argsort(score)[::-1]
        return [sel[i] for i in order[:how_many]]

    def check_link(self, r: JointRow, w: dict, shell="auto", material=None, sf_need: float = 2.0, cases: int = 2,
                   pitch=None, pct: float = 99.5) -> dict:
        b = self.build(r, shell, material, pitch)
        if not b:
            return {}
        picks = self.pick_cases(w, r, cases)
        worst = None
        for k in picks:
            ld = self.loads(r, w["Q"][k], w["V"][k], w["A"][k])
            res = self.case(b, r, ld)
            vm = res["vm"]
            stat = float(np.percentile(vm, pct))
            defl = b["fem"].deflection(res["u"])
            row = dict(stress=stat, peak=float(vm.max()), deflection=defl, k=k, **{kk: res[kk] for kk in
                       ("load_path_force_err", "load_path_moment_err", "prox")})
            if worst is None or row["stress"] > worst["stress"]:
                worst = row
        yield_ = b["mat"].get("yield_", b["mat"].get("yield"))
        span = max([float(np.linalg.norm(p)) for p in self.attach_points(r)])
        housed = span < 2.5 * b["support_r"]  # the next joint sits at the support: no load path through the link
        return dict(link=r.link, housing=housed, joint=r.name, material=b["material"], wall_mm=None if b["wall"] is None else b["wall"] * 1e3,
                    h_mm=b["h"] * 1e3, bricks=b["bricks"], mass=b["mass"], com=b["com"], inertia=b["inertia"],
                    stress=worst["stress"], peak=worst["peak"], deflection_mm=worst["deflection"] * 1e3,
                    sf=float("inf") if housed or worst["stress"] <= 0 else float(yield_ / worst["stress"]), yield_=yield_,
                    need=sf_need, load_force_err=worst["load_path_force_err"], load_moment_err=worst["load_path_moment_err"],
                    prox=worst["prox"], warnings=b["warnings"], case=worst["k"], _b=b)


# ============================================================ the whole check
def run(spec: dict, base: Path = Path("."), fem: bool = True, sweep: dict | None = None, samples: int = 3000,
        log=print) -> dict:
    d = Design(spec, base)
    sf = float(spec.get("safety_factor", 2.0))
    out: dict = dict(spec=spec, warnings=list(d.warnings))
    out["mass"] = d.mass_table()
    log(f"budget: {samples} sampled poses")
    out["budget"] = d.budget(samples)
    w = out["budget"]["worst"]
    out["capacity"] = {"motor": d.capacity(sf)} if not np.isnan(d.cap_peak).all() else {}
    if fem:
        st = Structure(d, int(spec.get("fem", {}).get("max_elems", 60000)), spec.get("geometry", "collision"))
        links = []
        for r in d.rows:
            if not st.geom.get(r.jid):
                continue
            log(f"FEM: {r.link}")
            res = st.check_link(r, w, spec.get("shell", "auto"), sf_need=sf, cases=int(spec.get("fem", {}).get("cases", 2)))
            if res:
                links.append(res)
        out["links"] = links
        out["solver"] = LinkFEM.last_solver
        # the payload capacity by strength: stress is affine in the payload mass on a fixed pose: two runs
        out["capacity"]["links"] = _link_capacity(d, st, links, w, sf)
        if sweep:
            out["sweep"] = {}
            for name, walls in sweep.items():
                out["sweep"][name] = tradeoff(d, st, name, walls, w, sf, spec, log)
    return out


def _link_capacity(d: Design, st: Structure, links: list, w: dict, sf: float) -> dict:
    """Per link, the payload (kg) at which its safety factor reaches the one asked, from stress at 0 and at the
    nominal payload on the same load case (the loads are affine in the payload)."""
    res = {}
    m1 = d.payload[0]
    if m1 <= 0:
        return res
    for L in links:
        if L["housing"]:
            continue
        r = next(x for x in d.rows if x.name == L["joint"])
        k = L["case"]
        b = L["_b"]
        s1 = L["stress"]
        d.payload = (0.0, d.payload[1])
        d.apply()
        try:
            ld = st.loads(r, w["Q"][k], w["V"][k], w["A"][k])
            s0 = float(np.percentile(st.case(b, r, ld)["vm"], 99.5))
        finally:
            d.payload = (m1, d.payload[1])
            d.apply()
        yield_ = L["yield_"]
        allow = yield_ / sf
        slope = (s1 - s0) / m1
        res[L["link"]] = float("inf") if slope <= 0 else max(0.0, (allow - s0) / slope)
    return res


def tradeoff(d: Design, st: Structure, link: str, walls: list, w: dict, sf: float, spec: dict, log=print) -> list:
    """A link redesigned: wall thicknesses (mm; None: solid) and materials. The rest of the arm as it is; the link's
    mass, inertia and centre of mass from the cubes, then the torque budget again and the FEM."""
    r = next(x for x in d.rows if x.link == link or x.name == link)
    rows = []
    mats = [None]
    if isinstance(walls, dict):
        mats = walls.get("materials", [None])
        walls = walls["walls"]
    for mat in mats:
        for t in walls:
            res = st.check_link(r, w, None if t in (None, "solid") else t, material=mat, sf_need=sf)
            if not res:
                continue
            d.override[r.jid] = (res["mass"], res["com"], res["inertia"])
            d.apply()
            try:
                bud = d.budget(1500, 0, cycle=False)
                cap = d.capacity(sf, n=800)
            finally:
                d.override.pop(r.jid, None)
                d.apply()
            margins = [j["peak_margin"] for j in bud["joints"] if np.isfinite(j["peak_margin"])]
            rows.append(dict(wall_mm=res["wall_mm"], material=res["material"], link_mass=res["mass"],
                             sf=res["sf"], deflection_mm=res["deflection_mm"], stress=res["stress"], bricks=res["bricks"],
                             min_motor_margin=min(margins) if margins else float("nan"),
                             arm_mass=d.mass_table()["total"] - d.mass_table()["payload"] +
                             (res["mass"] - d.struct[r.jid].mass), payload_capacity=cap.get("motor"),
                             limit=cap.get("joint"), warnings=res["warnings"]))
            log(f"  {link} {res['material']} wall {res['wall_mm']}: {res['mass']:.2f} kg, SF {res['sf']:.2f}")
    return rows


# ============================================================ report
def _f(x, nd=1, none="-"):
    return none if x is None or (isinstance(x, float) and not np.isfinite(x)) else f"{x:.{nd}f}"


def report(out: dict) -> str:
    spec = out["spec"]
    sf = float(spec.get("safety_factor", 2.0))
    L = ["# Design check", ""]
    L.append(f"Robot `{spec['urdf']}`; payload {out['mass']['payload']:.1f} kg; required safety factor {sf:g}; "
             f"motion limits: speed x{spec.get('motion', {}).get('speed_fraction', 1.0)}, "
             f"accel {spec.get('motion', {}).get('accel', 8.0)} rad/s^2.")
    for w in out["warnings"]:
        L.append(f"- warning: {w}")
    verdicts = []
    # mass
    m = out["mass"]
    L += ["", "## Mass budget", "", "| link (joint) | structure kg | drive kg |", "|---|---:|---:|"]
    for r in m["rows"]:
        L.append(f"| {r['link']} ({r['joint']}) | {r['structure']:.2f} | {r['drives']:.2f} |")
    L += ["", f"Base and fixed parts {m['base']:.2f} kg; payload {m['payload']:.2f} kg; **total {m['total']:.2f} kg** "
          f"(without payload {m['total'] - m['payload']:.2f} kg). Payload to arm mass {m['payload'] / max(m['total'] - m['payload'], 1e-9):.2f}."]
    # torque
    L += ["", "## Torque budget", "",
          "Peak: the larger of holding and moving at the limits, the worst of the sampled poses. RMS: a pick-and-place-like "
          "cycle. Capability: motor torque x gear x efficiency.", "",
          "| joint | hold N m | moving N m | peak N m | RMS N m | peak cap. N m | cont. cap. N m | peak margin | cont. margin | speed rad/s | speed margin |",
          "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for j in out["budget"]["joints"]:
        L.append(f"| {j['joint']} | {j['static']:.1f} | {j['dynamic']:.1f} | {j['peak']:.1f} | {_f(j['rms'])} | {_f(j['cap_peak'])} | "
                 f"{_f(j['cap_cont'])} | {_f(j['peak_margin'], 2)} | {_f(j['cont_margin'], 2)} | {j['speed']:.2f} | {_f(j['speed_margin'], 2)} |")
        for what, v in (("peak torque", j["peak_margin"]), ("continuous torque", j["cont_margin"]), ("hold", j["hold_margin"]),
                        ("speed", j["speed_margin"])):
            if np.isfinite(v) and v < 1.0:
                verdicts.append(f"FAIL {j['joint']}: {what} margin {v:.2f} (<1)")
            elif np.isfinite(v) and v < 1.2:
                verdicts.append(f"warn {j['joint']}: {what} margin {v:.2f} (<1.2)")
    cap = out.get("capacity", {})
    if cap.get("motor"):
        c = cap["motor"]
        L += ["", f"Payload the motors carry: **{c['motor']:.1f} kg**" + (f" (first limit: {c['joint']})" if c.get("joint") else "") + "."]
    # strength
    if out.get("links"):
        L += ["", "## Strength (voxel FEM)", "",
              "| link | material | wall mm | bricks | link kg | stress MPa | peak MPa | yield MPa | safety factor | tip defl. mm | load-path check |",
              "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|"]
        for s in out["links"]:
            if s["housing"]:
                L.append(f"| {s['link']} | {s['material']} | {_f(s['wall_mm'])} | {s['bricks']} | {s['mass']:.2f} | n/a | n/a | "
                         f"{s['yield_'] / 1e6:.0f} | n/a | n/a | joint housing: the next joint is at the support |")
                continue
            L.append(f"| {s['link']} | {s['material']} | {_f(s['wall_mm'])} | {s['bricks']} | {s['mass']:.2f} | {s['stress'] / 1e6:.1f} | "
                     f"{s['peak'] / 1e6:.1f} | {s['yield_'] / 1e6:.0f} | {s['sf']:.2f} | {s['deflection_mm']:.2f} | "
                     f"F {s['load_force_err'] * 100:.0f}%, M {s['load_moment_err'] * 100:.0f}% |")
            if s["sf"] < s["need"]:
                verdicts.append(f"FAIL {s['link']}: safety factor {s['sf']:.2f} < {s['need']:g}")
            for wmsg in s["warnings"]:
                L.append(f"<!-- {wmsg} -->")
        L += ["", "Load-path check: the FEM support reaction against the proximal wrench of the rigid-body dynamics "
              "(force and moment, relative difference; a few percent expected, more where the link's CAD centre of mass "
              "is not where its mesh puts it)."]
        lc = cap.get("links", {})
        if lc:
            L += ["", "Payload each link carries at the required safety factor (stress affine in the payload): " +
                  ", ".join(f"{k} {'inf' if not np.isfinite(v) else f'{v:.1f}'} kg" for k, v in lc.items()) + "."]
    # trade-off
    for name, rows in out.get("sweep", {}).items():
        L += ["", f"## Trade-off: {name}", "",
              "| material | wall mm | link kg | arm kg | stress MPa | safety factor | tip defl. mm | min motor margin | payload capacity kg | limited by |",
              "|---|---:|---:|---:|---:|---:|---:|---:|---:|---|"]
        for t in rows:
            L.append(f"| {t['material']} | {_f(t['wall_mm'])} | {t['link_mass']:.2f} | {t['arm_mass']:.2f} | {t['stress'] / 1e6:.1f} | "
                     f"{t['sf']:.2f} | {t['deflection_mm']:.2f} | {_f(t['min_motor_margin'], 2)} | {_f(t['payload_capacity'])} | {t['limit'] or '-'} |")
    L += ["", "## Verdict", ""]
    L += [f"- {v}" for v in verdicts] if verdicts else ["- every margin is above its limit"]
    return "\n".join(L) + "\n"


def to_json(out: dict) -> dict:
    def conv(o):
        if isinstance(o, dict):
            return {k: conv(v) for k, v in o.items() if k != "worst" and not str(k).startswith("_")}
        if isinstance(o, (list, tuple)):
            return [conv(x) for x in o]
        if isinstance(o, np.ndarray):
            return o.tolist()
        if isinstance(o, (np.floating, np.integer)):
            return o.item()
        return o

    return conv(out)


def main(argv=None) -> int:
    import argparse
    import json

    import yaml

    ap = argparse.ArgumentParser(prog="worldstudio design-check", description=__doc__.split("\n\n")[0])
    ap.add_argument("spec")
    ap.add_argument("--out", help="the report (markdown)")
    ap.add_argument("--json", help="the numbers (JSON)")
    ap.add_argument("--no-fem", action="store_true", help="the mass and torque budget only")
    ap.add_argument("--sweep", action="append", default=[], metavar="LINK=T1,T2,..",
                    help="trade-off: this link's wall thickness (mm; 'solid') for each value")
    ap.add_argument("--samples", type=int, default=3000)
    a = ap.parse_args(argv)
    sp = Path(a.spec)
    spec = yaml.safe_load(sp.read_text())
    sweep = dict(spec.get("sweep", {}) or {})
    for s in a.sweep:
        k, v = s.split("=", 1)
        sweep[k] = [None if x == "solid" else float(x) for x in v.split(",")]
    out = run(spec, sp.parent, fem=not a.no_fem, sweep=sweep or None, samples=a.samples)
    text = report(out)
    if a.out:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text(text, encoding="utf-8")
    else:
        import sys

        sys.stdout.buffer.write(text.encode("utf-8"))
    if a.json:
        Path(a.json).write_text(json.dumps(to_json(out), indent=1))
    return 1 if "FAIL" in text.split("## Verdict")[-1] else 0


if __name__ == "__main__":
    raise SystemExit(main())
