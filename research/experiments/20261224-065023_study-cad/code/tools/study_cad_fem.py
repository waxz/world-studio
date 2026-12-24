"""Tip stiffness of a link from its CAD solid: small-strain finite elements (quadratic tetrahedra), one end held, the other end moved as a rigid body.
Units N, mm, rad; a 6x6 matrix is ordered move x, y, z, turn about x, y, z."""
import gmsh
import numpy as np
import skfem as fem
from pypardiso import PyPardisoSolver
from skfem.models.elasticity import lame_parameters, linear_elasticity

E, NU = 70e3, .33                                    # aluminium 5052, MPa


def mesh_step(path, size, box=None):
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    if box:
        gmsh.model.occ.addBox(*box)
    else:
        gmsh.model.occ.importShapes(str(path))
    return _mesh(size)


def _mesh(size):
    gmsh.model.occ.synchronize()
    gmsh.option.setNumber("Mesh.MeshSizeMax", size)
    gmsh.option.setNumber("Mesh.MeshSizeMin", size / 3)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 8)
    gmsh.model.mesh.generate(3)
    tag, xyz, _ = gmsh.model.mesh.getNodes()
    P = xyz.reshape(-1, 3)
    at = np.zeros(int(tag.max()) + 1, int)
    at[tag.astype(int)] = np.arange(len(tag))
    T = at[gmsh.model.mesh.getElementsByType(4)[1].astype(int)].reshape(-1, 4)
    vol = sum(gmsh.model.occ.getMass(3, t) for _, t in gmsh.model.getEntities(3))
    gmsh.finalize()
    used, T = np.unique(T, return_inverse=True)
    return P[used], T.reshape(-1, 4), vol


def stiffness(P, T, held, moved, ref):
    """6x6 stiffness of the moved node set about ref while the held set is fixed; held and moved are functions of the point array (3, n)"""
    m = fem.MeshTet(P.T, T.T)
    b = fem.Basis(m, fem.ElementVector(fem.ElementTetP2()), intorder=2)
    K = fem.asm(linear_elasticity(*lame_parameters(E, NU)), b).tocsr()
    X, comp = b.doflocs, np.zeros(b.N, int)
    for d in range(3):
        for dofs in (b.nodal_dofs, b.edge_dofs):
            comp[dofs[d]] = d
    H, M = np.flatnonzero(held(X)), np.flatnonzero(moved(X))
    I = np.setdiff1d(np.arange(b.N), np.r_[H, M])
    U = np.zeros((b.N, 6))
    r = X[:, M] - np.asarray(ref, float)[:, None]
    for j in range(3):
        U[M[comp[M] == j], j] = 1
        w = np.cross(np.eye(3)[j], r.T)
        U[M, 3 + j] = w[np.arange(len(M)), comp[M]]
    s = PyPardisoSolver()
    F = -(K[I][:, M] @ U[M])
    U[I] = s.solve(K[I][:, I].tocsr(), F)
    s.free_memory(everything=True)
    return U.T @ (K @ U), b.N


def bar_check():
    """a 200 x 20 x 10 mm bar held at one end: tip compliance against beam theory (bending with shear, torsion, stretch)"""
    L, w, h = 200., 20., 10.
    P, T, v = mesh_step(None, 5., (0, -w / 2, -h / 2, L, w, h))
    K, n = stiffness(P, T, lambda X: X[0] < 1e-6, lambda X: X[0] > L - 1e-6, (L, 0, 0))
    C, G = np.linalg.inv(K), E / 2 / (1 + NU)
    J = w * h ** 3 * (1 / 3 - .21 * h / w * (1 - (h / w) ** 4 / 12))
    beam = [L / E / w / h, L ** 3 / 3 / E / (h * w ** 3 / 12) + 1.2 * L / G / w / h, L ** 3 / 3 / E / (w * h ** 3 / 12) + 1.2 * L / G / w / h, L / G / J]
    return [C[i, i] / t for i, t in enumerate(beam)], n


def tube(x0, x1, a, b, t, size):
    """mesh of a rectangular tube along x: outside a (y) x b (z), wall t, open at both ends"""
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    o = gmsh.model.occ.addBox(x0, -a / 2, -b / 2, x1 - x0, a, b)
    i = gmsh.model.occ.addBox(x0 - 1, -a / 2 + t, -b / 2 + t, x1 - x0 + 2, a - 2 * t, b - 2 * t)
    gmsh.model.occ.cut([(3, o)], [(3, i)])
    return _mesh(size)
