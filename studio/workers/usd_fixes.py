"""Two fixes to a URDF converted by NVIDIA's urdf-usd-converter, so PhysX simulates the URDF's robot.

Both come from links with no <inertial> (massless in the URDF, in MuJoCo and in Pinocchio):

- fix_massless: a massless link with collision shapes becomes a rigid body without a MassAPI, and PhysX then computes
  its mass from those shapes at 1000 kg/m^3. ANYmal D's base has no <inertial> (its mass is on the fixed link
  base_inertia), so PhysX gave it about 52 kg and the robot 103 kg instead of 51.54. Such bodies get 1 g and a small
  inertia (PhysX needs a positive mass on an articulation link).
- fix_xform_joints: a massless link with no shapes becomes a plain Xform inside its parent's body, not a body. A
  joint to its children then has that Xform as body0, which PhysX takes for the world. ANYmal D's lidar hangs from
  lidar_parent like that: fixed to the world, or, with a floating base, a free body of its own (0.9 kg missing from
  the robot). body0 becomes the rigid body that holds the Xform, with the joint frame carried over.

pxr is imported inside, so a module without Isaac Sim can import this one.
"""

from __future__ import annotations

MASS = 1e-3  # kg
INERTIA = 1e-6  # kg m^2, each principal axis


def fix_massless(root) -> list[str]:
    """Every rigid body under the prim `root` (on an open stage) without a MassAPI gets MASS and INERTIA, authored on
    the stage's edit target. Returns their paths."""
    from pxr import Gf, Usd, UsdPhysics

    fixed = []
    for p in Usd.PrimRange(root):
        if p.HasAPI(UsdPhysics.RigidBodyAPI) and not p.HasAPI(UsdPhysics.MassAPI):
            m = UsdPhysics.MassAPI.Apply(p)
            m.CreateMassAttr(MASS)
            m.CreateDiagonalInertiaAttr(Gf.Vec3f(INERTIA, INERTIA, INERTIA))
            fixed.append(str(p.GetPath()))
    return fixed


def _body_above(prim):
    """The nearest ancestor of `prim` with a RigidBodyAPI, or None."""
    from pxr import UsdPhysics

    p = prim.GetParent()
    while p and p.IsValid() and not p.IsPseudoRoot():
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            return p
        p = p.GetParent()
    return None


def fix_xform_joints(root) -> list[str]:
    """Every joint under `root` whose body0 is not a rigid body but lies inside one: body0 becomes that body, and
    localPos0 / localRot0 the same frame expressed in it. A body0 outside every body (the converter's root joint to
    the world) is left alone. Returns the joints' paths."""
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    stage = root.GetStage()
    cache = UsdGeom.XformCache()
    fixed = []
    for p in Usd.PrimRange(root):
        if not p.IsA(UsdPhysics.Joint):
            continue
        j = UsdPhysics.Joint(p)
        targets = j.GetBody0Rel().GetTargets()
        if not targets:
            continue
        b0 = stage.GetPrimAtPath(targets[0])
        if not b0 or b0.HasAPI(UsdPhysics.RigidBodyAPI):
            continue
        body = _body_above(b0)
        if body is None:
            continue
        # the Xform in the body's frame (USD: row vectors, local-to-world on the right)
        rel = cache.GetLocalToWorldTransform(b0) * cache.GetLocalToWorldTransform(body).GetInverse()
        rel.Orthonormalize()
        pos = j.GetLocalPos0Attr().Get() or Gf.Vec3f(0, 0, 0)
        rot = j.GetLocalRot0Attr().Get() or Gf.Quatf(1, 0, 0, 0)
        frame = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Quatd(rot))) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(pos))
        frame = frame * rel
        j.GetBody0Rel().SetTargets([body.GetPath()])
        j.GetLocalPos0Attr().Set(Gf.Vec3f(frame.ExtractTranslation()))
        j.GetLocalRot0Attr().Set(Gf.Quatf(frame.ExtractRotationQuat()))
        fixed.append(str(p.GetPath()))
    return fixed
