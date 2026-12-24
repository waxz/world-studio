"""An animation for every design and control metric: the simulated arm on the left, the quantity it measures on the right.

    MUJOCO_GL=egl PYTHONPATH=robotnode/src:linkmsg/src python tools/metric_animations.py OUT_DIR [name ...]

Arms: examples/rebot_reference (today's reBot) and examples/rebot_codesign (tools/export_design.py). Motors are drawn red. Every curve is computed or simulated here,
none is drawn by hand; slow motion and the speeds used are written in the pictures.
"""
import copy
import io
import json
import sys
from pathlib import Path

import imageio
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

from robotnode import drive_arch as da  # noqa: E402
from robotnode.config import load  # noqa: E402
from robotnode.control.kinematics import Kinematics  # noqa: E402
from robotnode.design_tests import even_poses, level_pose  # noqa: E402
from robotnode.runner.mujoco import actuator  # noqa: E402
from robotnode.urdf.mujoco import load_robot  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
RED, INK, GREY, GREEN = "#B01E2D", "#1A1A1A", "#9AA0A6", "#2E7D32"
plt.rcParams.update({"font.size": 10.5, "axes.spines.top": False, "axes.spines.right": False, "axes.edgecolor": "#BFC3C8", "text.color": INK, "axes.labelcolor": INK,
                     "font.family": "DejaVu Sans"})
W, H = 624, 624
DPI = 130


class Arm:
    def __init__(self, urdf, joints, tip, w=W, h=H, motors=True):
        s = load_robot(self._red_motors(Path(urdf)) if motors else Path(urdf), "fixed")[0]
        for g in list(s.geoms):
            if g.group == 0 and any(x.group == 1 for x in s.geoms):
                s.delete(g)
        s.visual.global_.offwidth, s.visual.global_.offheight = max(w, 1280), max(h, 960)
        s.visual.headlight.ambient[:] = [.45] * 3
        s.visual.headlight.diffuse[:] = [.45] * 3
        s.visual.headlight.specular[:] = [.1] * 3
        s.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT, rgb1=[1, 1, 1], rgb2=[1, 1, 1], width=64, height=64)
        s.worldbody.add_light(pos=[.6, -1.2, 2.2], dir=[-.3, .5, -1], diffuse=[.45] * 3, castshadow=True, type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
        s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[.62, .42, .01], rgba=[.93, .935, .945, 1], pos=[.12, 0, -.011])
        self.m = m = s.compile()
        for i in range(m.ngeom):
            if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH:
                if motors and m.geom_rgba[i][0] > .6 and m.geom_rgba[i][1] < .2:
                    m.geom_rgba[i] = [.72, .13, .19, 1]
                elif motors:
                    v = m.geom_rgba[i][:3].mean()
                    m.geom_rgba[i] = [.80, .82, .84, 1] if v > .3 else [.35, .37, .40, 1]
        self.d = mujoco.MjData(m)
        self.qa = np.array([m.jnt_qposadr[m.joint(j).id] for j in joints])
        self.kin = Kinematics(urdf, joints, tip)
        self.r = mujoco.Renderer(m, h, w)
        self.cam = mujoco.MjvCamera()
        self.view([.2, 0, .32], 1.55, 110, -12)

    @staticmethod
    def _red_motors(u):
        """The URDF with its motor meshes red, beside the original (the meshes' paths are relative)."""
        import xml.etree.ElementTree as ET

        t = ET.parse(u)
        for v in t.getroot().iter("visual"):
            g = v.find("geometry/mesh")
            if g is not None and "motor" in Path(g.get("filename")).stem.lower():
                for k in v.findall("material"):
                    v.remove(k)
                k = ET.SubElement(v, "material", name="motor_red")
                ET.SubElement(k, "color", rgba="0.72 0.13 0.19 1")
        for k in t.getroot().findall("material"):
            if k.get("name") == "motor_red":
                t.getroot().remove(k)
        f = u.with_name(f"_red_{u.stem}_{__import__('os').getpid()}.urdf")
        t.write(f)
        __import__("atexit").register(lambda: f.exists() and f.unlink())
        return f

    def view(self, at, dist, az, el):
        self.cam.lookat[:], self.cam.distance, self.cam.azimuth, self.cam.elevation = at, dist, az, el
        return self

    def draw(self, q, marks=()):
        self.d.qpos[self.qa] = q
        mujoco.mj_forward(self.m, self.d)
        self.r.update_scene(self.d, self.cam)
        sc = self.r.scene
        for k in marks:
            g = sc.geoms[sc.ngeom]
            rgba = np.array(k.get("rgba", [.69, .12, .18, 1]), np.float32)
            if k["kind"] == "sphere":
                mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([k["r"]] * 3, float), np.array(k["at"], float), np.eye(3).ravel(), rgba)
            else:
                mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_ARROW if k["kind"] == "arrow" else mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).ravel(), rgba)
                mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_ARROW if k["kind"] == "arrow" else mujoco.mjtGeom.mjGEOM_CAPSULE, k["r"], np.array(k["at"], float), np.array(k["to"], float))
            sc.ngeom += 1
        return self.r.render().copy()

    def joints_at(self, q):
        self.d.qpos[self.qa] = q
        mujoco.mj_forward(self.m, self.d)
        return [self.d.xanchor[j].copy() for j in range(self.m.njnt) if self.m.jnt_qposadr[j] in self.qa]


def fig_img(fig):
    b = io.BytesIO()
    fig.savefig(b, format="png", dpi=DPI, facecolor="white")
    plt.close(fig)
    return np.array(Image.open(b).convert("RGB"))


def new_plot(title, w=W, h=H):
    fig, ax = plt.subplots(figsize=(w / DPI, h / DPI))
    ax.set_title(title, fontsize=11.5, fontweight="bold", loc="left", x=-.08)
    return fig, ax


def save(path, frames, fps, hold=1.0):
    frames = [frames[-1]] + list(frames) + [frames[-1]] * int(hold * fps)      # the finished picture first: what a print or a still shows
    ims = [Image.fromarray(f) for f in frames]
    pal = Image.fromarray(np.concatenate([np.array(ims[i]) for i in np.linspace(0, len(ims) - 1, 5).astype(int)])).quantize(160, method=Image.Quantize.MEDIANCUT)
    ims = [i.quantize(palette=pal, dither=Image.Dither.NONE) for i in ims]
    ims[0].save(path, save_all=True, append_images=ims[1:], duration=int(1000 / fps), loop=0, optimize=True, disposal=1)
    print(path, len(ims), "frames", round(Path(path).stat().st_size / 1e6, 2), "MB", flush=True)


def design(name):
    c = load(ROOT / f"examples/{name}/{name}.yaml")
    act = actuator(c)
    return c, act, act["effort_limit"] / .85, act["rated_torque"], act["armature"]       # (peak: the catalogue's; the config drives at 85 % of it)


def forward(kin, q):
    """The pose turned about the base's vertical so that the tool points along +x (seen from the side)."""
    q = np.array(q, float)
    for s in (1, -1):
        for a in np.linspace(-2.8, 2.8, 561):
            t = q.copy()
            t[0] = a
            p = kin.tip_pose(t)[0]
            if p[0] > 0 and abs(p[1]) < .004 + .02 * p[0] * 0 + .003:
                return t
    return q


side = lambda a, b: np.concatenate([a, b], axis=1)  # noqa: E731
smooth = lambda x: x * x * (3 - 2 * x)  # noqa: E731


def torque(out):
    c, act, peak, rated, _ = design("rebot_reference")
    a = Arm(c.robot.urdf, list(c.robot.joints), c.robot.tip)
    ql = forward(a.kin, level_pose(a.kin))
    q0 = np.array([0, 1.0, 2.4, .6, 0, 0])
    F = []
    for i in range(60):
        q = q0 + (ql - q0) * smooth(i / 59)
        g = np.abs(a.kin.inverse_dynamics(q, np.zeros(6), np.zeros(6)))
        col = [GREEN if x <= r else ("#E69F00" if x <= p else RED) for x, r, p in zip(g, rated, peak)]
        P = a.joints_at(q)
        marks = [dict(kind="sphere", r=.055, at=P[j], rgba=[*matplotlib.colors.to_rgb(col[j]), .55]) for j in (1, 2, 3)]
        fig, ax = new_plot("Own weight at each joint (N m)")
        x = np.arange(6)
        ax.bar(x, peak, color="#F1F2F4", width=.7)
        ax.bar(x, g, color=col, width=.7)
        for k in x:
            ax.plot([k - .35, k + .35], [rated[k]] * 2, color=INK, lw=2)
            ax.text(k, peak[k] + .6, f"{peak[k]:.0f}", ha="center", fontsize=10, color="#5F6368")
        ax.set_xticks(x, [f"J{k + 1}" for k in x])
        ax.set_ylim(0, 40)
        ax.text(2.6, 33, "black line: rated (continuous)\ngrey bar: peak (seconds)", fontsize=9)
        fig.tight_layout()
        F.append(side(a.view([.3, 0, .3], 1.75, 90, -8).draw(q, marks), fig_img(fig)))
    save(out / "torque.gif", F, 15, 1.5)


def payload(out):
    R = {}
    for n in ("rebot_reference", "rebot_codesign"):
        c, act, peak, rated, jr = design(n)
        kin = Kinematics(c.robot.urdf, list(c.robot.joints), c.robot.tip)
        Q = even_poses(kin, 300, 1)
        p = np.array([da.dyn_payload(kin, q, jr, np.array([0, 0, 1.0]), 2.0, peak) for q in Q])
        r = np.array([np.hypot(*kin.tip_pose(q)[0][:2]) for q in Q])
        R[n] = (r, p, c, kin, peak, jr, Q)
    r, p, c, kin, peak, jr, Q = R["rebot_reference"]
    a = Arm(c.robot.urdf, list(c.robot.joints), c.robot.tip)
    ql = forward(kin, level_pose(kin))
    q0 = np.array([0, 1.0, 2.4, .6, 0, 0])
    F, trace = [], []
    for i in range(60):
        q = q0 + (ql - q0) * smooth(i / 59)
        t = kin.tip_pose(q)[0]
        m = da.dyn_payload(kin, q, jr, np.array([0, 0, 1.0]), 2.0, peak)
        trace.append((np.hypot(*t[:2]), m))
        fig, ax = new_plot("Payload over the reach")
        ax.scatter(r, p, s=9, color=GREY, alpha=.55, lw=0, label="300 poses")
        ax.plot(*np.array(trace).T, color=RED, lw=2.5)
        ax.plot(*trace[-1], "o", ms=11, color=RED, label="this pose")
        lim = np.percentile(p, 10)
        ax.axhline(lim, color=INK, ls="--", lw=1.5)
        ax.text(.02, lim + .25, f"carried in 90 % of poses: {lim:.1f} kg", fontsize=9.5)
        ax.set(xlabel="reach (m)", ylabel="load (kg)", xlim=(0, .82), ylim=(0, 16))
        ax.legend(frameon=False, loc="upper right", fontsize=9.5)
        fig.tight_layout()
        rad = .045 * (max(m, .05) / 3) ** (1 / 3)
        F.append(side(a.view([.3, 0, .3], 1.75, 90, -8).draw(q, [dict(kind="sphere", r=rad, at=t - [0, 0, rad + .02], rgba=[.1, .1, .1, 1])]), fig_img(fig)))
    save(out / "payload.gif", F, 15, 1.5)


def backdrive(out):
    """The drives off, the weight carried: the push at the tool grows until the friction of a joint gives."""
    from robotnode.drive_verify import mujoco_arm

    c, act, peak, rated, jr = design("rebot_reference")
    B = da.backdrive_torque(act["friction"], act["ratio"], act["efficiency"], .02)
    a = Arm(c.robot.urdf, list(c.robot.joints), c.robot.tip)
    q0 = np.array([0, 1.0, 1.6, .4, 0, 0.0])
    m, d, dof, qa = mujoco_arm(Path(c.robot.urdf), list(c.robot.joints), jr)
    m.dof_frictionloss[dof] = B
    m.dof_damping[dof] = .6
    m.opt.gravity[:] = 0
    m.opt.noslip_iterations = 50
    m.dof_solref[:] = [.004, 1]
    m.dof_solimp[:] = [.99, .999, .001, .5, 2]
    m.opt.timestep = .001
    d.qpos[qa] = q0
    mujoco.mj_forward(m, d)
    u = np.array([1.0, 0, 0])
    p0 = a.kin.tip_pose(q0)[0]
    need = float(np.min(B / np.maximum(np.abs(a.kin.jacobian(q0)[:3].T @ u), 1e-9)))
    T, X, N = [], [], 4200
    F = []
    for k in range(N):
        f = 1.6 * need * min(1, k / 3000)
        q = d.qpos[qa].copy()
        d.qfrc_applied[dof] = a.kin.jacobian(q)[:3].T @ (f * u)
        mujoco.mj_step(m, d)
        T.append(f)
        X.append(float((a.kin.tip_pose(q)[0] - p0) @ u) * 1e3)
        if X[-1] > 140:
            break
        if k % 66 == 0:
            t = a.kin.tip_pose(q)[0]
            fig, ax = new_plot("Push by hand, motors off")
            ax.plot(T, X, color=RED, lw=2.5)
            ax.plot(T[-1], X[-1], "o", ms=10, color=RED)
            ax.axvline(need, color=INK, ls="--", lw=1.5)
            ax.text(need * .97, 105, f"calculated:\nmoves at {need:.1f} N", ha="right", fontsize=9.5)
            ax.set(xlabel="push at the tool (N)", ylabel="tool has moved (mm)", xlim=(0, need * 1.65), ylim=(-4, 140))
            fig.tight_layout()
            L = .03 + .035 * f
            F.append(side(a.view([.12, 0, .45], 1.45, 90, -8).draw(q, [dict(kind="arrow", r=.013, at=t - u * (L + .01), to=t - u * .01)]), fig_img(fig)))
    save(out / "backdrive.gif", F, 15, 1.5)


def sense(out):
    """The drives on, holding still: a growing push at the tool, and the torque that reaches the motor of the joint that feels it first (none within its friction)."""
    from robotnode.drive_verify import mujoco_arm

    c, act, peak, rated, jr = design("rebot_reference")
    B = da.backdrive_torque(act["friction"], act["ratio"], act["efficiency"], .02)
    a = Arm(c.robot.urdf, list(c.robot.joints), c.robot.tip)
    q0 = np.array([0, 1.0, 1.6, .4, 0, 0.0])
    m, d, dof, qa = mujoco_arm(Path(c.robot.urdf), list(c.robot.joints), jr)
    m.dof_frictionloss[dof] = B
    m.dof_damping[dof] = .6
    m.opt.gravity[:] = 0
    m.opt.noslip_iterations = 50
    m.dof_solref[:] = [.004, 1]
    m.dof_solimp[:] = [.99, .999, .001, .5, 2]
    m.opt.timestep = .001
    d.qpos[qa] = q0
    mujoco.mj_forward(m, d)
    u = np.array([1.0, 0, 0])
    p0 = a.kin.tip_pose(q0)[0]
    need = float(np.min(B / np.maximum(np.abs(a.kin.jacobian(q0)[:3].T @ u), 1e-9)))
    first = int(np.argmin(B / np.maximum(np.abs(a.kin.jacobian(q0)[:3].T @ u), 1e-9)))
    KP, KD = np.array([300, 450, 300, 60, 60, 30.0]), np.array([15, 22, 15, 3, 3, 1.5])
    T, X, N = [], [], 4000
    F = []
    for k in range(N):
        f = 2.6 * need * min(1, k / 3600)
        q = d.qpos[qa].copy()
        tau = KP * (q0 - q) - KD * d.qvel[dof]                            # the motors hold the arm still: what they must give is what they feel
        d.qfrc_applied[dof] = a.kin.jacobian(q)[:3].T @ (f * u) + tau
        mujoco.mj_step(m, d)
        T.append(f)
        X.append(abs(float(tau[first])))
        if k % 66 == 0:
            t = a.kin.tip_pose(q)[0]
            top = 1.15 * abs(float((a.kin.jacobian(q0)[:3].T @ u)[first])) * 1.6 * need
            fig, ax = new_plot("What the motor feels, motors on")
            ax.plot(T, X, color=RED, lw=2.5)
            ax.plot(T[-1], X[-1], "o", ms=10, color=RED)
            ax.axvline(need, color=INK, ls="--", lw=1.5)
            ax.text(need * .95, .62 * top, f"friction hides it\nbelow {need:.1f} N", ha="right", fontsize=9.5)
            ax.set(xlabel="push at the tool (N)", ylabel="torque the motor feels (N m)", xlim=(0, need * 2.7), ylim=(-.03 * top, top))
            fig.tight_layout()
            L = .03 + .035 * f
            F.append(side(a.view([.12, 0, .45], 1.45, 90, -8).draw(q, [dict(kind="arrow", r=.013, at=t - u * (L + .01), to=t - u * .01)]), fig_img(fig)))
    save(out / "sense.gif", F, 15, 1.5)


def _stop_sim(urdf, joints, tip, jr, peak, speed, friction=0.0, joint=1, load=0.0, q0=None):
    from robotnode.drive_verify import mujoco_arm

    kin = Kinematics(urdf, joints, tip)
    q0 = forward(kin, level_pose(kin)) if q0 is None else np.asarray(q0, float)
    J = kin.jacobian(q0)[:3]
    m, d, dof, qa = mujoco_arm(Path(urdf), joints, jr)
    m.opt.timestep = 1e-4
    d.qpos[qa] = q0
    mujoco.mj_forward(m, d)
    s = np.sign(kin.inverse_dynamics(q0, np.zeros(len(joints)), np.zeros(len(joints)))[joint]) or 1.0
    d.qvel[dof[joint]] = -s * speed / np.linalg.norm(J[:, joint])
    Mi = np.diag(kin.mass_matrix(q0)) + jr + 1e-3           # the other joints held by servos as stiff as their inertia allows (300 rad/s)
    out = []
    while -s * d.qvel[dof[joint]] > 0 and d.time < 2:
        q, v = d.qpos[qa].copy(), d.qvel[dof].copy()
        out.append((d.time, q, float(np.linalg.norm(kin.jacobian(q)[:3] @ v))))
        tau = d.qfrc_bias[dof] + Mi * 300 ** 2 * (q0 - q) - 2 * Mi * 300 * v
        tau[joint] = s * (peak[joint] + friction)
        d.qfrc_applied[dof] = tau
        mujoco.mj_step(m, d)
    q = d.qpos[qa].copy()
    out.append((d.time, q, 0.0))
    path = sum(np.linalg.norm(kin.tip_pose(out[i + 1][1])[0] - kin.tip_pose(out[i][1])[0]) for i in range(0, len(out) - 1))
    return kin, out, path


def stop(out, speed=2.5):
    A = {}
    for n in ("rebot_reference", "rebot_codesign"):
        c, act, peak, rated, jr = design(n)
        kin, S, path = _stop_sim(c.robot.urdf, list(c.robot.joints), c.robot.tip, jr, peak, speed)
        A[n] = (Arm(c.robot.urdf, list(c.robot.joints), c.robot.tip, 560, 530), kin, S, path)
    tmax = max(A[n][2][-1][0] for n in A)
    F = []
    for i in range(66):
        t = i / 60 * tmax
        pics = []
        for n, lab in (("rebot_reference", "Current arm"), ("rebot_codesign", "Design A")):
            a, kin, S, path = A[n]
            k = min(np.searchsorted([s[0] for s in S], t), len(S) - 1)
            tr = [kin.tip_pose(S[j][1])[0] for j in range(0, k + 1, max(1, k // 14))]
            start = kin.tip_pose(S[0][1])[0]
            im = a.view([.4, 0, .1], 1.35, 90, -6).draw(S[k][1], [dict(kind="sphere", r=.009, at=p) for p in tr])
            pics.append((im, lab, path, k == len(S) - 1))
        fig = plt.figure(figsize=(9.6, 3.85))
        for j, (im, lab, path, done) in enumerate(pics):
            ax = fig.add_axes([.0 + j * .335, .0, .33, .9])
            ax.imshow(im)
            ax.axis("off")
            ax.set_title(lab + (f": stopped after {path * 1e3:.0f} mm" if done else ""), fontsize=11, fontweight="bold", color=INK if j == 0 else RED)
        ax = fig.add_axes([.755, .19, .235, .64])
        for n, col in (("rebot_reference", GREY), ("rebot_codesign", RED)):
            S = A[n][2]
            Tm, V = np.array([s[0] for s in S]) * 1e3, np.array([s[2] for s in S])
            ax.plot(Tm, V, color=col, lw=1, alpha=.35)
            ax.plot(Tm[Tm <= t * 1e3], V[Tm <= t * 1e3], color=col, lw=3)
        ax.set(xlabel="time (ms)", ylabel="tool speed (m/s)", xlim=(0, tmax * 1.03e3), ylim=(0, speed * 1.15))
        ax.set_title("Full brake, moving down", fontsize=11, fontweight="bold")
        F.append(fig_img(fig))
    print({n: (round(A[n][3] * 1e3), round(A[n][2][-1][0] * 1e3)) for n in A}, "mm, ms from", speed, "m/s; slow motion x", round(66 / 15 / tmax))
    save(out / "stop.gif", F, 15, 1.5)


def _bench_run(name, moves, seconds, compliance=None):
    """The real controller and runner (robotnode.benchmark's simulator): the joint angles at the publish rate while `moves(ctrl, kin, k)` sets targets."""
    from robotnode.benchmark import CONDITIONS, _sim

    r, node = _sim(load(ROOT / f"examples/{name}/{name}.yaml"), CONDITIONS)
    kin = node.ctrl.kin(node.ctrl.tip)
    rec = []
    r.watchers.append(lambda t, q, dq, tau: rec.append((t, np.array(q, float))))
    return r, node, kin, rec


def repeat(out):
    r, node, kin, rec = _bench_run("rebot_reference", None, 0)
    c = node.ctrl
    p0, R0 = kin.tip_pose(r.robot.true_state()[1])
    rng = np.random.default_rng(1)
    back, segs = [], []
    for _ in range(12):
        u = rng.normal(size=3)
        n0 = len(rec)
        c.set_target(p0 + .06 * u / np.linalg.norm(u), R0)
        r.run(duration=2.0, poll=node.poll)
        c.set_target(p0, R0)
        r.run(duration=2.5, poll=node.poll)
        back.append((kin.tip_pose(r.robot.true_state()[1])[0] - p0) * 1e3)
        segs.append((n0, len(rec)))
    a = Arm(r.cfg.robot.urdf, list(r.cfg.robot.joints), r.cfg.robot.tip).view([.12, 0, .5], 1.35, 120, -10)
    B = np.array(back)
    cen = B.mean(0)
    rp = np.linalg.norm(B - cen, axis=1)
    RP = rp.mean() + 3 * rp.std()
    F = []
    for k, (s, e) in enumerate(segs):
        for i in np.linspace(s, e - 1, 9).astype(int):
            q = rec[i][1]
            done = B[: k + (i == e - 1)]
            fig, ax = new_plot("Where the tool comes back (mm)")
            ax.add_patch(plt.Circle(cen[[1, 2]], RP, fill=False, color=RED, lw=1.5, ls="--"))
            ax.plot(0, 0, "+", ms=16, mew=2.5, color=INK)
            if len(done):
                ax.plot(done[:, 1], done[:, 2], "o", ms=9, color=RED, alpha=.8)
            L = max(np.abs(B).max(), RP + np.abs(cen).max()) * 1.25
            ax.set(xlim=(-L, L), ylim=(-L, L), xlabel="sideways", ylabel="up", aspect="equal")
            ax.text(-L * .95, L * .86, f"return {min(len(done), 12)} of 12\n+ target   dashed: RP {RP:.2f} mm", fontsize=9.5)
            fig.tight_layout()
            F.append(side(a.draw(q, [dict(kind="sphere", r=.012, at=p0, rgba=[.1, .1, .1, 1])]), fig_img(fig)))
    save(out / "repeat.gif", F, 15, 1.5)


def track(out):
    r, node, kin, rec = _bench_run("rebot_reference", None, 0)
    c = node.ctrl
    p0, R0 = kin.tip_pose(r.robot.true_state()[1])
    a = Arm(r.cfg.robot.urdf, list(r.cfg.robot.joints), r.cfg.robot.tip).view([.12, 0, .5], 1.35, 120, -10)
    pts = [p0 + np.array(x) for x in ([.0, .08, 0], [.0, .08, -.1], [.0, -.08, -.1], [.0, -.08, 0], [0, 0, 0])]
    legs = [p0] + pts
    seg = []
    for A, Bp in zip(legs[:-1], legs[1:]):
        n0 = len(rec)
        assert c.set_target(Bp, R0, path="line")
        r.run(duration=2.4, poll=node.poll)
        seg.append((n0, len(rec), A, Bp))
    P = np.array([kin.tip_pose(q)[0] for _, q in rec])
    err = np.full(len(P), np.nan)
    for n0, n1, A, Bp in seg:
        u = (Bp - A) / np.linalg.norm(Bp - A)
        w = P[n0:n1] - A
        err[n0:n1] = np.linalg.norm(w - np.outer(w @ u, u), axis=1) * 1e3
    t0 = rec[seg[0][0]][0]
    t = np.array([x[0] for x in rec]) - t0
    F = []
    lines = [dict(kind="line", r=.0035, at=x, to=y, rgba=[.1, .1, .1, 1]) for x, y in zip(legs[:-1], legs[1:])]
    for i in np.linspace(seg[0][0], len(rec) - 1, 84).astype(int):
        fig, ax = new_plot("Distance from the straight path (mm)")
        ax.plot(t[seg[0][0]:i], err[seg[0][0]:i], color=RED, lw=1)
        ax.set(xlabel="time (s)", xlim=(0, t[-1]), ylim=(0, np.nanmax(err) * 1.2))
        fig.tight_layout()
        tr = [dict(kind="sphere", r=.005, at=P[j]) for j in range(seg[0][0], i, 40)]
        F.append(side(a.draw(rec[i][1], lines + tr), fig_img(fig)))
    print("line stray max", np.nanmax(err))
    save(out / "track.gif", F, 15, 1.2)


def push(out):
    """The benchmark's push test (robotnode/push_test.py): 8 N on the tool for 2 s, the arm told to hold its place, then told to be soft (300 N/m)."""
    from robotnode import benchmark as bm
    from robotnode.push_test import push_test

    c = load(ROOT / "examples/rebot_reference/rebot_reference.yaml")
    recs = []

    def prep(run, kin, tip):
        bm.imperfect(run, kin, tip)
        recs.append([])
        run.watchers.append(lambda t, q, dq, tau, L=recs[-1]: L.append((t, np.array(q, float))))

    res = push_test(bm._conditioned(c, bm.CONDITIONS), force=8.0, direction=(1.0, 0, 0), modes=["position", "impedance"], prepare=prep)
    T = np.array(res["t"])
    f = np.array(res["force"])
    lab = {"position": "Hold position", "impedance": "Soft: 300 N/m"}
    arms = [Arm(c.robot.urdf, list(c.robot.joints), c.robot.tip, 560, 530).view([.14, 0, .48], 1.15, 90, -8) for _ in range(2)]
    F = []
    for i in np.linspace(0, len(T) - 1, 66).astype(int):
        fig = plt.figure(figsize=(9.6, 3.85))
        for j, mode in enumerate(("position", "impedance")):
            L = recs[j]
            t0 = L[-1][0] - T[-1]
            q = L[min(np.searchsorted([x[0] for x in L], t0 + T[i]), len(L) - 1)][1]
            p = arms[j].kin.tip_pose(q)[0]
            marks = [dict(kind="arrow", r=.013, at=p - [.02 + .02 * f[i], 0, 0], to=p - [.015, 0, 0])] if f[i] > .2 else []
            ax = fig.add_axes([.0 + j * .335, .0, .33, .9])
            ax.imshow(arms[j].draw(q, marks))
            ax.axis("off")
            ax.set_title(lab[mode], fontsize=11, fontweight="bold", color=INK if j == 0 else RED)
        ax = fig.add_axes([.755, .19, .235, .64])
        for mode, col in (("position", INK), ("impedance", RED)):
            y = np.array(res["modes"][mode]["along"])
            ax.plot(T[: i + 1], y[: i + 1], color=col, lw=2.5)
        ax.axhline(8 / 300 * 1e3, color=RED, ls="--", lw=1.2)
        ax.text(T[-1], 8 / 300 * 1e3 + .8, "force / stiffness", ha="right", fontsize=10.5, color=RED)
        ax.set(xlabel="time (s)", ylabel="tool moves (mm)", xlim=(0, T[-1]), ylim=(-6, 40))
        ax.set_title("8 N push, then release", fontsize=11, fontweight="bold")
        F.append(fig_img(fig))
    save(out / "push.gif", F, 15, 1.2)


def ur5e(out):
    """The UR5e's base joint braking from full speed, 5 kg at the flange, stretched out: datasheet torque only, and with the friction and motor inertia published
    for the UR5e (Clochiatti et al. 2024), against the maker's published time."""
    J = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
    U = ROOT / "examples/robots/ur5e/ur5e.urdf"
    kin = Kinematics(U, J, "tool0")
    q = np.zeros(6)
    Jv, w0, pub, peak = kin.jacobian(q)[:3], np.pi, .164, 150.0
    M = kin.mass_matrix(q)[0, 0] + 5 * float(Jv[:, 0] @ Jv[:, 0])
    a = Arm(U, J, "tool0", 560, 530, motors=False).view([0, 0, .15], 2.5, 90, -62)
    C = {}
    for n, I, fc, fv in (("Datasheet torque only", M + 1.87e-4 * 101 ** 2, 0, 0), ("With published friction", M + (6.6119 + 10.7) * 1e-5 * 101 ** 2, .071 * 101, .475e-3 * 101 ** 2)):
        t, w, ang, L, dt = 0.0, w0, 0.0, [(0.0, w0, 0.0)], 1e-4
        while w > 0:
            w -= dt * (peak + fc + fv * w) / I
            ang += max(w, 0) * dt
            t += dt
            L.append((t, max(w, 0), ang))
        C[n] = np.array(L)
    col = dict(zip(C, (GREY, RED)))
    tmax = max(c[-1, 0] for c in C.values())
    F = []
    for i in range(60):
        t = i / 54 * tmax
        fig = plt.figure(figsize=(9.6, 3.85))
        for j, (n, c) in enumerate(C.items()):
            ang = lambda x: -.6 + float(np.interp(x, c[:, 0], c[:, 2]))  # noqa: B023, E731
            te = c[-1, 0]
            pose = lambda x: np.array([ang(x), 0, 0, 0, 0, 0])  # noqa: B023, E731
            tr = [dict(kind="sphere", r=.016, at=kin.tip_pose(pose(k))[0] + [0, 0, .25]) for k in np.linspace(0, min(t, te), 14)]
            ax = fig.add_axes([.0 + j * .335, .0, .33, .9])
            qq = pose(min(t, te))
            ax.imshow(a.draw(qq, tr + [dict(kind="sphere", r=.06, at=kin.tip_pose(qq)[0], rgba=[.1, .1, .1, 1])]))
            ax.axis("off")
            ax.set_title(n + (f": {te * 1e3:.0f} ms" if t >= te else ""), fontsize=10.5, fontweight="bold", color=INK if j == 0 else RED)
        ax = fig.add_axes([.755, .19, .235, .64])
        for n, c in C.items():
            k = c[:, 0] <= t
            ax.plot(c[k, 0] * 1e3, np.degrees(c[k, 1]), color=col[n], lw=3)
        ax.axvline(pub * 1e3, color=INK, ls="--", lw=1.5)
        ax.text(pub * 1e3 - 4, 160, "maker:\n164 ms", ha="right", fontsize=9)
        ax.set(xlabel="time (ms)", ylabel="joint speed (deg/s)", xlim=(0, tmax * 1.05e3), ylim=(0, 195))
        ax.set_title("UR5e base joint, 5 kg", fontsize=11, fontweight="bold")
        F.append(fig_img(fig))
    print({n: c[-1, 0] for n, c in C.items()})
    save(out / "ur5e.gif", F, 15, 1.5)


def _codesign_urdf(d, name, tmp):
    import subprocess

    f = tmp / f"{name}.json"
    f.write_text(json.dumps(d))
    subprocess.run([sys.executable, str(ROOT / "tools/export_design.py"), "file", str(f), f"_anim_{name}"], check=True, stdout=subprocess.DEVNULL)
    return ROOT / f"examples/_anim_{name}/model/_anim_{name}.urdf"


JN = [f"joint{i}" for i in range(1, 7)]
QV = [0, 1.15, 1.75, .35, 0, 0]


def variables(out):
    """The four kinds of design variable, drawn on the arm: exaggerated for the eye."""
    import shutil
    import tempfile

    sys.path.insert(0, str(ROOT / "tools"))
    import design_optimize as do

    tmp = Path(tempfile.mkdtemp())
    V = {"base": {}, "place": dict(elbow_at="shoulder"), "length": dict(lu=1.35, lf=1.3), "short": dict(lu=.75, lf=.75)}
    for n, ch in V.items():
        a = Arm(_codesign_urdf({**do.BUILT, **ch}, n, tmp), JN, "gripper_end", 800, 800).view([.12, 0, .42], 1.55, 90, -8)
        imageio.imwrite(out / f"var_{n}.png", a.draw(QV))
        shutil.rmtree(ROOT / f"examples/_anim_{n}")


def optimizer(out):
    """The search: every simulated design as a point, generation by generation, and the best balanced arm so far."""
    import shutil
    import tempfile

    R = json.loads((ROOT / "docs/design-validation/optimize.json").read_text())
    D, b = R["designs"], R["base"]
    G = max(d["g"] for d in D) + 1
    ok = [d for d in D if d["ok"]]
    B = [d for d in ok if d["payload_kg"] >= b["payload_kg"] and d["reach_level_m"] >= b["reach_level_m"] - 5e-4 and d["stop_mm"] <= b["stop_mm"]]

    def best(g):          # at least today's arm on all three goals; the largest summed gain (as tools/design_optimize.py picks "balanced")
        return min((d for d in B if d["g"] <= g), key=lambda d: d["stop_mm"] / b["stop_mm"] - d["payload_kg"] / b["payload_kg"] - d["reach_level_m"] / b["reach_level_m"], default=None)

    tmp = Path(tempfile.mkdtemp())
    pics, F = {}, []
    built = R["base_design"]
    for g in range(G):
        d = best(g)
        dd = d["d"] if d else built
        key = json.dumps(dd, sort_keys=True)
        if key not in pics:
            n = f"o{len(pics)}"
            pics[key] = Arm(_codesign_urdf(dd, n, tmp), JN, "gripper_end").view([.12, 0, .42], 1.5, 90, -8).draw(QV)
            shutil.rmtree(ROOT / f"examples/_anim_{n}")
        im = pics[key]
        fig, ax = new_plot(f"{96 * (g + 1)} designs simulated")
        old = [x for x in ok if x["g"] < g]
        new = [x for x in ok if x["g"] == g]
        ax.scatter([x["stop_mm"] for x in old], [x["payload_kg"] for x in old], s=9, color=GREY, alpha=.5, lw=0)
        ax.scatter([x["stop_mm"] for x in new], [x["payload_kg"] for x in new], s=16, color="#E69F00", lw=0, label="this round")
        ax.plot(b["stop_mm"], b["payload_kg"], "s", ms=10, color=INK, label="current arm")
        if d:
            ax.plot(d["stop_mm"], d["payload_kg"], "*", ms=17, color=RED, label="at least as good in all goals")
        ax.set(xlabel="stopping path (mm), less is better", ylabel="payload (kg)", xlim=(5, 60), ylim=(0, 4.5))
        ax.legend(frameon=False, fontsize=9, loc="lower right")
        fig.tight_layout()
        F += [side(im, fig_img(fig))] * 2
    print("different best arms:", len(pics), best(G - 1))
    save(out / "optimizer.gif", F, 12, 2.5)


def lineup(out):
    """The published arms of the validation, each drawn alone."""
    L = ROOT / "examples/robots"
    from robotnode.config import load as ld

    p6, dm = ld(ROOT / "examples/parol6_stepper/parol6_stepper.yaml"), ld(ROOT / "examples/rebot_b601_dm/rebot_b601_dm.yaml")
    A = {"parol6": (p6.robot.urdf, list(p6.robot.joints), p6.robot.tip, p6.robot.initial, 1.0), "rebot_dm": (dm.robot.urdf, list(dm.robot.joints), dm.robot.tip, dm.robot.initial, 1.45),
         "fr3": (L / "franka_fr3/fr3.urdf", [f"fr3_joint{i}" for i in range(1, 8)], "fr3_link8", [0, -.5, 0, -2.0, 0, 1.6, .78], 1.9),
         "ur5e": (L / "ur5e/ur5e.urdf", ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"], "tool0", [0, -1.9, 1.9, -1.57, -1.57, 0], 2.1),
         "openarm": (L / "openarm_v2/openarm_v2_left.urdf", [f"joint{i}" for i in range(1, 8)], "ee_base_link", [-.5, -.15, 0, 1.1, 0, 0, 0], 1.6)}
    for n, (u, j, t, q, dist) in A.items():
        a = Arm(u, j, t, 700, 700, motors=False)
        a.d.qpos[a.qa] = q
        mujoco.mj_forward(a.m, a.d)
        P = np.array([a.d.geom_xpos[i] for i in range(a.m.ngeom) if a.m.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH])
        c = (P.min(0) + P.max(0)) / 2
        if n == "openarm":
            a.m.geom_rgba[[i for i in range(a.m.ngeom) if a.m.geom_type[i] == mujoco.mjtGeom.mjGEOM_BOX], 3] = 0
        imageio.imwrite(out / f"arm_{n}.png", a.view(c, dist, 125, -12).draw(q))


if __name__ == "__main__":
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    for n in sys.argv[2:] or ["torque", "payload", "backdrive", "sense", "stop", "repeat", "track", "push", "ur5e", "variables", "optimizer", "lineup"]:
        globals()[n](out)
