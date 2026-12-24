"""The control of robotnode/codesign_gpu.py's tests, one step of one arm each, as Warp kernels (a module of its own: it needs warp to be imported).
mode: codesign_gpu.LIFT, HOLD, STOP, PUSH, HIT."""
import warp as wp

vec = wp.vec3


@wp.func
def pull(ax: vec, an: vec, slide: int, at: vec, f: vec) -> float:   # the torque (a slide's force) a force at a point puts on a joint
    return wp.dot(ax, f) if slide == 1 else wp.dot(ax, wp.cross(at - an, f))


@wp.kernel
def plan(k: wp.array(dtype=int), pid: wp.array(dtype=int), A: wp.array3d(dtype=float), acc: wp.array2d(dtype=float)):
    w, i = wp.tid()
    acc[w, i] = A[pid[w], k[0], i]


@wp.kernel
def drive(mode: int, dt: float, k: wp.array(dtype=int), tool: int, dof_of: wp.array(dtype=int), jnt: wp.array(dtype=int), slide: wp.array(dtype=int),
          carries: wp.array2d(dtype=int), on_tool: wp.array(dtype=int), hang: float, limit: float,
          pid: wp.array(dtype=int), Q: wp.array3d(dtype=float), V: wp.array3d(dtype=float), T: wp.array2d(dtype=vec), ma: wp.array2d(dtype=float),
          kp: wp.array2d(dtype=float), kd: wp.array2d(dtype=float), q0: wp.array2d(dtype=float), f: wp.array(dtype=vec), p0: wp.array(dtype=vec),
          xpos: wp.array2d(dtype=vec), xipos: wp.array2d(dtype=vec), xaxis: wp.array2d(dtype=vec), xanchor: wp.array2d(dtype=vec), mass: wp.array2d(dtype=float),
          bias: wp.array2d(dtype=float), passive: wp.array2d(dtype=float), qvel: wp.array2d(dtype=float),
          ctrl: wp.array2d(dtype=float), applied: wp.array2d(dtype=float), far: wp.array(dtype=float), since: wp.array(dtype=float), done: wp.array(dtype=int)):
    w = wp.tid()
    n, s = k[0], pid[w]
    tip = xpos[w, tool]
    F = vec(0.0, 0.0, 0.0)
    if mode == 1:
        F = f[w] * wp.min(1.0, float(n) * dt / 0.1)
    elif mode == 3:
        F = f[w]
    elif mode == 4:
        F = -f[w] * (75000.0 * wp.max(0.0, wp.dot(tip - p0[w], f[w])))
    for a in range(dof_of.shape[0]):
        i, h = dof_of[a], jnt[a]
        e = float(0.0)
        if on_tool[a] == 1:
            e = pull(xaxis[w, h], xanchor[w, h], slide[a], tip, F)
        free = bias[w, i] - passive[w, i]
        if mode == 0:
            ctrl[w, a] = ma[w, i] + free + kp[w, a] * Q[s, n, a] + kd[w, a] * V[s, n, a]
        elif mode == 1:
            ctrl[w, a] = free - e + kp[w, a] * q0[w, a]
            applied[w, i] = e
        elif mode == 2:
            g = float(0.0)
            for b in range(mass.shape[1]):
                if carries[a, b] == 1:
                    g += pull(xaxis[w, h], xanchor[w, h], slide[a], xipos[w, b], vec(0.0, 0.0, mass[w, b] * hang))
            ctrl[w, a] = kp[w, a] * q0[w, a] + g - passive[w, i]
        elif mode == 3:
            applied[w, i] = e
            if n > 20 and wp.abs(qvel[w, i]) > 5.0e-4:
                done[w] = 1
        else:
            applied[w, i] = free + e
    if done[w] != 0:
        return
    if mode == 0 and wp.length(tip - T[s, n]) > limit or mode == 1 and wp.length(tip - p0[w]) > limit:
        done[w] = 1
    elif mode == 2 and n > 0:
        way = wp.length(tip - p0[w])
        since[w] = wp.where(way > far[w] + 1.0e-6, 0.0, since[w] + dt)
        far[w] = wp.max(far[w], way)
        if far[w] >= f[w][0]:
            done[w] = 1
        elif since[w] > 0.06:
            done[w] = 2
    elif mode == 4:
        now = wp.length(F)
        if now < far[w] * 0.98:
            done[w] = 2
        far[w] = wp.max(far[w], now)


@wp.kernel
def count(k: wp.array(dtype=int)):
    k[0] = k[0] + 1
