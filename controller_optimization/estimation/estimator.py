import numpy as np
from scipy.signal import cont2discrete
from numba import njit

DT = 0.0005


@njit(cache=True)
def dz(x, d):
    return np.sign(x) * max(abs(x) - d, 0.0)


def q_matrices(J, fq, zeta, order, dt=DT):

    g = 2.0 * np.pi * fq

    if order == 1:
        A = np.array([[-g]])
        B = np.array([[-J*g*g, g]])
        C = np.array([[1.0]])
        D = np.array([[J*g, 0.0]])

    elif order == 2:
        A = np.array([
            [-2*zeta*g, g],
            [-g, 0.0]
        ])

        B = np.array([
            [J*g*g, 0.0],
            [0.0, g]
        ])

        C = np.array([[1.0, 0.0]])
        D = np.zeros((1, 2))

    else:
        raise ValueError("Q order must be 1 or 2")

    Ad, Bd, _, Dd, _ = cont2discrete(
        (A, B, C, D),
        dt,
        method="zoh"
    )

    # Pad to two states for the same JIT kernel.
    aa = np.zeros((2, 2))
    bb = np.zeros((2, 2))

    aa[:order, :order] = Ad
    bb[:order, :] = Bd

    return aa, bb, float(Dd[0, 0]), g


@njit(cache=True)
def estimate_kernel(
    q, dq, tau_fb, dt,
    J, tc, ts, vs, s0, s1, s2,
    delta_q, delta_v, delta_vhat, delta_tau,
    f_mix, w0, f_v,
    zeta, order, A, B, direct, g
):

    n = len(q)

    out = np.empty(n, dtype=np.float64)

    q0 = q[0]
    qd = 0.0
    vq = 0.0

    v_lp = dz(dq[0], delta_v)
    vf = w0 * v_lp

    rho = np.exp(-2*np.pi*f_mix*dt)

    k_mix = -np.expm1(
        -2*np.pi*f_mix*dt
    )

    k_v = -np.expm1(
        -2*np.pi*f_v*dt
    )

    z = 0.0

    x1 = 0.0
    x2 = 0.0

    for k in range(n):

        # 1. Position dead zone
        step = dz(
            (q[k] - q0) - qd,
            delta_q
        )

        qd += step

        # 2. Velocity input dead zone
        vm = dz(dq[k], delta_v)

        # 3. Complementary velocity fusion
        vq = rho*vq + k_mix*step/dt

        v_lp += k_mix*(vm - v_lp)

        v_mix = w0*vm + (1.0-w0)*(
            vm - v_lp + vq
        )

        # 4. Common velocity LPF
        vf += k_v*(v_mix - vf)

        # 5. Fused velocity dead zone
        v = dz(vf, delta_vhat)

        # 6. LuGre friction
        h = tc + (ts-tc)*np.exp(
            -(v/vs)**2
        )

        lam = s0*abs(v)/h

        zdot = v - lam*z

        friction = (
            s0*z
            + s1*zdot
            + s2*v
        )

        # 7. RFOB torque input
        r = friction - tau_fb[k]

        # Steady-state initialization of Q.
        if k == 0:

            if order == 1:
                x1 = r - J*g*v

            else:
                x1 = r
                x2 = 2*zeta*r - J*g*v

        # 8. RFOB output
        tau_hat = x1 + direct*v

        # 9. Output dead zone
        out[k] = dz(
            tau_hat,
            delta_tau
        )

        # 10. Update Q states for next sample.
        nx1 = (
            A[0, 0]*x1
            + A[0, 1]*x2
            + B[0, 0]*v
            + B[0, 1]*r
        )

        nx2 = (
            A[1, 0]*x1
            + A[1, 1]*x2
            + B[1, 0]*v
            + B[1, 1]*r
        )

        x1, x2 = nx1, nx2

        # 11. Exact LuGre state advance
        if lam == 0.0:
            z += v*dt

        else:
            z += (
                -np.expm1(-lam*dt)/lam
            ) * zdot

    return out


def estimate(
    q, dq, tau_fb, p,
    order=2, dt=DT
):

    from .parameters import validate
    validate(p, order)
    if not np.isfinite(dt) or dt != DT:
        raise ValueError('Estimator requires the specified 2 kHz period')

    q, dq, tau_fb = (
        np.ascontiguousarray(
            a, dtype=np.float64
        )
        for a in (q, dq, tau_fb)
    )

    if any(a.ndim != 1 or len(a) == 0 or not np.isfinite(a).all()
           for a in (q, dq, tau_fb)):
        raise ValueError('Inputs must be nonempty finite 1D vectors')
    if len(q) != len(dq) or len(q) != len(tau_fb):
        raise ValueError('Input lengths must match')

    zeta = p.get("zeta", 1.0)

    A, B, direct, g = q_matrices(
        p["J"],
        p["f_q"],
        zeta,
        order,
        dt
    )

    return estimate_kernel(
        q, dq, tau_fb, dt,
        p["J"],
        p["tc"],
        p["tc"] + p["delta_ts"],
        p["vs"],
        p["sigma0"],
        p["sigma1"],
        p["sigma2"],
        p["delta_q"],
        p["delta_v"],
        p["delta_vhat"],
        p["delta_tau"],
        p["f_mix"],
        p["w0"],
        p["f_v"],
        zeta,
        order,
        A, B, direct, g
    )

