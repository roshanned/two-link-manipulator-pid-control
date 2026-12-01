"""
Python port of the MATLAB 2-link manipulator simulation (Codes/*.m).

Re-runs every gain set from the report, prints a metrics table and
regenerates assets/controller_comparison.png.

    pip install numpy scipy matplotlib
    python python/simulate.py
"""
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp

# Plant parameters (same as the MATLAB scripts)
L1, L2 = 0.2, 0.1      # link lengths [m]
M1, M2 = 10.0, 5.0     # point masses [kg]
G0 = 9.81              # gravity [m/s^2]

Q0 = np.array([0.1, 0.1])      # initial joint angles [rad]
Q_FINAL = np.array([0.0, 0.0])  # target joint angles [rad]
T_END = 30.0


def dynamics(q, dq):
    """Return M(q), C(q, dq), G(q) for the 2-link planar arm."""
    c2, s2 = np.cos(q[1]), np.sin(q[1])
    m11 = (M1 + M2) * L1**2 + M2 * L2 * (L2 + 2 * L1 * c2)
    m12 = M2 * L2 * (L2 + L1 * c2)
    m22 = M2 * L2**2
    M = np.array([[m11, m12], [m12, m22]])

    # Same C as Codes/*.m. Note: the textbook form is
    # [[-h*dq2, -h*(dq1+dq2)], [h*dq1, 0]]; the MATLAB code puts the
    # velocity terms on the diagonal instead (kept here for 1:1 parity).
    h = M2 * L1 * L2 * s2
    C = np.array([[-h * dq[0], -h * (dq[0] + dq[1])],
                  [0.0, h * dq[1]]])

    G = np.array([
        M1 * L1 * G0 * np.cos(q[0]) + M2 * G0 * (L2 * np.cos(q[0] + q[1]) + L1 * np.cos(q[0])),
        M2 * L2 * G0 * np.cos(q[0] + q[1]),
    ])
    return M, C, G


def closed_loop(_t, x, kp, ki, kd):
    """
    State x = [∫e1, ∫e2, q1, q2, dq1, dq2].
    Control law (as in the report):  tau = M(q) [Kp e + Ki ∫e - Kd dq]
    =>  ddq = M^-1 (-C dq - G) + (Kp e + Ki ∫e - Kd dq)
    """
    ie, q, dq = x[0:2], x[2:4], x[4:6]
    e = Q_FINAL - q
    M, C, G = dynamics(q, dq)
    u = kp * e + ki * ie - kd * dq
    ddq = np.linalg.solve(M, -C @ dq - G) + u
    return np.concatenate([e, dq, ddq])


def simulate(kp, ki, kd, t_end=T_END):
    x0 = np.concatenate([[0.0, 0.0], Q0, [0.0, 0.0]])
    return solve_ivp(closed_loop, (0, t_end), x0, args=(kp, ki, kd),
                     rtol=1e-6, atol=1e-9, max_step=0.01)


def metrics(sol, band=0.02):
    q = sol.y[2:4]
    err = np.max(np.abs(q - Q_FINAL[:, None]), axis=0)
    outside = np.where(err > band)[0]
    settle = sol.t[outside[-1]] if len(outside) else 0.0
    return q[:, -1], err.max(), settle


CASES = [
    ("PI", 150, 0.8, 0), ("PI", 500, 1, 0), ("PI", 1000, 0.5, 0),
    ("PD", 100, 0, 20), ("PD", 250, 0, 100), ("PD", 250, 0, 250),
    ("PID", 40, 40, 40), ("PID", 90, 90, 90), ("PID", 100, 150, 20),
]


def main():
    print(f"{'Ctrl':<4} {'Kp':>5} {'Ki':>5} {'Kd':>5} | {'q1(30s)':>8} {'q2(30s)':>8} | {'peak|q|':>7} | settle(+-0.02 rad)")
    for name, kp, ki, kd in CASES:
        (q1, q2), peak, ts = metrics(simulate(kp, ki, kd))
        st = "never" if ts > T_END - 1 else f"{ts:.2f} s"
        print(f"{name:<4} {kp:>5} {ki:>5} {kd:>5} | {q1:>+8.3f} {q2:>+8.3f} | {peak:>7.3f} | {st}")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    best = [("PI  (Kp=150, Ki=0.8)", 150, 0.8, 0),
            ("PD  (Kp=100, Kd=20)", 100, 0, 20),
            ("PID (Kp=100, Ki=150, Kd=20)", 100, 150, 20)]
    fig, axes = plt.subplots(1, 3, figsize=(15, 4), sharey=True)
    for ax, (title, kp, ki, kd) in zip(axes, best):
        sol = simulate(kp, ki, kd, t_end=10)
        ax.plot(sol.t, sol.y[2], color="#d62728", label="q1 (shoulder)")
        ax.plot(sol.t, sol.y[3], color="#1f77b4", label="q2 (elbow)")
        ax.axhline(0, color="k", lw=0.8, ls="--")
        ax.set_title(title); ax.set_xlabel("Time (s)"); ax.grid(alpha=0.3)
    axes[0].set_ylabel("Joint angle (rad)"); axes[0].legend(loc="lower right")
    fig.suptitle("2-Link Manipulator: regulation from q=(0.1, 0.1) rad to (0, 0)", fontweight="bold")
    fig.tight_layout()
    out = Path(__file__).resolve().parent.parent / "assets" / "controller_comparison.png"
    fig.savefig(out, dpi=130)
    print(f"\nSaved {out}")


if __name__ == "__main__":
    main()
