# 2-Link Robotic Manipulator: Dynamics Modelling & PID Joint Control

Dynamic modelling and joint-space control of a planar **2-DOF robotic arm** in **MATLAB** and **Simulink**.
We derive the nonlinear equations of motion with Euler–Lagrange mechanics, put them in state-space form, and compare
**PI, PD and PID** controllers for driving both joints from an initial pose to a target pose.

![Controller comparison](assets/controller_comparison.png)

<p align="center"><i>Same arm, same start pose, three controllers. Only PID reaches the target, settling in about 2.4 s.</i></p>

---

## Highlights

- Derived the full **nonlinear manipulator dynamics** `M(q)q̈ + C(q,q̇)q̇ + G(q) = τ` (inertia, Coriolis/centrifugal and gravity terms) using the Lagrangian method.
- Built a **6-state model** `[∫e₁, ∫e₂, q₁, q₂, q̇₁, q̇₂]`, with the integral of the error kept as a state so the I-term can be integrated, and solved it with `ode45` (variable-step Runge–Kutta).
- Implemented **PI, PD and PID** control laws of the form `τ = M(q)·(Kp·e + Ki·∫e − Kd·q̇)`. The same plant runs in MATLAB and as a **Simulink block diagram**, and the two are cross-checked.
- Ran **9 gain sets** (3 per controller) to study overshoot, oscillation and steady-state error. Tuned PID **settles in about 2.4 s with zero steady-state error**.
- Added a **Python (SciPy) port** that reproduces the MATLAB results and computes the metrics below, so the results can be checked without MATLAB.

## System Model

Two massless links with point masses at the elbow and at the end-effector, moving in a vertical plane:

| Parameter | Value |
|---|---|
| Link lengths `l₁, l₂` | 0.2 m, 0.1 m |
| Masses `m₁, m₂` | 10 kg, 5 kg |
| Gravity `g` | 9.81 m/s² |
| Initial pose `q(0)` | (0.1, 0.1) rad, at rest |
| Target pose `q_f` | (0, 0) rad |

**Equations of motion**

```
M(q) q̈ + C(q, q̇) q̇ + G(q) = τ

M11 = (m1 + m2) l1² + m2 l2² + 2 m2 l1 l2 cos(q2)
M12 = M21 = m2 l2² + m2 l1 l2 cos(q2)
M22 = m2 l2²

G1  = (m1 + m2) g l1 cos(q1) + m2 g l2 cos(q1 + q2)
G2  = m2 g l2 cos(q1 + q2)
```

**State-space form** used for simulation:

```
q̈ = M⁻¹(q) [ τ − C(q, q̇) q̇ − G(q) ]
```

## Control Design

With `e = q_f − q`, the controller forms a desired acceleration and maps it through the inertia matrix:

| Controller | Control law |
|---|---|
| PI  | `τ = M(q) [ Kp·e + Ki·∫e ]` |
| PD  | `τ = M(q) [ Kp·e − Kd·q̇ ]` |
| PID | `τ = M(q) [ Kp·e + Ki·∫e − Kd·q̇ ]` |

The derivative term acts on **velocity rather than on the error derivative**. Because the setpoint is constant the two are equal, and acting on velocity avoids a derivative kick at t = 0.

## Results

All 9 gain sets, simulated for 30 s. Numbers come from [`python/simulate.py`](python/simulate.py) and match the MATLAB/Simulink plots.

| Controller | Kp | Ki | Kd | Final q₁ (rad) | Final q₂ (rad) | Peak \|q\| (rad) | Settling time (±0.02 rad) |
|---|---:|---:|---:|---:|---:|---:|---|
| PI  | 150  | 0.8 | –   | oscillating | oscillating | 0.675 | never |
| PI  | 500  | 1   | –   | oscillating | oscillating | 0.298 | never |
| PI  | 1000 | 0.5 | –   | oscillating | oscillating | 0.197 | never |
| PD  | 100  | –   | 20  | −0.423 | +0.268 | 0.423 | never (offset) |
| PD  | 250  | –   | 100 | −0.190 | +0.171 | 0.190 | never (offset) |
| PD  | 250  | –   | 250 | −0.190 | +0.171 | 0.190 | never (offset) |
| PID | 40   | 40  | 40  | 0.000 | 0.000 | 0.558 | 8.99 s |
| PID | 90   | 90  | 90  | 0.000 | 0.000 | 0.287 | 6.44 s |
| **PID** | **100** | **150** | **20** | **0.000** | **0.000** | **0.367** | **2.44 s** |

### What the results show

- **PI keeps oscillating.** Without damping, the proportional term and the integrator's memory of past error keep overshooting the target. A higher `Kp` shrinks the swing but never removes it.
- **PD is well damped but settles in the wrong place.** The control law has no gravity compensation, so at equilibrium the arm stops where `Kp·e = M⁻¹G`, which leaves a fixed offset. Raising `Kp` from 100 to 250 cuts the offset by about 55%. Raising `Kd` affects only the transient, not where the arm stops.
- **PID combines both.** The integral term builds up exactly the torque needed to hold the arm against gravity, the derivative term damps the transient, and both joints reach (0, 0). The low-`Kd`, high-`Ki` set (100/150/20) is the fastest, settling **3.7× faster** than the 40/40/40 set.

<details>
<summary><b>Every MATLAB and Simulink plot</b></summary>

| | MATLAB | Simulink |
|---|---|---|
| PI 150 / 0.8 | ![](Plots/MATLAB/pi_150_0.8.jpg) | ![](Plots/Simulink/pi_100_0.8.png) |
| PI 500 / 1 | ![](Plots/MATLAB/pi_500_1.jpg) | ![](Plots/Simulink/pi_500_1.png) |
| PI 1000 / 0.5 | ![](Plots/MATLAB/pi_1000_0.5.jpg) | ![](Plots/Simulink/pi_1000_0.5.png) |
| PD 100 / 20 | ![](Plots/MATLAB/pd_100_20.jpg) | ![](Plots/Simulink/pd_100_20.png) |
| PD 250 / 100 | ![](Plots/MATLAB/pd_250_100.jpg) | ![](Plots/Simulink/pd_250_100.png) |
| PD 250 / 250 | ![](Plots/MATLAB/pd_250_250.jpg) | ![](Plots/Simulink/pd_250_250.png) |
| PID 40 / 40 / 40 | ![](Plots/MATLAB/pid_40_40_40.jpg) | ![](Plots/Simulink/pid_40_40_40.png) |
| PID 90 / 90 / 90 | ![](Plots/MATLAB/pid_90_90_90.jpg) | ![](Plots/Simulink/pid_90_90_90.png) |
| PID 100 / 150 / 20 | ![](Plots/MATLAB/pid_100_150_20.jpg) | ![](Plots/Simulink/pid_100_150_20.png) |

</details>

## Repository Structure

```
.
├── Codes/
│   ├── pi_code.m              # PI controller simulation (ode45)
│   ├── pd_code.m              # PD controller simulation
│   └── pid_code.m             # PID controller simulation
├── Simulink/
│   └── Project_Simulink.slx   # Block-diagram model of the arm + controller (R2024a)
├── python/
│   └── simulate.py            # SciPy port: runs every gain set, prints metrics, draws the comparison figure
├── Plots/
│   ├── MATLAB/                # ode45 outputs, named <controller>_<gains>
│   └── Simulink/              # Simulink scope outputs
├── assets/                    # README figures
└── Smooth_Operators_Report.pdf  # Full report: derivations, block diagrams, analysis
```

## How to Run

**MATLAB** (R2018b or later):
```matlab
cd Codes
pid_code      % or pi_code / pd_code; edit Kp, Ki, Kd at the top of the script
```

**Simulink** (R2024a): open `Simulink/Project_Simulink.slx` and press **Run**.

**Python** (no MATLAB needed):
```bash
pip install numpy scipy matplotlib
python python/simulate.py
```

## Possible Extensions

- **Gravity compensation / computed-torque control.** Adding `G(q)` to `τ` would remove the PD offset without needing an integrator.
- **Trajectory tracking** (cubic or quintic profiles) instead of point-to-point regulation.
- **Actuator torque limits and integrator anti-windup.**
- Robustness to **model mismatch**, such as an unknown payload mass.

## Team

Systems Thinking course project at IIIT Hyderabad (Sept 2024). Team *Smooth Operators*:
Deepak Pandey, Snehil Sanjog, Gautam Gandhi, Sai Rithvik, **Roshan Kondabattini**, Manas Inamdar, Vedant Tejas, Aryan Agrawal.
