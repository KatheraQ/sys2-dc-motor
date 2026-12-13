# sys2-dc-motor

Digital control of a DC motor, built step by step from the lecture
*Systemtheorie und Regelungstechnik 2* (RWTH Aachen, WS 2026/27).

The same plant is studied twice:

- **Project A (lectures V1–V5):** speed control seen through transfer functions.
  Sampling, z-transform, stability, digital PID, Takahashi tuning, deadbeat control,
  and the bridge to state space.
- **Project B (lectures V6–V10):** position control seen through state space.
  Normal forms, controllability/observability, pole placement, a Luenberger observer
  and a Kalman filter. Only the shaft angle θ is measured.

The rule for both projects: every result is derived by hand first, the core algorithms
are implemented from scratch, and `python-control` is used only as a reference to check
against.

## The plant

Armature-controlled DC motor. Input: armature voltage `u` (V).
States: angle `θ` (rad), angular velocity `ω` (rad/s), armature current `i` (A).

```
J·dω/dt = -b·ω + K·i
L·di/dt = -R·i - K·ω + u
dθ/dt   = ω
```

| Parameter | Meaning | Value |
| --- | --- | --- |
| J | rotor inertia | 0.01 kg·m² |
| b | viscous friction | 0.1 N·m·s |
| K | motor constant (K_t = K_e) | 0.01 N·m/A |
| R | armature resistance | 1 Ω |
| L | armature inductance | 0.5 H |

Actuator limit: |u| ≤ 12 V.

## Project A: digital speed control (V1–V5)

Goal: track a speed step of 100 rad/s with sampling times T = 0.1 s and T = 0.01 s,
and show what sampling actually changes.

| Milestone | Topic | What is implemented | Key question |
| --- | --- | --- | --- |
| A1 | Sampling (V1) | Euler difference equation, convolution sum, aliasing demo | How does the sampling time affect the discrete model? |
| A2 | z-transform (V2) | `longdiv`, exact ZOH discretization via partial fractions; comparison with Tustin, backward Euler, pole-zero matching | Which discretization is exact, and when? |
| A3 | Stability (V3) | `jury`, w-transformation + Routh-Hurwitz, discrete root locus, K_crit(T) | Why can sampling destabilize a loop that is always stable in continuous time? |
| A4 | Digital PID (V4) | Position and velocity algorithm with saturation, phase-loss compensation, w-domain design, IAE/ISE/ITAE | When can continuous controller parameters be reused? |
| A5 | Takahashi & deadbeat (V4) | Takahashi tuning from the oscillation test, deadbeat controller with and without dead time, intersample ripple check | What is the price of finite settling time? |
| A6 | State space (V5) | `c2d_ss` via matrix exponential, C(zI − A_d)⁻¹B_d vs. the G(z) from A2 | Do both views give the same discrete model? |

## Project B: position control with state estimation (V6–V10)

Goal: turn the shaft from 0 to 1 rad with T = 0.02 s, measuring only θ, and stay
stable under measurement noise and load disturbances.

| Milestone | Topic | What is implemented | Key question |
| --- | --- | --- | --- |
| B1 | Normal forms (V6) | Controllable, observable, diagonal and Jordan forms; similarity transforms | What changes between realizations, and what stays the same? |
| B2 | Controllability / observability (V7) | Kalman rank tests (continuous and discrete), loss of observability at critical sampling times, controllability vs. reachability | Which sensor makes which state visible? |
| B3 | State feedback (V8) | Pole placement in controllable canonical form, prefilter, deadbeat by state feedback, output feedback limits | Where should the closed-loop poles go? |
| B4 | Observer (V9) | Luenberger observer via observable canonical form, separation principle check | How fast should the observer be? |
| B5 | Kalman filter (V10) | Predict/correct loop, convergence of K_k and Σ_k, limit cases R → 0 and Q → 0 | How does the filter weigh model against measurement? |
| B6 | Full loop | State feedback + Kalman filter with noise, disturbance, saturation and 30 % inertia mismatch | How robust is the design? |

## Results

One figure per milestone, each with a one-sentence conclusion.

| Milestone | Figure | Conclusion |
| --- | --- | --- |
| A1 | `figures/a1_*.png` | _TODO_ |
| A2 | `figures/a2_*.png` | _TODO_ |
| A3 | `figures/a3_*.png` | _TODO_ |
| A4 | `figures/a4_*.png` | _TODO_ |
| A5 | `figures/a5_*.png` | _TODO_ |
| A6 | `figures/a6_*.png` | _TODO_ |
| B1 | `figures/b1_*.png` | _TODO_ |
| B2 | `figures/b2_*.png` | _TODO_ |
| B3 | `figures/b3_*.png` | _TODO_ |
| B4 | `figures/b4_*.png` | _TODO_ |
| B5 | `figures/b5_*.png` | _TODO_ |
| B6 | `figures/b6_*.png` | _TODO_ |

## Repository layout

```
sys2-dc-motor/
├── plant.py              # parameters, continuous model, A/B/C/D
├── project_a/
│   ├── a1_sampling.py … a6_statespace.py
│   └── mylib_a.py        # longdiv, zoh_pfz, jury, pid_loop, c2d_ss
├── project_b/
│   ├── b1_normalforms.py … b6_full_loop.py
│   └── mylib_b.py        # rnf, bnf, ctrb/obsv, pole placement, observer, kalman
├── tests/                # own implementations vs. python-control
├── figures/
└── README.md
```

## Setup

```bash
pip install numpy scipy sympy matplotlib control pytest
```

Run a milestone:

```bash
python project_a/a3_stability.py
```

Run the checks against `python-control`:

```bash
pytest tests/
```

## Definition of done (per milestone)

- Hand calculation and code agree to within 1e-6, or the difference is explained.
- Own implementation passes the `python-control` comparison in `tests/`.
- One figure and a one-sentence conclusion are added to the Results table.

## Reference

H. Unbehauen, *Regelungstechnik II*, 9th ed., Vieweg, 2007 (course reference literature).
Lecture slides V1–V10, Systemtheorie und Regelungstechnik 2, ACS, RWTH Aachen.