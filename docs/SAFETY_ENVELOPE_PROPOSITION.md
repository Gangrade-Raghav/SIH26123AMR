# Safety-Envelope Stopping Bound Under Actuation Latency (NRDA-FA)

> **Purpose:** Concise formal stopping-distance proposition for the IEEE manuscript, adapted in style from the kinodynamic envelope bounds of Cecchi et al. (*IEEE RA-L*, 2021, Sec. III) and grounded verbatim in `core/nrda_fleet/safety.py` and `core/nrda_fleet/amr.py` (`branch: paper-v4-upgrades`).

---

## 1. Physical Model & Parameters (AMR-01)

Let each differential-drive robot have pose $p(t) = (x(t), y(t), \theta(t)) \in SE(2)$, longitudinal speed $v(t) \in [-v_{\text{hw}}, v_{\text{hw}}]$, and yaw rate $\omega(t) \in [-\omega_{\text{hw}}, \omega_{\text{hw}}]$, with parameters from `core/nrda_fleet/amr.py`:

| Symbol | Code Identifier | Value | Unit | Meaning |
|---|---|---|---|---|
| $L$ | `length / 2` | `0.60` | m | Half-length (axle to front/rear bumper) |
| $W$ | `width / 2 + side` | `0.45` | m | Half-width (`0.39`) + lateral margin (`0.06`) |
| $v_{\text{cruise}}$ | `v_cruise` | `1.80` | m/s | Nominal planner cruise speed ($v_{\text{hw}} = 2.20$) |
| $a_e$ | `e_decel` | `1.60` | m/s² | Emergency deceleration ($= a_{\text{hw}}$) |
| $\alpha_{\text{hw}}$ | `alpha_hw` | `2.00` | rad/s² | Maximum angular deceleration |
| $t_r$ | `safety.reaction` | `0.15` | s | Nominal controller/pipeline reaction time |
| $t_s$ | `safety.scan_age` | `0.10` | s | Worst-case age of the newest 10 Hz lidar scan |
| $\Delta t_{\text{act}}$ | `cfg.latency` | `0.10` | s | Command-to-wheel actuation + feedback delay |
| $d_0$ | `safety.base` | `0.08` | m | Mandatory static bumper clearance (`0.02` when docking) |
| $d_{\text{hard}}$ | `safety.hard_stop` | `0.28` | m | Unconditional hard-stop cone distance |
| $a_w$ | `safety.decel_cap` | `0.80` | m/s² | Warning-field speed-cap deceleration |

---

## 2. Assumptions

1. **A1 (Bounded actuation delay):** A velocity command issued at time $t$ takes effect on the wheels no later than $t + \Delta t_{\text{act}}$.
2. **A2 (Bounded scan age):** Every lidar return in `pts_body` is no older than $t_s$ seconds at evaluation time $t$.
3. **A3 (Conservative braking):** Once an emergency brake command $(0, 0)$ takes effect, the robot decelerates at rate at least $a_e$ (linear) and $\alpha_{\text{hw}}$ (angular) until stopping.
4. **A4 (Locally quasi-static obstacle during stopping):** For the single-robot stopping-field guarantee, the nearest obstacle return along the corridor does not accelerate toward the robot faster than zero during the braking interval (moving crossing peers are handled separately by `_crossing_risk()` and `EmergencyMonitor`).
5. **A5 (Bounded prediction error over $\Delta t_{\text{act}}$):** Over the short horizon $\Delta t_{\text{act}} = 0.10\text{ s}$, constant-velocity/constant-yaw dead-reckoning predicts the robot's pose at $t + \Delta t_{\text{act}}$ accurately to within the base margin $d_0$.

---

## 3. Proposition 1 (Tight Stopping Distance Under Forward Compensation)

**Statement.** *Consider a robot at time $t$ with speed $v$ issuing velocity command $(v_{\text{cmd}}, \omega_{\text{cmd}})$ under Assumptions A1–A5. Suppose the pose and lidar returns are forward-projected by $\Delta t_{\text{act}}$ before evaluating the protective field (`latency_dedup=True` in `core/nrda_fleet/agent.py`):*

$$
\hat{x} = x + v \cos\!\left(\theta + \tfrac{1}{2}\omega \Delta t_{\text{act}}\right) \Delta t_{\text{act}}, \quad
\hat{y} = y + v \sin\!\left(\theta + \tfrac{1}{2}\omega \Delta t_{\text{act}}\right) \Delta t_{\text{act}}, \quad
\hat{\theta} = \theta + \omega \Delta t_{\text{act}}.
$$

*Then a straight-line protective field evaluated in the predicted frame $(\hat{x}, \hat{y}, \hat{\theta})$ with length*

$$
d_{\text{prot}}^{\text{dedup}}(v) = d_0 + t_r |v| + \frac{v^2}{2 a_e}
$$

*guarantees that the robot comes to rest with at least clearance $d_0$ from any stationary return observed at $t$.*

**Proof sketch.**
1. Between $t$ and $t + \Delta t_{\text{act}}$, the previous command remains active; under constant $(v, \omega)$ dead-reckoning (A5), the robot moves longitudinally by $|v| \Delta t_{\text{act}}$ and rotates by $\omega \Delta t_{\text{act}}$, arriving at $(\hat{x}, \hat{y}, \hat{\theta})$ exactly when a command issued at $t$ takes effect (A1).
2. Transforming `pts_body` into the frame $(\hat{x}, \hat{y}, \hat{\theta})$ (`agent.py:439–443`) shifts the measured forward gap $g(t)$ to the gap $g(t + \Delta t_{\text{act}}) = g(t) - |v|\Delta t_{\text{act}}$ that remains at actuation time.
3. From $t + \Delta t_{\text{act}}$ onward, at most $t_r$ elapses before full braking begins, traveling $|v| t_r$, followed by braking distance $v^2 / (2 a_e)$ under A3.
4. Hence stopping before leaving clearance $d_0$ requires
   $$g(t + \Delta t_{\text{act}}) \ge d_0 + t_r |v| + \frac{v^2}{2 a_e} = d_{\text{prot}}^{\text{dedup}}(v).$$
   Whenever $g(t + \Delta t_{\text{act}}) < d_{\text{prot}}^{\text{dedup}}(v)$, `SafetySupervisor.filter()` overrides the command to $(0, 0)$. $\square$

### Corollary (Exact Diagnosis of the `v3` Double-Counting Penalty)

In the frozen `v3` build (`latency_dedup=False`), `agent.py` **both**:
1. shifted `pose_c` and `pts_body` forward by $\Delta t_{\text{act}}$ (accounting for $|v|\Delta t_{\text{act}}$), **and**
2. added `cfg.latency` to `self.safety.reaction` and `self.safety.scan_age` (`safety.reaction = t_r + Δt_act`).

The effective stopping distance enforced against the *current* pose $p(t)$ was therefore:

$$
d_{\text{eff}}^{\text{v3}}(v) = d_0 + (t_r + 2\Delta t_{\text{act}})|v| + \frac{v^2}{2 a_e},
$$

over-padding the straight-line protective field by an extra **$\Delta t_{\text{act}} |v|$** (`0.18 m` at $v_{\text{cruise}} = 1.8\text{ m/s}$, and **two** redundant $\Delta t_{\text{act}}$ terms totaling **`0.20 s`** inside the rotation and arc-guard sweep horizons $H = t_r + t_s + \max(|v|/a_e, |\omega|/\alpha_{\text{hw}})$).

| Quantity at $v = 1.8\text{ m/s}$, $\omega = 1.0\text{ rad/s}$ | `v3_double` (`latency_dedup=False`) | `v4_dedup` (`latency_dedup=True`) | Redundant Padding Removed |
|---|---:|---:|---:|
| Straight protective field $d_{\text{prot}}$ (in $\hat{p}$ frame) | `1.54 m` | `1.36 m` | **`−0.18 m` (−11.7%)** |
| Effective field from current pose $p(t)$ | `1.72 m` | `1.54 m` | **`−0.18 m`** |
| Rotation/arc-guard horizon $H$ | `1.58 s` | `1.38 s` | **`−0.20 s` (−12.7%)** |
| Empirical `S1_nominal` throughput (`beams=271`, `n=3`) | `104.0±42.1/h` | **`122.0±3.5/h`** | **`+17.3%` (12× lower SD)** |
| Empirical `S1_nominal` persistent stalls | `1496 s` | **`881 s`** | **`−41.1%` (matches `ideal_0s` `884 s`)** |
| Empirical `S1`/`S3` collisions (`v4_dedup`) | `0/1` / `0/0` | **`0/0` / `0/0`** | **0 safety regressions** |

---

## 4. Explicit Limitations (What Proposition 1 Does *Not* Prove)

To keep the paper rigorously honest (matching the scope discipline of Cecchi et al., 2021):
1. **No fleet-wide liveness/completeness proof:** Proposition 1 is a **local single-robot safety bound**, not a global deadlock-freedom theorem. Narrow-aisle and deep-tree deadlocks (e.g., `M4_deeptree` at `n=20`) are handled by admission control, `PC-RHCR`, and the 6-rung DRP.
2. **Dynamic peers moving toward ego:** Assumption A4 excludes an opposing robot accelerating toward ego during braking; crossing conflicts rely on `_crossing_risk()` and `EmergencyMonitor` with probabilistic/kinematic margins.
3. **Unmodeled wheel slip & dropped scans:** Exceeding A2 (`scan_age > 0.10 s`) or experiencing unmodeled acceleration/slip beyond A5 can erode $d_0$.
4. **Warning-field smoothness vs. hard safety:** The warning cap $v_{\text{cap}} = \sqrt{2 a_w (g - d_0)}$ shapes approach smoothness; only the protective field and hard-stop cone act as hard safety vetoes.
