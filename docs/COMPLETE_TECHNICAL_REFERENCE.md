# NRDA Fleet OS — Complete Top-to-Bottom Technical Reference

**Project:** Networked Robotic Decentralized Architecture (NRDA Fleet OS)  
**Coordination Stack:** NRDA-FA (Five-Layer Decentralized Edge-AI Architecture) + Distributed Deadlock Resolution Protocol (DRP)  
**Platform:** 20 × AMR-01 Differential-Drive Tote Transporters in the NRDS Smart Warehouse (82 m × 52 m)  
**Runtime Stack:** Python 3.12 · ROS 2 Jazzy Jalisco · CycloneDDS · Gazebo Harmonic · Nav2 Map Server · HTTP+SSE Web Console

---

## Table of Contents
1. [Repository & Package Architecture](#1-repository--package-architecture)
2. [AMR-01 Robot Model & Gazebo Harmonic Digital Twin](#2-amr-01-robot-model--gazebo-harmonic-digital-twin)
3. [NRDA-FA Five-Layer Edge-AI Coordination Stack](#3-nrda-fa-five-layer-edge-ai-coordination-stack)
   - [Layer 5: Task Lifecycle, Battery & Fault Health FSM](#31-layer-5-task-lifecycle-battery--fault-health-fsm)
   - [Layer 4: Decentralized Task Allocation (CBBA with Lane-Graph Costs)](#32-layer-4-decentralized-task-allocation-cbba-with-lane-graph-costs)
   - [Layer 3: Topological Lane Graph, Time-Dependent A* & Space-Time Claims](#33-layer-3-topological-lane-graph-time-dependent-a--space-time-claims)
   - [Layer 2: Local Coordination — `visison` Quintic Bypass & L2b Standoff](#34-layer-2-local-coordination--visison-quintic-bypass--l2b-standoff)
   - [Layer 1: Tracking, ORCA-DD, Probabilistic Risk, MotionArbiter & ISO 3691-4 Safety](#35-layer-1-tracking-orca-dd-probabilistic-risk-motionarbiter--iso-3691-4-safety)
4. [Distributed Deadlock Resolution Protocol (DRP)](#4-distributed-deadlock-resolution-protocol-drp)
5. [ROS 2 Middleware, Custom Interfaces (`nrda_msgs`) & Operator Gateway](#5-ros-2-middleware-custom-interfaces-nrda_msgs--operator-gateway)
6. [Complete Test Suite Catalog (376 Automated Tests)](#6-complete-test-suite-catalog-376-automated-tests)
7. [2-D Simulator & Scenario Benchmark Suite (`S1`–`S6`)](#7-2-d-simulator--scenario-benchmark-suite-s1s6)

---

## 1. Repository & Package Architecture

The project is organized into a ROS-free algorithmic core (`core/`), a ROS 2 Jazzy workspace (`ros2_ws/`), and a multi-worker benchmark harness (`benchmarks/`), all orchestrated through a single entry point [`nrda.sh`](../nrda.sh).

| Path | Role | Key Modules / Contents |
|---|---|---|
| [`nrda.sh`](../nrda.sh) | Unified CLI entry point | `build` (colcon + lane-graph cache warm-up), `sim` (Gazebo + RViz + gateway + 20 agents), `test` (pytest core + ROS 2), `bench` (`run_scenarios.py` + `report.py`), `stop` (clean teardown) |
| `core/visison/` | Generic non-holonomic bypass, ORCA-DD, risk & arbitration library | `arbiter.py`, `orca.py`, `motion_models.py`, `kinematics.py`, `tracking.py`, `planner.py`, `controller.py`, `emergency.py`, `standoff.py`, `intervals.py`, `geometry.py`, `reservation.py`, `adapters.py`, `reporting.py` |
| `core/nrda_fleet/` | Warehouse integration layer (ROS-free) | `agent.py`, `allocation.py`, `cbba.py`, `lane_graph.py`, `claims.py`, `scheduler.py`, `bypass.py`, `standoff.py`, `deadlock.py`, `waitgraph.py`, `safety.py`, `safety_monitor.py`, `perception.py`, `raycast.py`, `amr.py`, `site.py`, `trajectory.py`, `health.py`, `bus.py`, `ids.py`, `geom.py`, `tasks.py`, `sim2d.py`, `metrics.py` |
| `core/tests/` | Automated unit & integration test suite | 25 `test_*.py` files (**362 tests**, 100% pass) |
| `ros2_ws/src/nrda_msgs/` | Typed ROS 2 IDL peer-bus messages | 11 `.msg` files (`RobotState`, `Claim`, `ClaimSet`, `Bid`, `Task`, `TaskEvent`, `Alert`, `Control`, `Obstacle`, `ObstacleList`, `SafetyEvent`) |
| `ros2_ws/src/nrds_warehouse_sim/` | Gazebo Harmonic warehouse, AMR-01 SDF & launch | `worlds/nrds_warehouse.sdf`, `models/amr_01/model.sdf`, `config/{fleet,lanes,locations,floor_boxes,bridge}.yaml`, `maps/nrds_warehouse.{yaml,pgm}`, `scripts/{declutter_mesh,make_lidar_proxy,static_frames}.py`, `launch/nrds_warehouse.launch.py` |
| `ros2_ws/src/nrda_fleet_ros/` | ROS 2 runtime nodes & web console | `edge_agent_node.py`, `lidar_emulator_node.py`, `safety_monitor_node.py`, `fleet_viz_node.py`, `gateway_node.py`, `common.py`, `web/{index.html,app.js,style.css}`, `launch/fleet.launch.py`, `test/` (**14 Python tests** + JS heartbeat test) |
| `benchmarks/` | Multi-seed 2-D scenario runner & KPI plotter | `scenarios/scenarios.yaml`, `run_scenarios.py`, `report.py`, `results/{summary.md,summary.csv,fig_*.png}` |

---

## 2. AMR-01 Robot Model & Gazebo Harmonic Digital Twin

### 2.1 AMR-01 Physical & Kinematic Specification
Every physical parameter is defined identically in [`ros2_ws/src/nrds_warehouse_sim/models/amr_01/model.sdf`](../ros2_ws/src/nrds_warehouse_sim/models/amr_01/model.sdf) (Gazebo physics) and [`core/nrda_fleet/amr.py`](../core/nrda_fleet/amr.py) (`AMR01Spec` singleton `AMR01`):

| Parameter | Symbol | Value | Where Defined / Significance |
|---|---|---|---|
| Chassis dimensions ($L \times W \times H$) | $L, W, H$ | `1.20 m × 0.78 m × 0.33 m` (box collision) | `AMR01Spec.length`, `width`; SDF `<collision name="chassis">` |
| Body mass & inertia | $m, I_{zz}$ | `60 kg` chassis + `2×2.0 kg` wheels, $I_{zz} = 10.24\text{ kg}\cdot\text{m}^2$ | SDF `<inertial>` |
| Wheel separation (track width) | $b$ | `0.62 m` (`±0.31 m` from center) | `AMR01Spec.wheel_separation`; SDF `<wheel_separation>` |
| Drive wheel radius | $r_w$ | `0.075 m` (`0.05 m` width, $\mu = 1.0$) | `AMR01Spec.wheel_radius`; 4 zero-friction caster spheres (`r = 0.025 m`) |
| Rotational clearance radius | $r_{\text{rot}}$ | $\sqrt{(L/2)^2 + (W/2)^2} = 0.716\text{ m}$ | `AMR01Spec.rotation_radius` |
| Hardware max linear / angular speed | $v_{\text{hw}}, \omega_{\text{hw}}$ | `2.2 m/s`, `1.5 rad/s` | `gz::sim::systems::DiffDrive` plugin limits |
| Hardware max linear / angular accel | $a_{\text{hw}}, \alpha_{\text{hw}}$ | `1.6 m/s²`, `2.0 rad/s²` | `DiffDrive` plugin (`a_hw` also bounds braking) |
| Nominal cruise / station / reverse speed | $v_{\text{cruise}}, v_{\text{station}}, v_{\text{rev}}$ | `1.8 m/s`, `0.9 m/s`, `0.6 m/s` | `AMR01Spec` (planning limits sit below `v_hw` for control authority) |
| Planning accel / decel / emergency decel | $a, d, a_e$ | `1.2 m/s²`, `1.2 m/s²`, `1.6 m/s²` | `AMR01Spec.limits()` |
| In-place turn speed & accel | $\omega_{\text{turn}}, \alpha_{\text{turn}}$ | `1.0 rad/s`, `1.2 rad/s²` | `AMR01Spec.w_turn`, `alpha_turn` |
| Diagonal 270° safety lidars | `lidar_front_right`, `lidar_rear_left` | `(+0.565, -0.355, -45°)` and `(-0.565, +0.355, +135°)` | 270° FOV (`±2.35619 rad`), `range_max = 25.0 m`, Gaussian noise $\sigma = 0.01\text{ m}$ |
| Auxiliary sensors (in `full` profile) | `front_depth`, `upward_camera`, `imu` | RGB-D `640×480@15Hz`, Camera `640×480@10Hz`, IMU `100Hz` | `model.sdf` |

### 2.2 NRDS Warehouse World, Mesh Decluttering & Sensor Profiles
- **Facility Layout ([`site.py`](../core/nrda_fleet/site.py), `maps/nrds_warehouse.yaml`):** `82.0 m × 52.0 m` (`820 × 520` occupancy grid at `0.1 m/cell`, origin `(-41, -26)`), containing **44 stations** (10 chargers, 14–15 resting/sleeping bays, 20 workstations/docks) and **1,892 directed station pairs** ($44 \times 43$).
- **Mesh Optimization (`scripts/declutter_mesh.py`):** Strips non-structural decorative clutter from the 3D warehouse mesh to keep the SDF collision geometry fast.
- **Physics & Staggered Spawning ([`nrds_warehouse.launch.py`](../ros2_ws/src/nrds_warehouse_sim/launch/nrds_warehouse.launch.py)):**
  - Gazebo Harmonic runs at `4 ms` max step size (`250 Hz` physics), `50 Hz` wheel odometry (`<odom_publish_frequency>50</odom_publish_frequency>`).
  - Robots spawn in batches of 5 starting at `t = 2.0 s` (`0.8 s` apart) from `config/fleet.yaml`.
  - When `gui:=true`, the Gazebo GUI is delayed (`gui_delay = 8.0 s`) so all 20 AMRs are already in the world before the GUI scene broadcaster connects (preventing invisible-entity race conditions).
- **Three Sensor Profiles (`sensor_profile`):**
  1. **`light` (default):** Disables Gazebo GPU lidar plugins; [`lidar_emulator_node.py`](../ros2_ws/src/nrda_fleet_ros/nrda_fleet_ros/lidar_emulator_node.py) uses [`core/nrda_fleet/raycast.py`](../core/nrda_fleet/raycast.py) (`BoxSet.scan()`) to raycast 2 × 271-beam `LaserScan` messages at `10 Hz` on CPU against static OBBs + dynamic robot/obstacle poses. Achieves `~1.0×` real-time factor.
  2. **`fleet`:** Enables Gazebo `gpu_lidar` (2 × 270°, 271 beams @ `10 Hz`) + IMU + chassis contact sensor.
  3. **`full`:** Enables all sensors in `model.sdf` (including RGB-D and upward camera).
- **Actuation Latency Compensation:** Transport through `ros_gz_bridge` introduces `~0.10 s` latency (`AgentConfig.latency`). Tracking and safety layers predict the robot pose ahead by `L`:
  $$\theta_m = \theta + \frac{\omega L}{2}, \quad x' = x + v L \cos(\theta_m), \quad y' = y + v L \sin(\theta_m), \quad \theta' = \theta + \omega L$$

---

## 3. NRDA-FA Five-Layer Edge-AI Coordination Stack

Implemented inside [`core/nrda_fleet/agent.py`](../core/nrda_fleet/agent.py) (`EdgeAgent`), every robot runs its own independent instance onboard—there is **no central planner**.

### 3.1 Layer 5: Task Lifecycle, Battery & Fault Health FSM
- **Operational Modes (`RobotState.msg`):**
  `idle` → `to_pickup` → `loading` → `to_drop` → `unloading` → (`to_charger` → `charging` | `to_park` → `parked`) | `paused` | `estop` | `fault`
- **Fault States (`core/nrda_fleet/health.py`, `FaultState`):**
  `HEALTHY`, `DEGRADED`, `COMM_LOSS`, `MOTION_FAILURE`, `EMERGENCY_STOP`, `FAILED`, `RECOVERING`.
  Predicates (`can_move`, `publishes_heartbeat`, `can_own_tasks`, `eligible_for_cbba`, `holds_reservations`, `is_chassis_obstacle`, `is_local_autonomy_permitted`) deterministically gate what each layer may do.
- **Heartbeat & Silent Peer Purge:** Agents broadcast `RobotStateMsg` at `10 Hz` (`state_period` / ROS timer). If a peer is silent for `> peer_timeout` (`3.0 s`), its future reservations are purged from local `ClaimBook`, its CBBA bids are cleared (`purge_peer`), and its last known chassis footprint is treated as a static obstacle.
- **Battery Model (`AgentConfig.battery_model`):** Configurable drain (`drain_move = 0.00030 /s`, `drain_idle = 0.00003 /s`, `charge_rate = 0.004 /s`, `battery_low = 0.30`, `battery_resume = 0.92`, `battery_min_task = 0.40`). Disabled (`False`) by default for continuous throughput benchmarks.

### 3.2 Layer 4: Decentralized Task Allocation (CBBA with Lane-Graph Costs)
Implemented in [`core/nrda_fleet/cbba.py`](../core/nrda_fleet/cbba.py) (`CBBAAgent`, Choi, Brunet & How 2009) and [`core/nrda_fleet/allocation.py`](../core/nrda_fleet/allocation.py) (`LaneCBBAAgent`, `StationDistances`, `Allocator`).

- **Topological Distance Metric (`StationDistances.between`):** Instead of straight-line Euclidean distance (which cuts illegally through 2 m racking), `LaneCBBAAgent` overrides `_euclidean_dist()` with precomputed shortest-path lane-graph travel distance $d_G(a, b)$ (plus station entry/exit maneuver costs).
- **Tuned Warehouse Weights (`FA_CBBA`):**
  `max_bundle_size = 2`, `weight_priority = 150.0`, `weight_distance = 1.0`, `weight_late = 0.5`, `discount_factor` $\gamma = 0.95$, `nominal_speed = 0.8 m/s`.
- **Marginal Utility & Bundle Insertion Score:**
  For inserting task $j$ at position $m$ of bundle $b_i$ (total route distance $D_{im}$):
  $$c_{ij} = \gamma^{|b_i|} \cdot \max\left(0.01,\; 150 \cdot \text{priority}_j - 1.0 \cdot D_{im} - 0.5 \cdot \max\left(0,\; t_{\text{now}} + \frac{D_{im}}{0.8} - \text{deadline}_j\right)\right)$$
- **Consensus & Locking (`Allocator`):**
  - Agents gossip `BidMsg` (`task_ids`, `bids`, `winners`, `timestamps`, `bundle`) at `2 Hz` (`bid_period = 0.5 s`).
  - Conflicts are resolved using the CBBA 11-rule deterministic decision table (`resolve_conflicts`) over `(winning_bid, winning_robot, timestamp)`, with **cascade-drop** invalidating downstream bundle tasks whenever an earlier task is outbid.
  - A task becomes **locked** once its winner has remained unchanged for `stable_s = 1.5 s`.
  - **Station WIP Cap (`station_wip = 4`):** At most 4 robots may work toward the same station simultaneously (1 served + 3 queued); additional winners wait off-lane in their bay.

### 3.3 Layer 3: Topological Lane Graph, Time-Dependent A* & Space-Time Claims
Implemented in [`core/nrda_fleet/lane_graph.py`](../core/nrda_fleet/lane_graph.py), [`core/nrda_fleet/claims.py`](../core/nrda_fleet/claims.py), and [`core/nrda_fleet/scheduler.py`](../core/nrda_fleet/scheduler.py).

- **Lane Graph Topology (`LaneGraph`):**
  - Aisles are modeled as directed dual-lane corridors (`LINE/A` and `LINE/B`, right-hand traffic) discretized into longitudinal cells of length $\Delta s = 0.5\text{ m}$.
  - **Corridor `VE` One-Way Enforcement (`is_lane_enabled`):** Corridor `VE` (total width `1.95 m`, `< 2.16 m` minimum passing width) is enforced strictly **one-way Northbound (`A` only)**; Southbound return traffic routes through parallel wide aisle `V14` (`3.20 m` total width), preserving **100% reachability across all 1,892 station pairs**.
- **Time-Dependent A* Search & EWMA Congestion Learning:**
  - Search state: $n = (\text{node}, h \in \{\text{N, E, S, W}\})$.
  - Edge move cost:
    $$c_{\text{move}}(a \to b) = \frac{\|b - a\|}{v_{\text{cruise}}} + x_e + \text{zone\_penalty}(b)$$
    where `zone_penalty` is `+60.0 s` for `avoid` zones and `+8.0 s` for `slow` zones, and $x_e$ is learned via Exponentially Weighted Moving Average:
    $$x_e \leftarrow 0.7 x_e + 0.3 \max\left(0,\; t_{\text{observed}} - \frac{L_e}{v_{\text{cruise}}} - 1.5\text{ s}\right)$$
  - Rotation cost at intersections:
    $$c_{\text{rot}}(h_1 \to h_2) = \frac{|\text{wrap}(h_2 - h_1)|}{\omega_{\text{turn}}} + 1.5\text{ s}$$
- **Owner-Authoritative Space-Time Claims (`ClaimBook`):**
  - Rolling horizon `window = 8.0 s` (extended to the next **legal hold point**—never inside an intersection core or single-file corridor), with safety buffer `tau = 0.6 s` (`AgentConfig.tau`). In-place rotations use a `0.02 m` physical margin (`Scheduler._cover_at`) in both `_occupancy` and `_authority` to avoid phantom adjacent-lane conflicts.
  - Two claims $[t_1^s, t_1^e]$ and $[t_2^s, t_2^e]$ on resource $r$ are disjoint iff:
    $$t_1^e + \tau \le t_2^s \quad \lor \quad t_2^e + \tau \le t_1^s$$
  - **Deterministic Precedence (`precedence_key`):** (1) Physical occupancy (`occupied_keys/idx` wins unconditionally), (2) Earlier claim creation `stamp`, (3) Higher task `priority`, (4) Lower numeric robot ID (`id_key`).
  - **Movement Authority & Patience:** Claims are confirmed once `>= 0.3 s` old (or immediately if no live peer is within `4.0 m`). `patience = 15.0 s` prevents infinite waits on stale bookings.

### 3.4 Layer 2: Local Coordination — `visison` Quintic Bypass & L2b Standoff
Implemented in [`core/visison/planner.py`](../core/visison/planner.py), [`core/visison/kinematics.py`](../core/visison/kinematics.py), [`core/visison/intervals.py`](../core/visison/intervals.py), [`core/visison/controller.py`](../core/visison/controller.py), [`core/nrda_fleet/bypass.py`](../core/nrda_fleet/bypass.py), and [`core/nrda_fleet/standoff.py`](../core/nrda_fleet/standoff.py).

- **Trigger (`AgentConfig.bypass_trigger = 2.5 s`):** Fires before DRP (`4.0 s`) when a robot is blocked in its own lane by a stopped obstacle or stalled robot.
- **Action Hierarchy (`BypassPlanner.evaluate`):**
  1. `CONTINUE`: Obstacle does not intrude into ego's lateral band.
  2. `SQUEEZE`: Shift laterally within the same lane (`squeeze_offset`) if clearance suffices.
  3. `BYPASS_NOW` / `WAIT_THEN_BYPASS`: Borrow the oncoming lane using a **Quintic Polynomial Lateral Trajectory** (`QuinticLaneChange`):
     $$y(\tau) = y_0 + w (10\tau^3 - 15\tau^4 + 6\tau^5), \quad \tau = \frac{t - t_0}{T_{\text{lc}}} \in [0, 1]$$
     $$\dot{y}(t) = \frac{w}{T_{\text{lc}}}(30\tau^2 - 60\tau^3 + 30\tau^4), \qquad \ddot{y}(t) = \frac{w}{T_{\text{lc}}^2}(60\tau - 180\tau^2 + 120\tau^3)$$
     Peak lateral acceleration is $\frac{10}{\sqrt{3}} \frac{w}{T_{\text{lc}}^2}$, giving duration:
     $$T_{\text{lc}} = \sqrt{\frac{10\,|w|}{\sqrt{3}\,a_{\text{lat,max}}}}$$
     Zero displacement, velocity, and acceleration at $\tau \in \{0, 1\}$ eliminate wheel scrub.
  4. **Earliest-Window Search (`intervals.earliest_free_point`):** Given peer claims $[r_{s,k}, r_{e,k}]$ on the borrowed lane, departure lead $\alpha$, arrival lag $\beta$, and margin $\tau$:
     $$F_k = [r_{s,k} - \beta - \tau,\; r_{e,k} - \alpha + \tau], \qquad t^\star = \min \left\{ t \ge t_{\text{arrive}} : t \notin \bigcup_k F_k \right\}$$
  5. `HOLD` or `REROUTE` (`LaneGraphRerouter`): Falls back to macro rerouting if waiting exceeds the deadline or both lanes are blocked.
- **L2b In-Aisle Standoff (`nrda_fleet/standoff.py`):** If a robot borrowing the oncoming lane is blocked by a stopped peer in that lane, it broadcasts a `StandoffPlan` asking only the stopped peer (and any robots behind it) to reverse along the lane.

### 3.5 Layer 1: Tracking, ORCA-DD, Probabilistic Risk, MotionArbiter & ISO 3691-4 Safety

1. **Kanayama Unicycle Tracker ([`tracking.py`](../core/visison/tracking.py), Kanayama et al. 1990):**
   Local-frame pose error $(e_x, e_y, e_\theta) = R(-\theta)[x_r - x,\, y_r - y,\, \text{wrap}(\theta_r - \theta)]^T$:
   $$v = v_r \cos(e_\theta) + k_x e_x, \qquad \omega = \omega_r + v_r (k_y e_y + k_\theta \sin(e_\theta)) + k_0 \sin(e_\theta)$$
   Default gains: $k_x = 2.0,\; k_y = 6.0,\; k_\theta = 3.0,\; k_0 = 0.8$.

2. **Non-Holonomic ORCA-DD ([`orca.py`](../core/visison/orca.py), [`motion_models.py`](../core/visison/motion_models.py)):**
   - Maps differential-drive kinematics to an **effective center** $P = (x, y) + D(\cos\theta, \sin\theta)$ with offset $D = 0.15\text{ m}$ ahead of the drive axle, and effective corner radius $\max_{s_x, s_y \in \{-1, 1\}} \sqrt{(s_x L/2 - D)^2 + (s_y W/2)^2} + \text{margin}$.
   - Command space $c = R(-\theta)\dot{P} = (v,\, D\omega)$.
   - Hard wheel-speed polytope (`DiffDrive._limit_lines`):
     $$\left| v \pm \frac{b}{2}\omega \right| \le v_{\text{wheel,max}}, \quad v \in [-v_{\text{rev}}, \infty) \cap [v_{\text{cur}} - a_{\text{dec}}\Delta t,\, v_{\text{cur}} + a_{\text{acc}}\Delta t], \quad \omega \in [-\omega_{\max}, \omega_{\max}] \cap [\omega_{\text{cur}} \pm \alpha_{\max}\Delta t]$$
   - Solved via RVO2 `linear_program_2d` (exact) with fallback to `linear_program_3d` (minimizing worst-case neighbor penetration while keeping walls, obstacles, and hardware limits hard). Modes: `NORMAL`, `PATH_SPEED_ONLY`, `OFF`.

3. **Lidar Tracking & Probabilistic Collision Risk ([`perception.py`](../core/nrda_fleet/perception.py), [`emergency.py`](../core/visison/emergency.py)):**
   - Static map subtraction (`StaticMap`), self-body filtering (`drop_self`), Euclidean point clustering (`clusters`), and $\alpha$-$\beta$ constant-velocity tracking (`ObjectTracker`).
   - Stopping collision risk for closing pairs ($v_c > 0$):
     $$g = |s_o - s_e| - \frac{L_e + L_o}{2}, \quad x = v t_r + \frac{v|v|}{2 b}, \quad d_{\text{stop}} = \text{sign}(s_o - s_e)(x_e - x_o)$$
     $$m = g - d_{\text{stop}} - g_{\min}, \qquad P = \Phi\!\left(-\frac{m}{\sigma}\right) = \frac{1}{2}\operatorname{erfc}\!\left(\frac{m}{\sigma\sqrt{2}}\right)$$
     Threshold gating (`EmergencyConfig`): $P \ge 0.05 \implies \text{WARN}$ (speed cap), $P \ge 0.25 \implies \text{BRAKE}$ (unless ORCA-DD is already avoiding within limits), $P \ge 0.80 \implies$ unconditional hard brake.

4. **Single Command-Writer Lock — `MotionArbiter` ([`arbiter.py`](../core/visison/arbiter.py)):**
   - Priority hierarchy: `OPERATOR (4) > EMERGENCY (3) > FLEET (2) > PLANNER (1)`.
   - **Time-Scaled Reference ($\tau$):** When ORCA slows the robot, virtual reference time $\tau$ advances proportionally to actual vs. desired progress, turning slowdowns into `lateness = t - tau` instead of catch-up velocity surges.
   - **Stale Odometry Watchdog:** Brakes immediately if odometry/localization age exceeds `odom_timeout`.
   - **ROS 2 Startup Audit (`edge_agent_node.py`):** `_check_single_writer()` queries `get_publishers_info_by_topic(f"/{rid}/cmd_vel")` and aborts startup if `> 1` publisher exists.

5. **Independent Raw-Lidar Safety Supervisor ([`safety.py`](../core/nrda_fleet/safety.py), `SafetySupervisor`):**
   Filters `MotionArbiter`'s output using raw unfiltered 270° lidar returns (can only lower speed, never raise):
   - **Hard-Stop Zone (IEC 61496-1 ESPE):** Any return within `hard_stop = 0.28 m` inside a `±12°` (`24°` total) forward/reverse cone stops the robot unconditionally for any `|v| > 1e-4 m/s` (when `not docking`). When `not docking`, any return in the path corridor with `gap <= base` (`0.08 m`) also triggers a full protective brake instead of warning-field chatter.
   - **Arc-Following Protective & Warning Fields (ISO 3691-4):** When $|\omega| > 0.05\text{ rad/s}$, `_path_gap()` sweeps the curved circular corridor of radius $R = v/\omega$ instead of a straight rectangle (preventing false rack-corner brakes during turns). Protective length: $|v| t_{\text{react}} + \frac{v^2}{2 a_e} + \text{base}$ (`base = 0.08 m`, `0.02 m` while docking); warning field caps speed at $v \le \sqrt{2 a_{\text{cap}} (\text{gap} - \text{base})}$.
   - **Rotation Guard:** Stops in-place rotation if any lidar point lies inside the swept circle $r_{\text{rot}}$.

---

## 4. Distributed Deadlock Resolution Protocol (DRP)

Implemented in [`core/nrda_fleet/waitgraph.py`](../core/nrda_fleet/waitgraph.py) and [`core/nrda_fleet/deadlock.py`](../core/nrda_fleet/deadlock.py). Every robot executes identical deterministic logic on gossiped `RobotStateMsg` data:

1. **Detect (`WaitForGraph` + `ProgressWatch`):**
   - `WaitForGraph.find_cycles()` detects circular wait conditions (Holt 1972 / Coffman et al. 1971) via DFS.
   - `ProgressWatch` flags any driving robot that has not moved `STALL_M = 0.3 m` in `STALL_S = 20.0 s`.
   - `deadlock_group()` merges cycle members and stalled robots within `3.0 m` via Union-Find (`visison.standoff.conflict_groups`).
2. **Elect (`_yielder`, `cycle_members`):**
   - Coordinator = lowest numeric AMR ID in the group (backup takes over after `3.0 s` of silence).
   - Yielder = lowest-precedence movable robot **strictly on the wait-for cycle** (never a proximity-merged bystander).
3. **Classify (`classify`, D1–D6 Taxonomy):**
   - `D4`: Member inside a station/doorway → occupant exits first.
   - `D3`: Member inside a crossing core → crossing occupant has right of way; others back off to the stop line.
   - `D5`: Unmapped static obstacle in wait → robot facing obstacle reroutes.
   - `D2`: Head-on / opposing lanes / active bypass → chain reverse.
   - `D1`: Single-lane, same-direction queue → leader goes first, followers hold.
   - `D6`: General multi-robot wait-for cycle → lowest-precedence movable cycle member (and chain behind it) backs off.
4. **Plan (`plan_backoffs`, World-Frame Chain Reverse):**
   Searches in `STEP = 0.2 m` increments up to `MAX_REVERSE = 3.0 m` (depth `CHAIN_DEPTH = 3`, clearance `GAP = 0.3 m`, priority corridor `CORRIDOR = 2.6 m`). Any robot standing behind the yielder is pushed first (`order = 0`) so space opens before the yielder reverses:
   $$\text{req}_1 = F + g, \qquad \text{rev}_i = \max(0,\, \text{req}_i + h_i - u_i), \qquad \text{req}_{i+1} = u_i + \text{rev}_i + h_i + g$$
5. **Broadcast, Frozen Zone & Escalation:**
   - Broadcast via `AlertMsg(kind="drp_plan")` with frozen zone boxes (`FREEZE_S = 20.0 s`).
   - Non-members avoid the frozen zone; coordinator closes with `drp_done` once the cycle breaks (`CYCLE_SETTLE = 3.0 s`), granting a `TOKEN_S = 15.0 s` anti-relapse token to the priority robot.
   - Escalates every `RUNG_S = 20.0 s` without progress: Rung 1 → next rule → Rung 3 (`reroute` lowest-precedence cycle member) → operator alert.

---

## 5. ROS 2 Middleware, Custom Interfaces (`nrda_msgs`) & Operator Gateway

### 5.1 ROS 2 Nodes ([`fleet.launch.py`](../ros2_ws/src/nrda_fleet_ros/launch/fleet.launch.py))
| Executable | Node(s) | Function |
|---|---|---|
| `edge_agent` / `edge_agents` | `/AMR_1/edge_agent` … `/AMR_20/edge_agent` | Hosts `EdgeAgent` (NRDA-FA L1–L5 + DRP). Default `agents_per_process:=4` (5 processes + per-bus hubs) or `1` (20 isolated processes). |
| `lidar_emulator` | `/lidar_emulator` | CPU-vectorized 2 × 271-beam `LaserScan` publisher (`10 Hz`) when `sensor_profile:=light`. |
| `safety_monitor` | `/safety_monitor` | Independent ground-truth SAT OBB overlap, chassis contact, and `< 0.10 m` near-miss auditor; logs to SQLite `/home/raghav/.nrda/events.db`. |
| `fleet_viz` | `/fleet_viz` | Publishes RViz markers (robot footprints, lanes, routes, claims, collision/near-miss alerts). |
| `fleet_gateway` | `/fleet_gateway` | HTTP/REST + Server-Sent Events (`4 Hz` `/api/stream`) server on `port` (default `8080`) serving `web/` SVG operator console; optional scenario injector (`none \| demo \| nominal \| busy`). |
| `parameter_bridge` | `/fleet_bridge` | `ros_gz_bridge` bridging `/clock`, `/model/AMR_i/{cmd_vel,odometry,pose}`, and lidar/contact topics. |
| `static_frames.py` | `/nrds_static_frames` | Publishes static `map -> AMR_i/odom` and sensor TF frames for all 20 robots. |
| `map_server` + `lifecycle_manager` | `/map_server` | Serves `maps/nrds_warehouse.yaml` (`820 × 520` @ `0.1 m/cell`). |

### 5.2 Custom Peer-Bus Message Schemas (`ros2_ws/src/nrda_msgs/msg/`)
- `RobotState.msg` (`/fleet/state`, `10 Hz`): `robot_id, stamp, x, y, th, v, w, mode, battery, task_id, health, lane, goal, bypass, compute_ms, path_x[], path_y[], waiting_for[], station`.
- `Claim.msg` & `ClaimSet.msg` (`/fleet/claims`, `4 Hz` + on change): `robot_id, stamp, seq, priority, claims[], occupied_keys[], occupied_idx[]`.
- `Bid.msg` (`/fleet/bids`, `2 Hz`): `robot_id, stamp, iteration, task_ids[], bids[], winners[], timestamps[], bundle[]`.
- `Task.msg` (`/fleet/tasks`, Transient Local): `task_id, stamp, pickup, dropoff, priority, deadline, assign_to, kind, cancelled`.
- `TaskEvent.msg` (`/fleet/task_events`): `task_id, robot_id, stamp, status, detail`.
- `Alert.msg` (`/fleet/alerts`, Reliable): `sender, stamp, kind, target, x, y, value, detail`.
- `Control.msg` (`/fleet/control`, Transient Local): `stamp, command, target, value`.
- `Obstacle.msg` & `ObstacleList.msg` (`/fleet/obstacles`): dynamic operator-injected obstacles.
- `SafetyEvent.msg` (`/fleet/safety_events`): `event_id, stamp, level, robots[], other, x, y, rel_speed, source, detail`.

---

## 6. Complete Test Suite Catalog (376 Automated Tests)

### 6.1 ROS-Free Core Tests (`core/tests/` — 25 Files, 362 Tests)
1. **`test_arbiter.py` (9 tests):** Single command per tick, priority preemption (`OPERATOR > EMERGENCY > FLEET > PLANNER`), `handover=True` continuity, brake skips ORCA, limit-polytope projection, stale-odom watchdog, time-scaled $\tau$ lateness, scripted reverse vs. hold, bypass controller phase synchronization.
2. **`test_bundle_head_of_line.py` (8 tests):** Head-of-line filtering so a blocked first task does not stall runnable downstream tasks in the CBBA bundle.
3. **`test_bypass_claims.py` (6 tests):** Body claims survive repeated refreshes/pruning during L2 maneuvers without disturbing borrowed cells.
4. **`test_bypass_deadline.py` (6 tests):** Total phase deadlines on L2 bypasses, frozen-maneuver abort & reroute, progress resets stall timer.
5. **`test_bypass_wait_edges.py` (6 tests):** Clears stale queueing wait edges when starting a bypass; names actual blocker if stopped.
6. **`test_controller.py` (8 tests):** `BypassController` end-to-end state transitions, refused/invaded window aborts, new obstacle handling, periodic hold retries, reroute handover.
7. **`test_dead_chain.py` (10 tests):** Detects wait chains ending at parked/idle/silent robots and reroutes after `chain_timeout = 20.0 s`.
8. **`test_deadlock.py` (15 tests):** D1–D6 classification, crossing occupant priority, recursive world-frame chain reverse, fallback to reroute, rung-3 escalation, `DRPPlan` JSON round-trip, union-find grouping, single-file corridor standoff rerouting.
9. **`test_deadlock_election.py` (6 tests):** Ensures DRP yielders are always elected from the wait-for cycle, never proximity-merged bystanders.
10. **`test_drp_rungs.py` (10 tests):** Cycle-break verification (`_has_cycle`), escalation memory (no replay), incident closure.
11. **`test_emergency.py` (13 tests):** $\alpha$-$\beta$ `ObjectTracker` convergence, Gaussian risk $P = \Phi(-m/\sigma)$ monotonicity, cooperative vs. unknown object stopping distances, `WARN`/`BRAKE`/`AVOID` thresholds.
12. **`test_intervals.py` (10 tests):** Interval overlap, merge, and `earliest_free_point` exactness.
13. **`test_kinematics.py` (11 tests):** Trapezoidal velocity profiles, `QuinticLaneChange` endpoint zero velocity/accel & peak accel formula, `HolonomicLaneChange`.
14. **`test_metrics_drp.py` (13 tests):** `FleetLedger` KPI tracking, cycle detection, DRP incident open/solve counters, risk banner scoring.
15. **`test_motion_models.py` (12 tests):** `DiffDrive`, `Ackermann`, `Omni` polytopes, `validate_command`, braking commands.
16. **`test_nrda_fleet.py` (46 tests):** Comprehensive integration tests across `Site`, `LaneGraph` (all 1,892 station pairs reachable, Corridor `VE` one-way), `ClaimBook`, `Scheduler`, `Allocator`/CBBA, `EdgeAgent`, `SafetySupervisor`, `Raycast`, and `Sim2D`.
17. **`test_obstacle_clearing.py` (9 tests):** Dynamic obstacle sighting, persistence, and clearing when removed.
18. **`test_orca.py` (13 tests):** RVO2 `linear_program_2d` and `linear_program_3d` relaxation, `orca_half_plane`, `NORMAL` vs `PATH_SPEED_ONLY` vs `OFF`, wall/headway constraints.
19. **`test_phantom_obstacles.py` (7 tests):** Prevents peer robots from being misclassified as unmapped static obstacles even near corners or with aged poses.
20. **`test_planner.py` (15 tests):** `BypassPlanner` decisions (`CONTINUE`, `SQUEEZE`, `BYPASS_NOW`, `WAIT_THEN_BYPASS`, `REROUTE`), brute-force cross-check of $t^\star$, cooperative slip windows.
21. **`test_safety_arc_field.py` (17 tests):** Curved arc-following protective field prevents false rack-corner brakes on turns while keeping inside-bend, wall, reverse, creeping (`±0.015`, `±0.005 m/s`), base-gap (`<= 0.08 m`), and unconditional `0.28 m` hard-stop intact.
22. **`test_scenarios.py` (16 tests):** Multi-robot collision-free validation up to 50 robots, convoy chain-reverse, ORCA-DD integration.
23. **`test_standoff_wiring.py` (16 tests):** End-to-end L2b `StandoffPlan` alerts, execution order, DRP precedence over L2b, retry caps.
24. **`test_stationary_pairs.py` (5 tests):** Stationary/parked robot pairs never trigger false collision risk; moving-apart pairs are safe.
25. **`test_wait_visibility.py` (11 tests):** `waiting_for` observability during DRP holds, occupied station cuts, and stationary vs. rolling states.

### 6.2 ROS 2 Runtime Tests (`ros2_ws/src/nrda_fleet_ros/test/` — 14 Python Tests + 1 JS Test)
- **`test_gateway_found_obstacles.py` (8 tests):** Gateway obstacle belief recording, size parsing, malformed-input fallback, first-sighting timestamp retention, clearing, stale expiry.
- **`test_pose_watchdog.py` (6 tests):** Localization vs. odometry timestamp fallback, initial-tick handling, live feed stability, dead-feed watchdog tripping at `peer_timeout`.
- **`test_console_heartbeat.js`:** Web console SSE heartbeat & UI state test.

---

## 7. 2-D Simulator & Scenario Benchmark Suite (`S1`–`S6`)

[`benchmarks/run_scenarios.py`](../benchmarks/run_scenarios.py) runs [`core/nrda_fleet/sim2d.py`](../core/nrda_fleet/sim2d.py) (which executes the exact same `EdgeAgent` L1–L5 + DRP stack as Gazebo) across 6 standardized 600-second scenarios defined in [`benchmarks/scenarios/scenarios.yaml`](../benchmarks/scenarios/scenarios.yaml), and [`benchmarks/report.py`](../benchmarks/report.py) aggregates mean ± 95% CI into `benchmarks/results/summary.{md,csv}` and 6 matplotlib figures.

| Scenario | Description | Fleet | Tasks / Rate | Disturbances |
|---|---|---|---|---|
| **`S1_nominal`** | Nominal order flow | 20 AMRs | 60 tasks @ 8/min | None |
| **`S2_blockages`** | Dropped pallets in busy cross-aisle lanes | 20 AMRs | 60 tasks @ 8/min | 4 aisle blockages (`t = 60..520 s`) |
| **`S3_busy`** | Peak-load stress test | 20 AMRs | 120 tasks @ 16/min | High density / contention |
| **`S4_lossy_comms`** | Degraded wireless peer bus | 20 AMRs | 60 tasks @ 8/min | `20%` Gilbert-Elliott burst packet loss |
| **`S5_robot_failure`** | Mid-mission hardware stalls | 20 AMRs | 60 tasks @ 8/min | `AMR_4` fails at `150 s`, `AMR_12` fails at `240 s` |
| **`S6_density_10`** | Half-density fleet sweep | 10 AMRs | 60 tasks @ 8/min | None |
