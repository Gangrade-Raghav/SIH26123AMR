# NRDA-FA — Complete Master Engineering Report (Frozen Release)

> **Project:** NRDA-FA (Non-blocking, Resilient, Decentralised Autonomy — Fleet Architecture)
> **Domain:** 20-AMR Autonomous Smart Warehouse Fleet OS (`NRDS` warehouse layout)
> **Status:** **Frozen Release Candidate (2026-12-27)** — Phases 1–4, Phases F1–F4, Phases G1–G4, Live Follow-Ups #1–#5, Redesigned Web Console
> **Test Suite:** **457/457 core Python tests passing** (34 files) · **8 passed / 2 skipped ROS 2 tests** · **0 RR collisions across 45/45 scenario+realistic, 12/12 scaling & 60/60 M1 external-baseline trials** · **Latest live Gazebo Harmonic v4 verify (`v4_gz_verify`): `777.0 s`, `55/104` delivered (`256.5/h`), `0` collisions, `0` near misses, `0` escalated, `14.14 ms` p95** *(see [`docs/BENCHMARK_REPORT.md`](BENCHMARK_REPORT.md), [`docs/SAFETY_ENVELOPE_PROPOSITION.md`](SAFETY_ENVELOPE_PROPOSITION.md), and Addendum D of `NRDA_FA_Unabridged_Monograph.pdf`)*

---

## Page 1 — Quick-Reference Catalog: Every Algorithm, Technology & Paper

### A. Complete Algorithm Inventory

| Layer | Algorithm / Protocol | Core Purpose in NRDA-FA | Primary File & Lines |
|---|---|---|---|
| **L5 Routing** | **Directed Lane-Graph `A*` with Live Congestion Guidance** | Finds shortest time-weighted paths over 923 directed move edges using live peer occupancy, stopped-queue pressure, EWMA congestion learning, and zone rules. | `core/nrda_fleet/lane_graph.py` (1,088 LOC), `agent.py:780` (`_cost_fn`) |
| **L4 Allocation** | **CBBA (Consensus-Based Bundle Algorithm)** | Decentralized task auctions among 20 AMRs with marginal-gain bidding, consensus conflict resolution, and peer-purge re-auctioning on silent/failed robots. | `core/nrda_fleet/cbba.py` (508 LOC), `allocation.py` (239 LOC) |
| **L4 Authority** | **Task Ownership Authority + Station/Pack Admission Control** | Prevents split-brain task claims and caps dead-end station congestion (`station_wip = 4`, combined `pack_zone_cap = 2` across `packing_induct_1/2/3`). | `core/nrda_fleet/ownership.py`, `agent.py:564` (`_station_has_room`) |
| **L3 Planning** | **Continuous-Time SIPP (Safe Interval Path Planning)** | Schedules velocity profiles across safe time intervals along lane geometry without discrete time-step discretization. | `core/visison/intervals.py`, `core/nrda_fleet/scheduler.py:142` (`plan`) |
| **L3 Reservations** | **Owner-Authoritative Space-Time Claims** | Each robot publishes its own 8.0 s rolling claim snapshot (`ClaimMsg`). Every replica computes the exact same winner deterministically with zero negotiation round-trips. | `core/nrda_fleet/claims.py:94` (`on_msg`), `claims.py:134` (`_wins`) |
| **L3 Flow Control** | **Green-Wave Approach Speed Scaling** | For short delays (`0.1 < wait_for ≤ 4.0 s`) with `≥ 1.5 m` approach distance, modulates `v_max` (`0.35 × v_cruise ≤ v_green < v_cruise`) to glide into the safe interval instead of braking to zero. | `core/nrda_fleet/scheduler.py:419` (`_scale_approach_speed`) |
| **L3 Yielding** | **Decentralized PIBT-TP (Priority Inheritance + Temporary Priorities)** | Gives robots exiting dead-ends/reverse bays `+10` temporary override priority and propagates urgency through reverse `waiting_for` chains (depth ≤ 4, cycle-safe BFS). | `core/nrda_fleet/claims.py:164`, `agent.py:1880` (`_effective_priority`) |
| **L3 Proactive MAPF** | **PC-RHCR (Peer-Claim Windowed Replanner)** *(renamed from `GD-RHCR`, citing DeWeese, Li & Qu `arXiv:2608.17928`, 2026)* | Forms transitive overlapping conflict groups (`2–5` AMRs) over a `10.0 s` rolling horizon; lowest `id_key` runs windowed Prioritized Planning **while moving** and broadcasts `pass`/`yield`/`reroute` via `AlertMsg("gd_rhcr")`. | `core/nrda_fleet/pc_rhcr.py` (`gd_rhcr.py` shim), `agent.py:2011` (`_gd_rhcr_tick`) |
| **L2 Local Maneuvre** | **Dynamic Lane-Frame Bypass (`visison`)** | Swings around unmapped obstacles or stopped peers using oncoming lanes when clear; bounded by `HOLD_MAX = 8.0 s`, `STALL_MAX = 8.0 s`, `MANOEUVRE_MAX = 60.0 s`, with `15 s` L2 retry cooldown and cell forbid on expiry. | `core/nrda_fleet/bypass.py:46–48`, `bypass.py:207` (`tick`), `core/visison/planner.py` (638 LOC) |
| **L2b Evasion** | **Chain-Reverse Standoff Resolution** | Requests blocking robots in an adjacent lane to chain-reverse when a bypassing robot is stranded between lanes. | `core/nrda_fleet/standoff.py` (232 LOC), `core/visison/standoff.py` (1,084 LOC) |
| **Deadlock Recovery** | **WFG Cycle Detection + DRP (D1–D6) + Anti-Relapse Tokens** | Tarjan/witness cycle detection on gossiped `waiting_for` edges; classifies deadlocks into 6 geometric types (`D1–D6`), runs 3 escalating rungs (`20 s` each), issues `15 s` anti-relapse tokens, and attempts autonomous backoff/reroute on rung 4 (`drp_escalated`). | `core/nrda_fleet/waitgraph.py` (158 LOC), `deadlock.py` (426 LOC), `agent.py:1697` (`_drp_timeout`), `agent.py:1732` (`_drp_on_plan`) |
| **L1 Avoidance** | **ORCA-DD (Optimal Reciprocal Collision Avoidance — Differential Drive)** | Continuous local velocity obstacle solver adapted to non-holonomic differential-drive kinematics. | `core/visison/orca.py` (326 LOC) |
| **L1 Risk** | **Probabilistic Collision & Deadlock Risk Models** | Projects robot pairs within `6 m` over `3 s` ($\Phi(-m/\sigma)$) for early braking; computes deadlock probability from wait duration & chain length. | `core/visison/emergency.py` (310 LOC), `metrics.py` (458 LOC) |
| **L1 Arbitration** | **Priority Motion Arbiter** | Single motor-command writer enforcing strict hierarchy: `OPERATOR (E-stop/Pause) > SAFETY > RISK > BYPASS > SCHEDULED`. | `core/visison/arbiter.py` (231 LOC) |
| **L1 Safety** | **Lidar Safety Supervisor (Hard Stop, Protective Field, Rotation & Arc Guards)** | Raw-lidar veto using physical OBB footprints, creeping-motion threshold `1e-4 m/s`, off-center corner brake (`gap ≤ base`), rotation tail-swing guard, and arc guard. | `core/nrda_fleet/safety.py:76` (`SafetySupervisor`) |
| **L1 Perception** | **Euclidean Clustering + Object Tracker + Raycast Visibility** | Drops ego footprint returns, subtracts static map, clusters dynamic points (`gap = 0.3 m`), masks peers (`pad = 1.2 m`), tracks locally at 5 scans (`0.5 s`), broadcasts globally at 15 scans (`1.5 s`), clears with raycast visibility, and expires unseen `lidar:*` locally at `60 s`. | `core/nrda_fleet/perception.py` (106 LOC), `raycast.py` (80 LOC), `agent.py:2027` (`_register_obstacles`) |
| **Ground Truth** | **Independent SAT OBB + Contact Safety Monitor** | Completely independent of agents: Separating-Axis Theorem (SAT) overlap checks + Gazebo chassis contact sensors + near-miss gap derivative + 2 s deduplication → SQLite `~/.nrda/events.db`. | `core/nrda_fleet/safety_monitor.py` (113 LOC), `core/visison/geometry.py` (124 LOC) |

### B. Technology Stack

| Category | Technologies Used |
|---|---|
| **Robotics Middleware** | **ROS 2 Jazzy Jalisco** (`rclpy`, `ament_python`, `tf2_msgs`, `sensor_msgs`, `nav_msgs`, `geometry_msgs`, `nrda_msgs`) |
| **Physics Simulation** | **Gazebo Harmonic** (`ros_gz_bridge`, `ros_gz_interfaces` chassis contact sensors, IMU, odometry, pose ground truth) + **RViz 2** |
| **Core Runtime** | **Python 3.12** (12,958+ LOC ROS-free `core/nrda_fleet` + `core/visison`), **NumPy** |
| **2D Fast Simulator** | Custom deterministic discrete-event/continuous-time `Sim2D` (`core/nrda_fleet/sim2d.py`, 281 LOC) with configurable lidar beams, latency, lossy comms (`CommProfile`), and dynamic blockages |
| **Web Operations Console** | Zero-build **HTML5 / CSS3 / Vanilla ES2022 JS**, inline **SVG** live floor map & charts, **Server-Sent Events (SSE)** at 4 Hz with snapshot fallback, **Space Grotesk + Inter** typography, dark/light themes, GPU-composited micro-interactions |
| **Persistence & Audit** | **SQLite** (`~/.nrda/events.db`), JSON scenario benchmark archives under `audit/`, Markdown remediation logs |
| **Testing & Tooling** | **pytest** (core + ROS 2), **colcon** (`nrda_msgs`, `nrda_fleet_ros`, `nrds_warehouse_sim`), **Node.js** syntax checks, shell orchestration (`./nrda.sh`) |

### C. Research Papers & Foundational References

1. **Choi, H.-L., Brunet, L., & How, J. P. (2009).** *"Consensus-Based Decentralized Auctions for Robust Task Allocation."* IEEE Transactions on Robotics (T-RO), 25(4), 912–926. → Basis for **L4 CBBA** (`cbba.py`).
2. **van den Berg, J., Guy, S. J., Lin, M., & Manocha, D. (2011).** *"Reciprocal n-Body Collision Avoidance."* Robotics Research (ORCA). → Basis for **L1 ORCA-DD** (`visison/orca.py`).
3. **Alonso-Mora, J., Breitenmoser, A., Rufli, M., Beardsley, P., & Siegwart, R. (2013).** *"Optimal Reciprocal Collision Avoidance for Multiple Non-Holonomic Robots."* DARS. → Differential-drive adaptation of ORCA.
4. **Phillips, M., & Likhachev, M. (2011).** *"SIPP: Safe Interval Path Planning for Dynamic Environments."* IEEE ICRA. → Basis for **L3 continuous-time safe intervals** (`visison/intervals.py`, `scheduler.py`).
5. **Li, J., Tinka, A., Kiesel, S., Durham, J. W., Kumar, T. K. S., & Koenig, S. (2021).** *"Lifelong Multi-Agent Path Finding in Large-Scale Warehouses."* AAAI. → **RHCR (Rolling-Horizon Collision Resolution)**.
6. **Rolling-Horizon Collision Resolution (RHCR) & Group Decentralized RHCR.** Li et al. (AAAI 2021) for windowed replanning; DeWeese, Li & Qu (`arXiv:2608.17928`, Aug 2026) coined *GD-RHCR* with a formal LI-MDP duality proof. Our **PC-RHCR** (`core/nrda_fleet/pc_rhcr.py`) is a lightweight ROS 2 / DDS claim-overlap adaptation renamed to avoid colliding with GD-RHCR.
7. **Okumura, K., Machida, M., Défago, X., & Tamura, Y. (2019/2022).** *"Priority Inheritance with Backtracking for Iterative Multi-Agent Path Finding."* IJCAI / Artificial Intelligence. → Basis for **PIBT**.
8. **PIBT-TP (Temporary Priorities for Dead-Ends) literature.** Extends PIBT completeness beyond biconnected graphs into tree-shaped warehouse bays/stations. → Basis for **Phase G2** (`claims.py`, `agent.py:_effective_priority`).
9. **League of Robot Runners (2024–2025) — Online Guidance Graphs & Traffic Flow.** Live congestion-aware edge weighting on directed warehouse graphs. → Basis for **Phase F1** (`agent.py:_cost_fn`).
10. **Hönig, W., et al. (2019).** *"Persistent and Robust Execution of MAPF Schedules in Warehouses."* IEEE RA-L. → **Action Dependency Graph (ADG)** principles mirrored in owner-authoritative precedence & crossing clearance.
11. **Hart, P. E., Nilsson, N. J., & Raphael, B. (1968).** *"A Formal Basis for the Heuristic Determination of Minimum Cost Paths."* IEEE TSSC. → **`A*`** search on `LaneGraph`.
12. **Separating Axis Theorem (Gottschalk et al., 1996, OBBTree).** Exact oriented bounding-box overlap test. → **`visison/geometry.py` & `safety_monitor.py`**.

---

## Page 2 — Problem Statement & Why Decentralized Architecture

### 2.1 The Problem Statement
Automated fulfillment warehouses must coordinate **dozens of Autonomous Mobile Robots (AMRs)** continuously picking, transporting, dropping off, parking, and charging across a shared layout containing:
- **Narrow two-lane aisles** and **118 intersections** (including adjacent crossings with shared cells),
- **Dead-end pockets** (`REST_W*`, `charger_*`, `P01–P14`, and the tight 5 m × 7 m `pack 1/2/3` drop-off corner),
- **Unmapped dynamic obstacles** (dropped pallets, failed robots, sensor occlusion),
- **Asynchronous execution** (wheel slip, varying acceleration, ~0.1 s ROS/Gazebo bridge latency, dropped packets),
- **Continuous lifelong task arrivals** (not one-shot start→goal planning).

A naive centralized planner creates a **single point of failure**, scales poorly under real-time replanning latency, and becomes brittle when packets drop or a robot deviates physically from its scheduled pose. Conversely, a naive reactive robot (just driving toward its goal with lidar braking) causes **gridlock, head-on standoffs, and cascading aisle queues**.

### 2.2 Why Decentralized Architecture?
NRDA-FA adopts a **strictly decentralized edge-agent architecture** where **every AMR runs an identical, autonomous `EdgeAgent` node** with:
1. **Zero central dispatcher & zero single point of failure:** If one robot loses power, stalls, or disconnects, the remaining 19 AMRs detect silence after `peer_timeout = 3.0 s`, purge its auctioned tasks, keep its last body footprint blocked as a static obstacle, and continue operating.
2. **Deterministic replica agreement (no consensus stalls):** Claim precedence, DRP leader election, and PC-RHCR group leadership are all computed deterministically from replicated state (`owner-authoritative snapshots` + `id_key`). Every robot reaches the **same verdict** without multi-round locking protocols.
3. **Sub-50 ms onboard replanning:** Each AMR plans only its own `8.0 s` rolling window (`4 Hz` moving, `1 Hz` idle) and tiny `2–5` robot conflict groups — achieving `plan_ms_p95 < 32 ms` in Phase G benchmarks.
4. **Hard physical safety independence:** Motor commands are gated locally by raw lidar (`SafetySupervisor` + `ORCA-DD` + `MotionArbiter`), completely independent of network health or peer honesty.
5. **Honest independent auditing:** A separate `SafetyMonitor` reads Gazebo ground truth (`/nrda/ground_truth`) and chassis contact sensors directly — agents cannot hide or under-report their own collisions.

---

## 3. System Architecture & End-to-End Integration

```mermaid
flowchart TB
  subgraph OP["Operator Layer"]
    UI["NRDA Fleet OS Web Console<br/>(HTML/CSS/JS + SVG + SSE 4 Hz)"]
    GW["gateway_node.py<br/>(HTTP /api/* + SSE + Task Injector)"]
  end

  subgraph BUS["Decentralized Peer Bus (ROS 2 Topics / SimBus)"]
    T1["/fleet/state (10 Hz heartbeat)"]
    T2["/fleet/claims (4 Hz + on-change snapshots)"]
    T3["/fleet/bids (CBBA auctions)"]
    T4["/fleet/alerts (obstacles, DRP, PC-RHCR, ownership)"]
    T5["/fleet/tasks & /fleet/control"]
  end

  subgraph AMR["Per-Robot EdgeAgent (×20 independent instances)"]
    L5["L5: LaneGraph A* + Live Congestion Cost"]
    L4["L4: CBBA Allocator + Pack/Station Admission"]
    L3["L3: SIPP Scheduler + Claims + Green-Wave<br/>+ PIBT-TP + PC-RHCR (10 s groups)"]
    DRP["DRP: WFG Cycle Detector + D1–D6 + Autonomous Rung 4"]
    L2["L2 / L2b: Visison Bypass + Standoff Chain-Reverse"]
    L1["L1: Perception + Risk + ORCA-DD + SafetySupervisor"]
    ARB["MotionArbiter (Single Motor Writer)"]
  end

  subgraph SIM["Simulation / Hardware Abstraction"]
    GZ["Gazebo Harmonic / Sim2D"]
    MON["Independent SafetyMonitor<br/>(SAT OBB + Contact Sensors → SQLite)"]
  end

  UI <--> GW
  GW <--> T5
  GW <--> T1
  GW <--> T4
  AMR <--> BUS
  L5 --> L3
  L4 --> L5
  L3 <--> DRP
  L3 --> L2
  L3 --> ARB
  L2 --> ARB
  L1 --> ARB
  ARB -->|"cmd_vel"| GZ
  GZ -->|"odom, lidar, IMU, contacts"| L1
  GZ -->|"ground_truth + contacts"| MON
  MON --> GW
```

### 3.1 Single Control-Tick Execution Flow

```mermaid
sequenceDiagram
  participant S as Sensors / Gazebo
  participant A as EdgeAgent
  participant B as Peer Bus
  participant M as MotionArbiter

  S->>A: Pose/Odom + Lidar scan (latency compensated)
  A->>A: L1 _perceive(): drop ego, subtract static map, cluster
  A->>A: _register_obstacles(): local at 5 scans, broadcast at 15 scans
  opt Plan tick (4 Hz moving / 1 Hz idle)
    A->>A: L5 _cost_fn(): live peer density + queue penalties + EWMA
    A->>A: L3 Scheduler.plan(): SIPP + green-wave + PIBT-TP claims
    A->>B: Publish ClaimMsg snapshot (owner-authoritative)
    A->>A: DRP _drp_tick(): detect cycles / stalled chains / auto-recover
    A->>A: PC-RHCR _gd_rhcr_tick() (1 Hz): local group 2–5 AMRs
    opt Conflict needs proactive action
      A->>B: Broadcast AlertMsg("gd_rhcr", RHCRPlan)
    end
  end
  opt Bid tick (2 Hz)
    A->>A: L4 Allocator + _station_has_room() (pack_zone_cap=2)
    A->>B: Publish BidMsg (CBBA consensus)
  end
  A->>M: Request velocity (SCHEDULED / BYPASS / RISK / SAFETY / OPERATOR)
  M->>S: Final vetoed (v, ω) command
```

### 3.2 Repository & Package Structure

| Path | Role | Key Size / Contents |
|---|---|---|
| `core/nrda_fleet/` | ROS-free fleet autonomy engine | 31 modules: `agent.py`, `lane_graph.py`, `cbba.py`, `scheduler.py`, `metrics.py`, `deadlock.py`, `bypass.py`, `claims.py`, `pc_rhcr.py` (`gd_rhcr.py` shim), `safety.py`, etc. |
| `core/visison/` | Local geometry, bypass, ORCA-DD, risk, arbiter | 14 modules (~3,550 LOC): `standoff.py` (1,084), `planner.py` (638), `controller.py` (378), `orca.py` (326), `emergency.py` (310), `motion_models.py` (292), `arbiter.py` (231), `geometry.py` (124), etc. |
| `ros2_ws/src/nrda_msgs/` | Custom ROS 2 IDL messages | `RobotState`, `Claim`, `Bid`, `Task`, `TaskEvent`, `Alert`, `Control`, `SafetyEvent`, `ObstacleList` |
| `ros2_ws/src/nrda_fleet_ros/` | ROS 2 nodes + Web Console | `edge_agent_node.py`, `gateway_node.py`, `safety_monitor_node.py`, `lidar_emulator_node.py`, `web/{index.html,style.css,app.js}` |
| `ros2_ws/src/nrds_warehouse_sim/` | Gazebo world, AMR SDF, launch files, config | `config/floor_boxes.yaml` (test props disabled), `launch/fleet_utils.py`, warehouse geometry |
| `benchmarks/` | Headless multi-seed benchmark harness | `run_scenarios.py` (`--beams`, `--latency`, `--realistic`), `report.py` |
| `core/tests/` | Comprehensive unit & integration test suite | **457 tests (34 files)** covering safety, collision regressions, v4 upgrades (`PC-RHCR`, `latency_dedup`, asymmetric crossing-brake latch, `undock` grace), deadlock escapes, claims, deadlocks, bypass, phantom obstacles, CBBA, PIBT-TP, admission control |
| `audit/` | Immutable historical benchmark archives | `2026-12-26/bench_raw/`, `phase-1-bench/`, `phase-2-bench/`, `phase-F1-bench/`, `phase-F2-bench/`, `phase-F3-bench/`, `phase-G-bench/` |

---

## 4. Deep Dive: Subsystems, Implementation & Exact Parameters

### 4.1 L5 — Directed Lane Graph & Live Congestion Guidance
- **Graph (`core/nrda_fleet/lane_graph.py`):** Encodes the warehouse as directed highway/cross-aisle lanes (`923` move edges, avg edge cost `1.42 s`, `118` intersections, reverse-approach bays for `REST_W*`, `charger_*`, `P01–P14`, and `packing_induct_1/2/3`).
- **Live Congestion Cost (`agent.py:780`, `_cost_fn()`):** Added in Phase F1 (`AgentConfig.live_congestion = True`). Once per replan, scans live peers:
  - Stopped waiting peer adds `+6.0 s` penalty to edges along its lane stretch (`+3.0 s` if stopped non-waiting).
  - Moving peer claiming ahead adds `+1.0 s` per peer (capped at `+8.0 s`).
  - Zero extra radio traffic — reuses already-gossiped `/fleet/state` and `/fleet/claims`.
- **Moving-Approach Reroute (`agent.py:1324`):** If still moving and `plan.waits[0]` lies `≤ 8.0 m` ahead behind a stopped, waiting peer (`4.0 s` cooldown), reroutes onto an alternate aisle before stopping nose-to-tail.

### 4.2 L4 — CBBA Task Allocation, Ownership & Admission Control
- **CBBA (`core/nrda_fleet/cbba.py`, `allocation.py`):** Robots exchange bids every `0.5 s`. Each computes marginal distance/priority gain using precomputed `StationDistances`. If a peer stops reporting for `> 2 × peer_timeout (6.0 s)`, `purge_peer()` frees its uncompleted tasks for re-auctioning.
- **Admission Control (`agent.py:564`, `_station_has_room()`):**
  - `station_wip = 4` per individual station (1 served + 3 queued).
  - **`pack_zone_cap = 2`** (Phase G1) across **all three `packing_induct_1/2/3` stations combined** — because they share one tight 5 m × 7 m corner, capping the entire zone prevents the 9-robot cul-de-sac pileups observed live. Already-carrying `to_drop` robots are never blocked.

### 4.3 L3 — Space-Time Claims, SIPP, Green-Wave, PIBT-TP & PC-RHCR
- **Owner-Authoritative Claims (`core/nrda_fleet/claims.py`):**
  - Rolling window: `window = 8.0 s`, confirm delay `confirm = 0.3 s` (skipped when no live peer is within `4 m`).
  - Deterministic precedence (`_wins`, `claims.py:134`):
    1. DRP anti-relapse token (`15 s`).
    2. Physical body occupancy (`mine.res in self.occupied`).
    3. Crossing-core exit precedence (robot physically inside crossing clears it first).
    4. Mutual body-wait tie-break (`waiting_on_me`).
    5. **PIBT-TP effective priority** (Phase G2, `claims.py:164` & `agent.py:1880`): exiting reverse-approach bays/stations adds `+10` temporary priority; blockers inherit urgency over reverse `waiting_for` chains (max depth `4`, cycle-safe BFS).
    6. Claim stamp bucket (`0.05 s`), base priority, then lowest `id_key`.
- **In-Place Rotation Margin (`scheduler.py:238`, `_cover_at()`):** Uses `0.02 m` physical margin for `rotate` primitives (fixing phantom adjacent-lane overlap from the old `0.10 m` forward-travel pad).
- **Green-Wave Speed Scaling (`scheduler.py:419`, `_scale_approach_speed()`):** Added in Phase F3 (`green_wave = True`). For `0.1 < wait_for ≤ 4.0 s` and `u_hold ≥ 1.5 m`, scales approach speed to `v_green` instead of braking to zero and inserting `Leg("wait")`.
- **PC-RHCR (`core/nrda_fleet/pc_rhcr.py`, `agent.py:2011`):** Added in Phase G3 and renamed from `GD-RHCR` in `paper-v4-upgrades` (`gd_rhcr = True`, ticks at `1 Hz` when moving with active claims and no active DRP plan; citing DeWeese, Li & Qu `arXiv:2608.17928`, Aug 2026).
  - Builds transitive space-time overlap groups (`2–5` AMRs) over `HORIZON_S = 10.0 s`.
  - Elects leader deterministically (`min id_key`).
  - Runs windowed Prioritized Planning ranking by `(exiting_deadend, loaded_to_drop, wait_age, priority, id_key)`.
  - Broadcasts `AlertMsg("gd_rhcr", ...)` with `pass`, short `yield` (`≤ 4.0 s`), or proactive `reroute` (`> 4.0 s` delay) hints **while robots are still moving**.

### 4.4 L2 / L2b — Visison Local Bypass & Standoff Chain-Reverse
- **Bypass (`core/nrda_fleet/bypass.py`):** Invoked when an unmapped obstacle or stopped peer blocks the lane (`bypass_trigger = 2.5 s`).
- **Hard Deadlines (`bypass.py:46–48`):** `HOLD_MAX = 8.0 s` (tightened from `30.0 s` in Live Follow-Up #5), `STALL_MAX = 8.0 s` (tightened from `12.0 s`), `MANOEUVRE_MAX = 60.0 s`.
- **Anti-Loop Cooldown (`bypass.py:216–226`):** On expiry, clears `book.extra`, sets `a._l2_retry = t + 15.0`, forbids `plan.waits[0].res`, and hands rerouting to L3 — preventing infinite `bypass=holding` re-entry loops.
- **Standoff (`standoff.py`):** If stopped between lanes during a bypass, requests chain-reversing of blocking peers to clear the swing-back corridor.

### 4.5 DRP — Deadlock Recovery Protocol (D1–D6) & Autonomous Escalation
- **Detection (`waitgraph.py` + `deadlock.py`):** Builds directed Wait-For Graph from gossiped `waiting_for` lists; requires cycle persistence `deadlock_persist = 4.0 s`.
- **Classification:** Six geometric deadlock archetypes (`D1`–`D6`), including opposite-lane standoffs (`D2`), crossing cycles (`D3`), and multi-robot trapped pockets (`D6`).
- **Escalation & Autonomous Recovery (`agent.py:1697`):**
  - Rung 1 (type rule) → Rung 2 (`D6` rule) → Rung 3 (reroute lowest-precedence movable member), `RUNG_S = 20.0 s` each.
  - **Rung 4 (Live Follow-Up #2):** Emits `drp_escalated` for honest telemetry, shortens cooldown (`60 s → 20 s`), clears claims/bypass, and autonomously attempts `_back_off(t, 0.8)` (or forbids contested cells + `_reroute(...)`) instead of freezing forever for an operator.
- **Rotation-Guard & Obstacle Backoff (`agent.py:1352, 1536, 1732`):**
  - Whenever `self._last_safety_reason == "rotation guard"` blocks a DRP reroute or no-progress recovery, backs off `0.8 m` first to clear the corner.
  - When an unbypassable obstacle holds `until = inf` for `≥ 3.0 s` (preserving L2's grace window), attempts `_back_off(t, 1.0)` (`15 s` cooldown), forbids the resource, and reroutes.
- **Doorway Gating Reset (`agent.py:1097`):** Resets `self._queue_key = None` whenever `gates` clears so stale truncated exit-gate legs are never kept across ticks.

### 4.6 L1 — Safety, Perception & Collision Recovery
- **SafetySupervisor (`core/nrda_fleet/safety.py:76`):** Checks raw lidar points directly against physical OBB footprint. Phase 1 lowered creeping-motion threshold `0.02 → 1e-4 m/s` and added off-center corner braking (`not docking and gap <= base`).
- **Perception (`agent.py:2027`):** Drops ego footprint returns, subtracts `static_map`, clusters dynamic returns (`gap = 0.3 m`), masks peers (`pad = 1.2 m`), confirms locally at 5 scans (`0.5 s`), broadcasts fleet-wide at **15 scans (`1.5 s`)**, raycast-verifies clears (`_can_see`), and expires unseen `lidar:*` locally after **`60 s`**.
- **Collision Auto-Recovery (`agent.py:1832`):** On safety-monitor pause, checks lidar clearance (rear first), moves `0.4 m` clear, drops nearby self-reported `lidar:{rid}:*` obstacles (`≤ 1.2 m`), broadcasts `obstacle_cleared`, and resumes.

---

## 5. What Was Adopted vs. What We Built New

| Component | Adopted From | What NRDA-FA Built New / Modified |
|---|---|---|
| **Task Allocation** | CBBA (Choi et al., 2009) | Combined `pack_zone_cap = 2` admission control across `packing_induct_1/2/3`, peer-purge recovery, and `TaskAuthority` ownership tokens. |
| **Path Planning** | `A*` + Online Guidance Graphs | Zero-radio-cost live peer density & stopped-queue penalties in `_cost_fn()`, moving-approach rerouting (`≤ 8.0 m`). |
| **Time Scheduling** | SIPP (Phillips & Likhachev, 2011) | Continuous-time `Scheduler._cover_at()` (`0.02 m` rotate margin), **green-wave speed scaling** (`_scale_approach_speed`), owner-authoritative rolling claims. |
| **Conflict Resolution** | RHCR / GD-RHCR + PIBT / PIBT-TP | Lightweight Python **PC-RHCR** (`pc_rhcr.py`; `gd_rhcr.py` shim) using transitive `2–5` AMR groups over `AlertMsg("gd_rhcr")` + bounded cycle-safe **PIBT-TP** hook inside `ClaimBook._wins()`. |
| **Local Avoidance** | ORCA-DD (van den Berg / Alonso-Mora) | `visison` dynamic lane-frame bypass with hard deadlines (`HOLD_MAX = 8 s`), anti-loop `_l2_retry` cooldown, and `standoff` chain-reverse. |
| **Deadlock Handling** | Classic Wait-For Graph | Geometric `D1–D6` DRP classifier, `15 s` anti-relapse tokens, autonomous rung-4 backoff/reroute, `rotation guard` corner escape. |
| **Safety & Truth** | SAT OBB (Gottschalk, 1996) | Independent Gazebo ground-truth + contact-sensor `SafetyMonitor` writing SQLite audit trail; creeping-motion & corner-gap brake fixes. |
| **Operations UI** | Modern fleet-console patterns | Zero-build **NRDA Fleet OS** web console with incident focus mode, inline `Focus`/`Pause`/`Resume` recovery buttons, zoom/follow, live marker status badges, collapsible Heartbeat & rail. |

---

## 6. Visual Gallery (Simulation, RViz & Console)

| Gazebo Harmonic (20 AMRs in NRDS Warehouse) | RViz 2 (Lidar, Paths & TF Frames) | NRDA Fleet OS Web Console |
|---|---|---|
| ![Gazebo Warehouse Simulation](images/gazebo.png) | ![RViz 2 Live Visualization](images/rviz.png) | ![Fleet OS Console](images/console.png) |

> Live console is served at `http://localhost:8080` directly from symlinked `ros2_ws/src/nrda_fleet_ros/web/{index.html,style.css,app.js}`. Refreshing reflects UI edits immediately with no rebuild required.

---

## 7. Verification, Test Suite & Complete Benchmark Comparisons

### 7.1 Automated Test Suite (Frozen Release)
- **Core Python (`PYTHONPATH=core python3 -m pytest core/tests -q --tb=short`):** **457 / 457 passed** (34 files)
  - Includes regression tests for creeping-motion safety (`test_safety_arc_field.py`), rotate-pad physical margin & DRP backoff preservation (`test_deadlock.py`), `rotation guard` escape, `until=inf` obstacle backoff/reroute, `_collision_recover` phantom cleanup, autonomous DRP rung-4 recovery, phantom-obstacle peer/broadcast filtering (`test_phantom_obstacles.py`, **30/30**), bypass deadlines (`test_bypass_deadline.py`), Phase G (`test_gd_rhcr.py`, **8/8**), and paper-v4 upgrades (`test_v4_upgrades.py`, **5/5**).
- **ROS 2 Jazzy (`ros2_ws/src/nrda_fleet_ros/test/test_*.py`):** **8 passed, 2 skipped**.
- **Web Console:** `node --check web/app.js` passed; **0 / 71 missing DOM IDs** between `app.js` and `index.html`.

### 7.2 Cross-Phase Benchmark Comparison (Exact Aggregated Means, 3 Seeds Each)

All numbers below are computed directly from raw JSON files in `audit/`:

| Stage | Scenario | Thru (/h) | Wait (s) | Moving % | Escalated | Coll (RR) | Near | Max p95 (ms) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| **Baseline** (`2026-12-26/bench_raw`) | `S1_nominal` | 212.0 | 3,283.5 | 35.1% | 5 | 0 (0) | 0 | 55.2 |
| | `S2_blockages` | 172.0 | 4,056.2 | 30.1% | 5 | 2 (0) | 0 | 62.0 |
| | `S3_busy` | 272.0 | 3,642.1 | 46.9% | 4 | 0 (0) | 0 | 39.5 |
| | `S4_lossy_comms` | 238.0 | 2,404.0 | 45.2% | 0 | 0 (0) | 0 | 44.3 |
| | `S5_robot_failure` | 172.0 | 3,621.1 | 27.4% | 3 | 1 (**1**) | 4 | 41.8 |
| | `S6_density_10` | 132.0 | 2,064.8 | 43.7% | 5 | 0 (0) | 0 | 16.9 |
| **Phase 2** (`phase-2-bench`) | `S1_nominal` | 258.0 | 2,283.5 | 40.7% | 1 | 0 (0) | 0 | 42.2 |
| | `S2_blockages` | 230.0 | 2,837.2 | 37.1% | 0 | 2 (0) | 0 | 32.2 |
| | `S3_busy` | 214.0 | 5,034.8 | 35.5% | 3 | 0 (0) | 0 | 30.5 |
| | `S4_lossy_comms` | 194.0 | 3,167.8 | 39.2% | 2 | 0 (0) | 0 | 31.9 |
| | `S5_robot_failure` | 110.0 | 4,556.5 | 20.1% | 8 | 0 (0) | 0 | 19.8 |
| | `S6_density_10` | 200.1 | 908.6 | 62.7% | 3 | 0 (0) | 0 | 6.9 |
| **Phase F1** (`phase-F1-bench`) | `S1_nominal` | 222.0 | 2,594.5 | 40.3% | 2 | 0 (0) | 0 | 40.4 |
| | `S2_blockages` | 206.0 | 2,817.5 | 37.5% | 7 | 0 (0) | 0 | 47.7 |
| | `S3_busy` | **300.0** | 2,812.7 | 54.4% | **0** | 0 (0) | 0 | 47.0 |
| | `S4_lossy_comms` | 172.0 | 3,016.1 | 39.9% | 6 | 0 (0) | 0 | 43.7 |
| | `S5_robot_failure` | 162.0 | 3,305.9 | 30.3% | 6 | 0 (0) | 0 | 34.6 |
| | `S6_density_10` | 186.0 | 827.7 | 60.0% | 1 | 2 (0) | 0 | 11.6 |
| **Phase F2 *(REVERTED)*** | `S1_nominal` | 108.0 | 5,599.2 | 21.8% | 22 | 0 (0) | 0 | 61.8 |
| *(Atomic crossing tokens)* | `S3_busy` | 92.0 | 7,314.9 | 21.1% | 16 | 0 (0) | 1 | 48.9 |
| | `S6_density_10` | 88.0 | 2,936.0 | 32.2% | 13 | 0 (0) | 0 | 49.3 |
| **Phase F3** (`phase-F3-bench`) | `S1_nominal` | 230.0 | 2,296.1 | 41.2% | 3 | 1 (0) | 0 | 61.3 |
| *(F1 + Green-Wave)* | `S2_blockages` | **272.0** | 1,812.5 | 44.3% | 1 | 0 (0) | 1 | 43.7 |
| | `S3_busy` | 238.1 | 3,564.9 | 46.4% | 3 | 0 (0) | 0 | 38.2 |
| | `S4_lossy_comms` | 216.0 | 2,173.0 | 45.0% | 2 | 1 (0) | 0 | 42.9 |
| | `S5_robot_failure` | **186.0** | 2,965.7 | 33.6% | 3 | 0 (0) | 0 | 39.3 |
| | `S6_density_10` | 226.0 | **293.7** | **69.9%** | 1 | 1 (0) | 0 | 14.4 |
| **Phase G *(FROZEN)*** | `S1_nominal` | **232.0** | **617.1 (-73%)** | 33.4% | **1** | 1 (0) | 0 | **27.2** |
| *(G1+G2+G3)* | `S3_busy` | 210.0 | **3,080.0 (-14%)** | 34.7% | **1** | **0 (0)** | 0 | **31.6** |
| | `S6_density_10` | 184.0 | 507.8 | 56.7% | **1** | **0 (0)** | 0 | **23.8** |

### 7.3 Visual Trend — `S1_nominal` Wait Time & Deadlock Escalations

```mermaid
xychart-beta
  title "S1_nominal Mean Wait Time (seconds) — Lower is Better"
  x-axis ["Baseline", "Phase 2", "Phase F1", "Phase F2 (rev)", "Phase F3", "Phase G"]
  y-axis "Wait time (s)" 0 --> 6000
  bar [3283.5, 2283.5, 2594.5, 5599.2, 2296.1, 617.1]
```

```mermaid
xychart-beta
  title "S1+S3+S6 Total Escalated Deadlocks (9 runs) — Lower is Better"
  x-axis ["Baseline", "Phase 2", "Phase F1", "Phase F2 (rev)", "Phase F3", "Phase G"]
  y-axis "drp_escalated count" 0 --> 55
  bar [14, 7, 3, 51, 7, 3]
```

> **Live Gazebo Milestone (before disabling static test props):** `Shift 14:22` · **`60 delivered`** · **`0` collisions** · **`0` near misses** · **`3/3` deadlocks solved (100%)** · **`20/20` reporting**.

---

## 8. Challenges, Failures, Regressions & Honest Trade-Offs

This chapter documents **every significant failure, dead end, and reverted experiment** encountered during engineering — nothing is swept under the rug.

| # | Failure / Challenge | Root Cause | Outcome / Fix |
|---|---|---|---|
| **1** | **Real Robot–Robot Collision (`S5_robot_failure` s1, Baseline)** | Creeping speed threshold (`0.02 m/s`) missed slow drift into hard stop; protective field failed to brake off-center corner contacts within `base` gap. | Lowered threshold to `1e-4 m/s` and added `(not docking and gap <= base)` in `safety.py`. **0 RR collisions across all 60+ subsequent benchmark runs.** |
| **2** | **Phantom Adjacent-Lane Conflicts During In-Place Turns** | `Scheduler` applied the `0.10 m` forward travel pad to in-place `rotate` primitives, falsely claiming opposite lanes (`H3/A[35]`). | Extracted `_cover_at()` using `0.02 m` physical margin for rotations in both `_occupancy()` and `_authority()` (`scheduler.py:238`). |
| **3** | **Speculative `padded_zone` Fallback in `deadlock.py` *(REVERTED)*** | Enlarging DRP frozen boxes made `S6_density_10` worse (escalations `0→3`, collisions `0→1`, timeouts `13→19`). | **Immediately reverted** and logged honestly. |
| **4** | **Phase F2 Atomic Crossing-Core Tokens *(REVERTED)*** | Locking `("X:<name>", 0)` gave `0` collisions on 18/18 runs but **collapsed throughput ~55%** (e.g. `S1` `230 → 108/h`, `escalated` `7 → 51`) by blocking non-conflicting opposite-lane traffic (`H2/A` vs `H2/B`). | **Cleanly reverted** from `lane_graph.py`, `scheduler.py`, `agent.py`, and tests. |
| **5** | **9-Robot `pack 1/2/3` Cul-de-Sac Pileup (Live Gazebo)** | `station_wip = 4` applied per station allowed up to `4 × 3 = 12` robots into the single tiny 5 m × 7 m `pack` corner simultaneously. No solver can back out bumper-to-bumper robots with zero empty space. | Added combined **`pack_zone_cap = 2`** in Phase G1 (`agent.py:564`). Completely eliminated the `pack` corner pileup. |
| **6** | **Infinite `bypass=holding` Re-Entry Loop (`AMR_7`/`AMR_18`)** | `HOLD_MAX` was `30.0 s`, and `BypassSession.tick()` expired without setting `a._l2_retry` cooldown or forbidding the blocked cell — so L2 re-entered a fresh 30 s hold on the very next tick, invisible to DRP (`waiting_for=[]`). | Lowered `HOLD_MAX = 8.0 s`, `STALL_MAX = 8.0 s`, added `a._l2_retry = t + 15.0` and cell forbid on expiry (`bypass.py:46–48, 216–226`). |
| **7** | **`rotation guard` Trap (Both DRP & No-Progress Loops)** | `AMR_20` and `AMR_5` repeatedly re-planned routes starting with the same in-place rotation blocked by `rotation guard` tail-swing safety. | Added `_back_off(t, 0.8)` corner escape in both `_drp_on_plan()` (`agent.py:1732`) and the no-progress handler (`agent.py:1536`). |
| **8** | **DRP Rung 4 Freezing Forever Waiting on a Human** | After 3 failed rungs, `_drp_timeout()` emitted `drp_escalated`, set a 60 s cooldown, and took **zero** physical action. | Kept honest `drp_escalated` alert, shortened cooldown to `20 s`, and added autonomous `_back_off(t, 0.8)` / forbid + `_reroute(...)` (`agent.py:1697`). |
| **9** | **Phase G1 `_near_floor_box` Regression *(REVERTED)*** | Skipping `floor_boxes` in `_register_obstacles()` blinded `A*` and L2 bypass to real physical Gazebo test boxes (`box_1`..`box_4`), causing `AMR_5`, `AMR_11`, and `AMR_12` to hit `lidar hard stop (0.28 m)` with `obstacles == []`. | Reverted `_near_floor_box` skip (keeping peer mask `1.2 m` and 15-scan gate), then disabled the 4 hardcoded test props in `config/floor_boxes.yaml` (`boxes: {}`) for clean default runs. |
| **10** | **Remaining Open Limitations** | (a) `ops_glass_290` (`-30.68, -19.0`) and `pack_station_1_tote_port_214` (`26.75, -15.51`) have tight static Gazebo geometry (`rel=0.0` grazing contact). (b) `pack_zone_cap = 2` trades peak `S3_busy`/`S6` throughput (`-12%`/`-19%`) for dramatically lower wait times (`-73%` `S1`) and escalations (`-57%`). (c) `--realistic` (`271` beams, `0.1 s` latency) benchmark has not yet been executed on Phase G. | Documented transparently for future work. |

---

## 9. Usage, Commands & Freeze Checklist

### Running the System
```bash
# Launch live 20-AMR Gazebo simulation + RViz + Fleet OS Web Console
./nrda.sh sim scenario:=nominal

# High-load stress scenario / headless mode
./nrda.sh sim scenario:=busy
./nrda.sh sim gui:=false

# Stop all simulation processes cleanly
./nrda.sh stop
```

### Verification & Benchmarking
```bash
# Core ROS-free test suite (457/457 passing across 34 files)
PYTHONPATH=core python3 -m pytest core/tests -q --tb=short

# ROS 2 package tests (8 passed, 2 skipped)
bash -c 'source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && python3 -m pytest ros2_ws/src/nrda_fleet_ros/test/test_*.py -q'

# Web console syntax check
node --check ros2_ws/src/nrda_fleet_ros/web/app.js

# Multi-seed headless benchmark
python3 benchmarks/run_scenarios.py --scenarios S1_nominal S3_busy S6_density_10 --seeds 3 --out audit/phase-G-bench
```

### Frozen Release Sign-Off
- [x] Core pytest: **457/457 passed** (34 files)
- [x] ROS 2 pytest: **8 passed, 2 skipped**
- [x] Web console JS & DOM ID audit: **0 syntax errors, 0 missing IDs**
- [x] 0 robot–robot collisions & 0 near misses across Phase G benchmarks (`audit/phase-G-bench/`)
- [x] Default lane-blocking test props disabled (`config/floor_boxes.yaml` → `boxes: {}`)
- [x] All active docs synced (`README.md`, `PROJECT_CONTEXT.md`, `AGENTS.md`, `REMEDIATION_LOG.md`, `docs/FINAL_ALGORITHM.md`, `docs/FINAL_AUDIT.md`, `docs/MASTER_PROJECT_REPORT.md`)
