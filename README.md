# NRDA Fleet OS (`NRDA-FA`)

**Decentralised, edge-AI fleet coordination for autonomous mobile robots in smart warehouses.**

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic_8.11-F58113)](https://gazebosim.org/)
[![Python 3.12](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![Core Tests](https://img.shields.io/badge/core_tests-457_passing-22C55E)](#build-run--quick-start)
[![Safety](https://img.shields.io/badge/RR_collisions-0-22C55E)](#verified-benchmarks--live-results)

<p align="center">
  <img src="docs/images/console.png" alt="NRDA Fleet OS live web console showing 20 AMRs, routes, KPIs, and active incident tracking" width="900">
  <br>
  <em>Live NRDA Fleet OS console (1440×900): 20 AMRs operating in Gazebo Harmonic &mdash; <b>112 delivered</b>, <b>0 collisions</b>, <b>0 near misses</b>, <b>6/7 deadlocks solved autonomously</b>, <b>20/20 reporting</b>.</em>
</p>

---

## 1. Problem Statement

Modern fulfilment warehouses run tens to hundreds of autonomous mobile robots (AMRs) simultaneously inside tight, rack-lined aisles with single-file corridors, dead-end packing bays, shared chargers, and unpredictable floor blockages (dropped pallets, stalled units, communication jitter).

Traditional **centralised fleet managers** struggle in this setting:
- **Single point of failure & latency bottleneck:** every replan, obstacle detour, and right-of-way conflict funnels through one server. When wireless links lag or a robot stalls, the whole fleet hesitates.
- **Stop-and-wait deadlocks:** naive reservation windows leave robots nose-to-tail in narrow lanes or locked in cyclic waits at intersections and station doorways.
- **Phantom obstacles & stale claims:** noisy lidar returns and outdated future reservations freeze open aisles unnecessarily.
- **Brittle recovery:** when an unexpected contact or deadlock occurs, many stacks simply halt and page a human operator.

The goal of this project (**SIH26123**) is a **fully decentralised, real-time, collision-free fleet operating system** where **20 AMR-01 tote transporters** allocate tasks, route, reserve space-time, bypass obstacles, and recover from deadlocks entirely onboard — with **no central planner**.

---

## 2. Our Solution: NRDA-FA

**NRDA-FA** (Non-centralised Resource-reservation & Deadlock-avoidance Fleet Architecture) runs an identical **five-layer edge agent** inside every robot. Robots coordinate strictly over peer-to-peer topics (`/fleet/state`, `/fleet/claims`, `/fleet/bids`, `/fleet/tasks`, `/fleet/alerts`, `/fleet/control`). The web gateway only injects operator tasks/commands and observes telemetry — it **never** assigns tasks or computes routes.

```text
          Web Console (live map · collisions · task injection · KPIs)        RViz2
                          │  REST + Server-Sent Events                         │
                   fleet_gateway (observes + relays operator commands)         │
  ════════════ ROS 2 peer bus: /fleet/state · claims · bids · tasks · alerts ════════════
       │                  │                          │                       │
  AMR_1 edge agent   AMR_2 edge agent   …   AMR_20 edge agent     safety_monitor (independent:
  ┌─────────────────────────────────────────┐                     contacts, footprint overlap,
  │ L5  Task lifecycle · battery · health   │                     near misses → /fleet/safety_events)
  │ L4  CBBA auction (lane-graph costs)     │
  │ L3  A* routing · space-time claims ·    │
  │     PC-RHCR · PIBT-TP · admission cap   │
  │ L2  visison bypass + L2b chain-reverse  │
  │ L1  Lidar tracking · risk P=Φ(−m/σ) ·   │
  │     ORCA-DD · MotionArbiter · E-stop    │──▶ /AMR_i/cmd_vel  (only writer per robot)
  └─────────────────────────────────────────┘◀── /AMR_i/odom, /AMR_i/scan_front, /AMR_i/scan_rear
        Gazebo Harmonic: NRDS warehouse · 20 × AMR-01 (diff drive, 2× 270° lidar, IMU, contact)
```

### Core Architectural Guarantees
- **Zero central planner:** every robot owns its own task bids, path, claims, and actuator commands.
- **Single motor-command writer:** every layer submits intents to the robot's onboard `MotionArbiter` (`OPERATOR > EMERGENCY > FLEET > PLANNER`); the lidar safety stop can only *lower* speed.
- **Independent safety verification:** `safety_monitor_node` watches raw Gazebo contacts and footprints separately from the planners so reported collision/near-miss counts are never self-graded.
- **Out-of-the-box simulation:** reproducible 20-AMR Gazebo Harmonic warehouse with RViz2 and a live dark/light operator console.

---

## 3. How We Tackled It

| Layer | Responsibility | Key Techniques & Modules |
|---|---|---|
| **L5 — Task & Health** | Mission lifecycle, battery guardrails, watchdog, assigned home parking | State machine, fault isolation, task re-auction on silent peer, `_go_park()` home-bay assignment (`agent.py`) |
| **L4 — Allocation** | Decentralised task assignment | **CBBA** (Consensus-Based Bundle Algorithm) with lane-graph travel-cost bids & congestion awareness (`allocation.py`) |
| **L3 — Routing & Coordination** | Global paths, reservations, congestion & deadlock avoidance | Time-aware **A\*** on directed lane graph (`lane_graph.py`), owner-authoritative space-time `ClaimBook` (`claims.py`), **PC-RHCR** peer-claim windowed replanner (`pc_rhcr.py`; `gd_rhcr.py` shim), **PIBT-TP** dead-end & bounded priority inheritance, `pack_zone_cap = 2` admission control, **DRP** 3-rung + autonomous escalation (`deadlock.py`) |
| **L2 — Local Manoeuvre** | Dynamic lane bypass & tight-aisle yielding | Reservation-aware `visison` **BypassPlanner** (`bypass.py`) + **L2b** chain-reverse standoff protocol (`standoff.py`) |
| **L1 — Perception & Safety** | Obstacle tracking, collision avoidance & hard safety stop | Static-map lidar filtering, alpha-beta tracker, probabilistic collision risk $P = \Phi(-m/\sigma)$, **ORCA-DD**, ISO 3691-4 style speed-scaled protective fields, rotation guard, latency compensation (`safety.py`) |

### Key Engineering Breakthroughs
1. **Proactive Decentralised Conflict Resolution (`Phase G`):**
   - **PC-RHCR (`core/nrda_fleet/pc_rhcr.py`):** renamed from `GD-RHCR` to avoid colliding with DeWeese, Li & Qu (`arXiv:2608.17928`, Aug 2026); forms local 2–5 AMR transitive conflict groups over a 10 s horizon, elects a deterministic leader (`min id_key`), and issues proactive reroutes/yields over `AlertMsg("gd_rhcr")` — skipping reroutes within `2.5 m` of a robot's goal bay so docking completes cleanly.
   - **PIBT-TP (`_effective_priority()`):** boosts priority by `+10` for robots exiting dead-end stations/bays and propagates bounded, cycle-safe priority inheritance (depth 4) across reverse wait edges inside both `claims.py` and `pc_rhcr.py`.
   - **Pack-zone admission control (`pack_zone_cap = 2`):** prevents more than 2 AMRs from piling into the `packing_induct_1/2/3` dead-end corner simultaneously.
   - **Perception hygiene:** requires 15 lidar scans (vs. 5 local) before broadcasting an unmapped obstacle fleet-wide, ignores peer bodies (`pad = 1.2 m`), and expires unseen `lidar:*` entries locally after 60 s.
2. **Single-File Corridor Engineering (`VE`):**
   - Corridor `VE` (`0.975 m`/lane) cannot safely pass two AMRs head-on. `is_lane_enabled()` enforces strictly one-way northbound traffic on `VE` while routing southbound traffic down parallel wide aisle `V14` (`1.2 m`), preserving **100% reachability across all 1,892 station pairs**.
   - `DRP` classifies `single_file_standoff` cases and reroutes the loser instead of attempting infeasible chain reverse; `scheduler.py` forbids yielding holds inside single-file lanes.
3. **Assigned Home Parking Bays:**
   - All 20 AMRs return to their own dedicated spawn bays (`REST_E1..E5`, `REST_W1..W10`, `charger_A1/A2/C2/E1/E2`), eliminating idle pileups in the east rest strip.
4. **Post-Freeze Deadlock-Escape & Transitive Hold Fixes (`b85a4f5`, `39c2bab`):**
   - `_escape_move()` + `_peer_body_clear()` break `rotation guard` loops and post-escalation freezes using shorter reverse/forward body-cleared nudges when stale bookings block `_back_off(0.8)`.
   - Stale `_drp_escalated` signatures clear after the `20.0 s` cooldown so escalated groups retry autonomously instead of locking out permanently.
   - `_waits_on_me_transitively()` prevents and immediately releases self-inflicted multi-hop DRP `hold` cycles (e.g. `AMR_1 (hold) → AMR_3 → AMR_4 → AMR_1`).
   - `_go()` preserves `_wait_since` across same-goal reroutes (`< 0.5 m` moved); L2b `standoff.request()` hands control back to L3 after `MAX_ATTEMPTS`.

---

## 4. What's Inside the Project

### Live Console, Gazebo & RViz Showcase

<p align="center">
  <img src="docs/images/console_safety.png" alt="NRDA Fleet OS Safety tab showing solved deadlock D4 and incident history" width="880">
  <br>
  <em>Safety tab &mdash; live incident feed with autonomous recovery details (<b>Deadlock D4 solved in 5 s</b> via physical yielding), click-to-focus dimming, and inline <code>Pause</code>/<code>Resume</code> controls.</em>
</p>

<p align="center">
  <img src="docs/images/console_analysis.png" alt="NRDA Fleet OS Analysis tab showing smooth delivery ramp with zero collisions or near misses" width="880">
  <br>
  <em>Analysis tab &mdash; live shift charts showing cumulative deliveries climbing past <b>113</b> with <b>zero collision ticks</b> and <b>zero near-miss ticks</b>.</em>
</p>

<p align="center">
  <img src="docs/images/gazebo.png" alt="NRDS warehouse in Gazebo Harmonic" width="880">
  <br>
  <em>Gazebo Harmonic &mdash; the physical NRDS warehouse world: inbound docks, conveyor lines, 2 m racking, and marked lane network.</em>
</p>

<p align="center">
  <img src="docs/images/rviz.png" alt="RViz2 showing the 20-robot fleet, lane graph, space-time claims, and live lidars" width="880">
  <br>
  <em>RViz2 &mdash; occupancy map, directed lane graph, per-robot routes, live space-time reservations, and dual 270° lidar scans.</em>
</p>

### Repository Layout

| Path | Contents |
|---|---|
| `core/visison/` | Core planning primitives: reservation-aware bypass planner, ORCA-DD, emergency/standoff logic, `MotionArbiter` |
| `core/nrda_fleet/` | ROS-free fleet OS: `agent.py`, `pc_rhcr.py` (`gd_rhcr.py` shim), `claims.py`, `deadlock.py`, `scheduler.py`, `lane_graph.py`, `allocation.py`, `bypass.py`, `standoff.py`, `safety.py`, `sim2d.py`, `metrics.py` |
| `core/tests/` | **457 unit & integration tests** across **34 files** (including `test_v4_upgrades.py`, `test_gd_rhcr.py`, `test_deadlock_escapes.py`, `test_collision_regressions.py`, `test_drp_rungs.py`, `test_standoff_wiring.py`) |
| `ros2_ws/src/nrds_warehouse_sim/` | Gazebo Harmonic warehouse world, AMR-01 SDF model, 20 assigned parking/charger bays, fleet config (`fleet.yaml`, `floor_boxes.yaml`), launch files |
| `ros2_ws/src/nrda_msgs/` | Typed ROS 2 peer-bus messages (`RobotState`, `ClaimSet`, `Bid`, `Task`, `Alert`, `Control`, `SafetyEvent`) |
| `ros2_ws/src/nrda_fleet_ros/` | Edge-agent node, lidar emulator, independent `safety_monitor_node`, RViz fleet view, web gateway & redesigned console (`web/`) |
| `benchmarks/` | 2-D multi-seed scenario runner (`S1_nominal` … `S6_density_10`) and KPI reporter |
| `docs/` | Full monograph PDF (`NRDA_FA_Unabridged_Monograph.pdf`), 5-page benchmark report PDF, Master Project Report, algorithm spec, audit, architecture, interfaces, safety case, and runbook |

---

## 5. Verified Benchmarks & Live Results

### 2-D Multi-Seed Benchmark (`Phase F3` → `Phase G`, 3 seeds/scenario)

Verified directly from `audit/phase-F3-bench/` and `audit/phase-G-bench/`:

| Scenario | F3 Thru | G Thru | F3 Wait | G Wait | F3 Esc | G Esc | Coll (RR) | Near Miss | G Max `plan_ms_p95` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `S1_nominal` | 230.0/h | **232.0/h** | 2,296.1 s | **617.1 s (-73%)** | 3 | **1** | **0** | **0** | **27.2 ms** |
| `S3_busy` | 238.1/h | 210.0/h | 3,564.9 s | **3,080.0 s (-14%)** | 3 | **1** | **0** | **0** | **31.6 ms** |
| `S6_density_10` | 226.0/h | 184.0/h | 293.7 s | 507.8 s | 1 | 1 | **0** | **0** | **23.8 ms** |

- **`drp_escalated` reduced `7 → 3 (-57%)`** across the 9 runs.
- **`0` robot–robot collisions and `0` near misses** across all 9/9 runs.
- Every run held **`plan_ms_p95 < 32 ms`** (vs. `61.3 ms` peak in Phase F3).

### Cross-Map, Ablation & Diagnostic Benchmarks (`174` Total Trials)

Full reproducible results, IEEE plots, and per-trial tables are documented in [`docs/BENCHMARK_REPORT.md`](docs/BENCHMARK_REPORT.md) and [`docs/NRDA_FA_Benchmark_Report.pdf`](docs/NRDA_FA_Benchmark_Report.pdf):
- **96-trial single-site suite (`M1_nrds`):** `0` RR collisions across all 45/45 scenario+realistic runs and 12/12 scaling runs (`S1_nominal`: **`242.4 ± 6.8`/h**, `0` escalations; `w = 16 s` peak `S3_busy`: **`310.1 ± 27.1`/h**, `0` escalations, `16.4 ms` p95).
- **18-trial cross-map suite (`M2_fulfillment`, `M3_sortation`, `M4_deeptree`, zero `core/` changes):** `M3_sortation` reached **`434.0 ± 43.4`/h** (`462.0/h` peak, **`0/0` collisions**, **`12.3 ms`** p95); `M4_deeptree` exposed the single-spine cul-de-sac phase transition at `n = 15 → 20` (`258.0 → 62.0/h`, stalls `1,552 → 6,777 s`).
- **Priority 1 collision root-cause fixes (`10 → 2 → 0`, 100% eliminated across all 7 replays):** kept full `base` protective margin when `not docking` and added straight-path braking inside `arc guard` (`core/nrda_fleet/safety.py`); aligned charger-tower docking ignore + `undock` leg grace in `core/nrda_fleet/sim2d.py`; added asymmetric stationary overlap brake latch (`clearance = 0.0`, `id_key`) in `core/nrda_fleet/agent.py` (`core/tests/test_collision_regressions.py` + `test_v4_upgrades.py`, **457/457** core tests passing).
- **Paper v4 upgrades (`branch: paper-v4-upgrades`, commit `f9cd17b`):** deduplicated `cfg.latency` compensation (`latency_dedup = True`, `+17.3%` S1 / `+21.3%` S3 throughput, `−41%` / `−43%` stalls, `0/0` collisions; formal bound in [`docs/SAFETY_ENVELOPE_PROPOSITION.md`](docs/SAFETY_ENVELOPE_PROPOSITION.md)), **`external_baselines` (`75` runs, `n=5`)** beating `EXT_pibt_tp` on `S1` stalls **−84%** & wait **−78%** (`p = 0.0625`), and **live 3-D Gazebo Harmonic verification shift (`v4_gz_verify`)**: `777 s`, `55/104` delivered (**`256.5/h`**), **`0` collisions**, **`0` near misses**, **`0` escalated**, **`14.14 ms` p95**.
- **Priority 3 `2×2` factorial (`beams × latency`):** **`0.1 s` actuation latency** — not 271 lidar beams — causes virtually the entire `~2×` throughput collapse (`S1`: `248 → 112/h` at 0.1 s vs. `248 → 230/h` for 271 beams at 0.0 s).
- **Priority 4 fixed-priority baseline vs. full `NRDA-FA`:** On `M1_nrds`, full `NRDA-FA` slashes persistent stalls **−53% to −80%**, cuts escalations **−90% to −100%** (`S1`: `3 → 0`; `S3`: `10 → 1`), and cuts variance **5.7×**; on saturated `M4/S3`, it raises throughput **+63%** (`38 → 62/h`).

### Live Gazebo Harmonic Verification (`39c2bab`, `scenario:=nominal`)

Captured directly from `/api/snapshot` at `Shift 37:30–38:23` (`2,250 s`):
- **Tasks completed:** **113 / 120** (3 active, 178.0 tasks/hr sustained including idle tail)
- **Robot–robot & static collisions:** **0** (`near_misses = 0`, `avoided = 20`)
- **Deadlock resolution:** **6 solved autonomously**, **0 escalated** (`needs_you = 0`)
- **Telemetry:** **20 / 20 AMRs reporting** continuously

*(Under earlier peak stress `scenario:=busy`, 16 tasks/min across 20 AMRs reached 251.2/h peak and 225.6/h sustained at 84.4% utilisation.)*

---

## 6. Build, Run & Quick Start

### Requirements
- Ubuntu 24.04
- ROS 2 Jazzy + Gazebo Harmonic (`ros-jazzy-ros-gz`) + `ros-jazzy-nav2-map-server`
- Python 3.12 with `numpy`, `pyyaml`, and `matplotlib`

### Build & Launch

```bash
./nrda.sh build          # colcon build: core, warehouse, messages, fleet runtime (~30 s)
./nrda.sh sim            # Gazebo Harmonic + RViz2 + web console (http://localhost:8080) + 20 AMRs
```

The 20 AMRs spawn parked at their assigned bays (5 chargers, 15 sleeping bays) with full batteries. Release tasks from the console (**Release 10 random tasks**, or use the task form for auction/direct assignment).

### Common Commands

| Command | What it does |
|---|---|
| `./nrda.sh sim` | Full interactive stack: Gazebo GUI + RViz2 + Web Console (`http://localhost:8080`) |
| `./nrda.sh sim scenario:=demo` | Automatically releases 6 tasks/min |
| `./nrda.sh sim scenario:=busy` | Peak-load stress test: 20 AMRs, 16 tasks/min |
| `./nrda.sh sim gui:=false` | Headless Gazebo with RViz2 + console (~1.0× real time) |
| `./nrda.sh sim sensor_profile:=fleet` | GPU lidars instead of CPU lidar model |
| `./nrda.sh sim sim_speed:=1.5` | Target 1.5× real time when CPU headroom permits |
| `./nrda.sh test` | Run core pytest suite (**457 tests**) + ROS 2 tests |
| `./nrda.sh bench --quick` | Run the 2-D multi-seed scenario benchmark + KPI report (`--realistic` for 271 beams, 0.1 s latency) |
| `./nrda.sh stop` | Cleanly stop all simulation processes |

### Behaviour Notes
- **Batteries** remain at 100% (`AgentConfig.battery_model = False`); chargers serve as dedicated docking bays.
- **Collision recovery:** `safety_monitor` pauses robots involved in a contact; each waits 3 s, backs 0.4 m toward the clear lidar side, clears nearby self-reported phantom obstacles, and resumes. Operator pauses require manual release.
- **Latency compensation:** Gazebo actuation/feedback runs ~0.1 s late (`actuation_latency`); tracking and safety fields evaluate the predicted pose that far ahead.
- **Demo fault injection:** click any robot → *Simulate a motor fault* to watch peers re-plan and re-auction its task; *Clear the fault* restores it.

---

## 7. Documentation

| Document | Contents |
|---|---|
| [`docs/NRDA_FA_Unabridged_Monograph.pdf`](docs/NRDA_FA_Unabridged_Monograph.pdf) | 91-page monograph covering architecture, subsystems, interfaces, algorithms, Addenda A–C & evidence |
| [`docs/NRDA_FA_Benchmark_Report.pdf`](docs/NRDA_FA_Benchmark_Report.pdf) | 5-page standalone benchmark report (114 trials + 60 diagnostic trials + 5 IEEE figures) |
| [`docs/BENCHMARK_REPORT.md`](docs/BENCHMARK_REPORT.md) | Markdown companion to the standalone benchmark report |
| [`docs/MASTER_PROJECT_REPORT.md`](docs/MASTER_PROJECT_REPORT.md) | Top-to-bottom project report, paper catalog, line references, benchmarks, and failure analysis |
| [`docs/FINAL_ALGORITHM.md`](docs/FINAL_ALGORITHM.md) | Complete five-layer NRDA-FA specification |
| [`docs/FINAL_AUDIT.md`](docs/FINAL_AUDIT.md) | Algorithm audit with published sources and mathematics |
| [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) | System views, boundaries, and responsibility model |
| [`docs/INTERFACES.md`](docs/INTERFACES.md) | ROS 2 peer-bus message contracts |
| [`docs/SAFETY_CASE.md`](docs/SAFETY_CASE.md) | Safety invariants and hazard mitigations |
| [`docs/OPERATIONS_RUNBOOK.md`](docs/OPERATIONS_RUNBOOK.md) | Deployment, monitoring, and troubleshooting |
| [`REMEDIATION_LOG.md`](REMEDIATION_LOG.md) | Complete chronological engineering log from Phases 1–4, Phase G, and post-freeze hotfixes |
