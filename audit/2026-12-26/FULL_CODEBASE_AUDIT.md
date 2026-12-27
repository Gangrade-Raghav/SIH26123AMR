# NRDAS / NRDA-FA — Full Codebase, Algorithm, Test & Benchmark Audit

**Date:** 2026-12-26  
**Scope:** `/home/raghav/SIH/NRDASV7/NRDAS` (read-only audit — **no production or test code was modified**)  
**Method:** Source review of core, visison, sim, ROS 2 runtime, web UI, and benchmark modules; AST stub scan; symbol/usage cross-reference; full test execution; independent property checks; fresh 18-run S1–S6 benchmark suite.

---

## Executive Summary

**Overall verdict: Real algorithms — no fake/stubbed implementations — but NOT all documented thresholds or features pass end-to-end.**

1. **Zero fake/stubbed algorithms found.** Every algorithm in `core/nrda_fleet/`, `core/visison/`, and `ros2_ws/src/nrda_fleet_ros/` is genuinely implemented (CBBA Table 1 consensus, A\* routing over `(point, heading)`, owner-authoritative gossiped space-time claims, exact forbidden-interval window search, DRP election/D1–D6/chain-reverse, ORCA-DD 2-D/3-D LP, Kanayama unicycle tracker, α–β tracker + `erfc` collision risk, SAT collision monitor, vectorised slab raycaster, Gilbert-Elliott burst loss).
2. **All automated tests pass:**
   - Core pytest suite (`core/tests`): **413 passed** in 90.26 s.
   - ROS 2 package tests (`ros2_ws/src/nrda_fleet_ros/test/test_*.py`, with ROS Jazzy sourced): **16 passed** in 0.67 s.
   - Web console JS heartbeat test (`test_console_heartbeat.js`): **10/10 passed**.
3. **All major 2026-12-09 independent check defects are now FIXED** in current code (`CommProfile.lossy`, `FaultState.from_str`, diverging near-miss, `WaitForGraph.find_cycles`, pause surviving E-stop release, `deadlocks_resolved` mislabeling).
4. **Open issues flagged:**
   - **1 real robot–robot collision** in fresh `S5_robot_failure` seed 1 (`AMR_1` vs `AMR_11` at `t=590.8s`, `rel=0.02 m/s`, preceded by 4 creeping near misses — note `SafetySupervisor.filter` skips hard-stop/protective field when `|v| <= 0.02`).
   - **22 escalated deadlocks (`drp_escalated`)** across 18 benchmark runs (project threshold is `0`), with **124/330** DRP rungs timing out (37.6%).
   - **High seed-to-seed variance / deadlock collapses** (e.g., `S3_busy` ranges 96–384 tasks/h; `S6_density_10` ranges 60–198 tasks/h).
   - **L2b in-aisle chain reverse (`nrda_fleet/standoff.py`) fired 0 times** across all 18 fresh benchmark runs.
   - **Dead code:** `EdgeAgent._check_deadlock`, `EdgeAgent._station_active`, `EdgeAgent._station_taken`, `wfg_yield` alert handler, `if mode == "loading" and self.job: pass`.
   - **Implemented-but-disabled-by-default / unwired features:** `AgentConfig.battery_model` (`False`), `TaskAuthority` / `task_admission` (`False`, experimental), `BypassController.coop_executor` / `COOP_BYPASS` (only wired in `core/sim/aisle_sim.py`), and 5 unused `FaultState` predicates.
   - **Benchmark realism & metric gaps:** `run_scenarios.py` uses `beams=91` and `latency=0.0` (vs Gazebo runtime `beams=271`, `latency=0.1`); `utilisation_pct` still aliases `mission_engaged_pct` (includes stationary waiting); 2 collisions in `S2_blockages` s3 occurred 0.05 s after obstacle spawn (`t_on=60.0s`, `120.0s`).
   - **Significant documentation drift** in `docs/FINAL_AUDIT.md` vs live code constants and test counts.

---

## 1. Test & Independent Verification Results

### 1.1 Existing Test Suites

| Suite | Command / Env | Result |
|---|---|---|
| Core (`core/tests`) | `PYTHONPATH=core python3 -m pytest core/tests -v --tb=short` | **413 passed** in 90.26 s |
| ROS 2 (`ros2_ws/src/nrda_fleet_ros/test/test_*.py`) | Sourced `/opt/ros/jazzy/setup.bash` + `ros2_ws/install/setup.bash` | **16 passed** in 0.67 s |
| ROS 2 (unsourced check) | Without sourcing ROS env | 8 passed, 2 skipped (expected: `rclpy` / `nrda_msgs` required) |
| Web console JS (`test_console_heartbeat.js`) | `node ros2_ws/src/nrda_fleet_ros/test/test_console_heartbeat.js` | **10/10 passed** |

> [!NOTE]
> Live Gazebo Harmonic / RViz2 / DDS multi-process integration was **not** run in this audit (only unit, integration, 2-D simulator, and headless benchmark runs).

### 1.2 Independent Property Checks (Status of Prior 2026-12-09 Defects)

| Check | 2026-12-09 | 2026-12-26 Evidence | Status |
|---|---|---|---|
| `CommProfile.lossy(0.2)` calibration | FAIL (31.6%) | `pgb=0.0900, pbg=0.3000, theo=0.2000, emp=0.1990` (50,000 samples) | **FIXED** |
| `FaultState.from_str('TOTALLY_UNKNOWN')` | FAIL (`HEALTHY`) | Returns `MOTION_FAILURE` (`can_move=False`) | **FIXED** |
| Diverging pair `NEAR_MISS` | FAIL (emitted) | Returns `[]` (computes gap-closing derivative) | **FIXED** |
| `WaitForGraph.find_cycles()` vs brute-force oracle | FAIL (157/500) | `0/200` mismatches on random 6-node graphs | **FIXED** |
| Pause survives E-stop release | FAIL | `agent.py:288-291` checks `if not self.paused:` and `agent.py:433` enforces brake | **FIXED** |
| `deadlocks_resolved` benchmark label | FAIL (summed attempts) | `run_scenarios.py:85-86` separates `deadlocks_resolved` and `deadlock_recovery_attempts` | **FIXED** |
| Site / LaneGraph reachability | 1,892/1,892 | 249 boxes, 44/44 enabled stations reachable, 118 xings, 25 lines, 515 points, 1 blocked stretch (10 chargers explicitly disabled in `locations.yaml` due to narrow wall alcoves / showcase-only) | **PASS** |
| AST stub/fake scan | — | Zero empty/`pass`/`NotImplementedError` functions outside `Protocol` interfaces and `Handler.log_message` | **PASS** |

---

## 2. Dead Code, Unused Handlers & Disabled Features

### 2.1 Dead Code (Zero Callers)

| File & Symbol | Evidence | Impact |
|---|---|---|
| `core/nrda_fleet/agent.py:1362` — `EdgeAgent._check_deadlock` | 0 callers; superseded by `_drp_tick`. Only referenced in docstrings of `standoff.py` and `test_standoff_wiring.py`. | Misleads readers and `docs/FINAL_AUDIT.md` §5. |
| `core/nrda_fleet/agent.py` — `EdgeAgent._station_active` | 1 total occurrence (definition only); superseded by `_station_active_rid`. | Minor dead helper. |
| `core/nrda_fleet/agent.py` — `EdgeAgent._station_taken` | 2 total occurrences (0 `self.` calls); superseded by `_station_taken_rid`. | Minor dead helper. |
| `core/nrda_fleet/agent.py:364` — `wfg_yield` alert handler | Handled in `_on_alert`, listed in `bus.py:102` and `Alert.msg:4`, **never published anywhere**. | Dead protocol message type. |
| `core/nrda_fleet/agent.py:669` — `if mode == "loading" and self.job: pass` | Explicit no-op branch. | Minor clutter. |

### 2.2 Implemented But Disabled-by-Default / Unwired Features

| Feature | Where | Default / Wiring | Note |
|---|---|---|---|
| Battery drain & charging | `agent.py:71` (`AgentConfig.battery_model`) | **`False`** | Batteries stay at 100% in default Gazebo & benchmark runs; chargers act as parking spots only. |
| Fail-closed `TaskAuthority` (partition-safe ownership) | `ownership.py`, `sim2d.py:89`, `fleet.launch.py:101` | **`False`** (marked experimental) | Without it, network partitions can still assign the same task to two isolated robots. |
| Cooperative bypass (`COOP_BYPASS` / `coop_executor`) | `visison/controller.py:103` | Only wired in `core/sim/aisle_sim.py:406` | Never wired in `nrda_fleet/bypass.py`; fleet runtime cannot ask oncoming robots to slip. |
| `visison.standoff.EmergencyCoordinator` | `visison/standoff.py` | Library-only (`aisle_sim.py`) | Documented accurately as library-only in `docs/FINAL_AUDIT.md` §14.3; runtime uses `deadlock.py` and `nrda_fleet/standoff.py` (`plan_chain_reverse`). |
| 5 `FaultState` predicates (`holds_reservations`, `can_own_tasks`, `publishes_heartbeat`, `is_chassis_obstacle`, `is_local_autonomy_permitted`) | `health.py` | Never consulted by `agent.py` | Only `can_move` and `eligible_for_cbba` are enforced; claim expiry uses heartbeat timeout. |
| `safety_monitor_node.py:67` `tf.child_frame_id` | `ros2_ws/src/nrda_fleet_ros/nrda_fleet_ros/safety_monitor_node.py` | Uses raw `child_frame_id` | Inconsistent with `edge_agent_node.py` and `lidar_emulator_node.py`, which strip `/...` and `::...` suffixes. |

---

## 3. Fresh Benchmark Results (S1–S6, 3 Seeds Each, 600 s Simulated)

Written to `audit/2026-12-26/bench_raw/` (existing `benchmarks/results/` was left untouched).  
Config: 14 workers, 18/18 runs completed in 21m 56s (`beams=91`, `latency=0.0`, default `AgentConfig`).

### 3.1 Aggregate Summary

| Scenario | Done (mean) | Thru/h (mean) | Engaged% | Moving% | Coll | RR Coll | Near | DRP OK | DRP TO | DRP Esc | Plan p95 (ms) | KB/robot/s | L2b |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `S1_nominal` | 35.3 | 212.0 | 66.6% | 35.1% | 0 | 0 | 0 | 41 | 23 | **5** | 47.6 | 143.3 | 0 |
| `S2_blockages` | 28.7 | 172.0 | 69.7% | 30.1% | **2** | 0 | 0 | 20 | 22 | **5** | **50.7** | 149.8 | 0 |
| `S3_busy` | 45.3 | 272.0 | 84.4% | 46.9% | 0 | 0 | 0 | 44 | 21 | **4** | 35.5 | 170.3 | 0 |
| `S4_lossy_comms` | 39.7 | 238.0 | 71.0% | 45.2% | 0 | 0 | 0 | 56 | 13 | 0 | 43.1 | 148.3 | 0 |
| `S5_robot_failure` | 28.7 | 172.0 | 64.2% | 27.4% | **1** | **1** | **4** | 26 | 20 | **3** | 33.1 | 126.0 | 0 |
| `S6_density_10` | 22.0 | 132.0 | 87.0% | 43.7% | 0 | 0 | 0 | 19 | 25 | **5** | 12.9 | 77.3 | 0 |

### 3.2 Per-Run Breakdown

| Scenario | Seed | Done/Rel | Thru/h | Engaged% | Moving% | DRP (ok/to/esc/inf) | Bypasses | Reroutes | Plan p95 (ms) |
|---|---:|---:|---:|---:|---:|---|---:|---:|---:|
| `S1_nominal` | 1 | 27/60 | 162.0 | 77.3% | 29.1% | 12 / 14 / **5** / 1 | 1 | 175 | **55.2** |
| `S1_nominal` | 2 | 36/60 | 216.0 | 56.0% | 34.9% | 10 / 3 / 0 / 0 | 0 | 50 | 40.9 |
| `S1_nominal` | 3 | 43/60 | 258.0 | 66.4% | 41.3% | 19 / 6 / 0 / 0 | 2 | 73 | 46.7 |
| `S2_blockages` | 1 | 35/60 | 210.0 | 73.9% | 35.3% | 8 / 0 / 0 / 0 | 18 | 632 | 42.3 |
| `S2_blockages` | 2 | 36/60 | 216.0 | 61.3% | 35.9% | 10 / 13 / **3** / 1 | 6 | 547 | 47.9 |
| `S2_blockages` | 3 | 15/60 | 90.0 | 73.9% | 19.1% | 2 / 9 / **2** / 0 | 4 | 221 | **62.0** |
| `S3_busy` | 1 | 56/120 | 336.1 | 87.8% | 57.0% | 18 / 7 / 0 / 2 | 5 | 102 | 31.5 |
| `S3_busy` | 2 | 64/120 | 384.0 | 82.5% | 62.5% | 15 / 0 / 0 / 1 | 4 | 30 | 35.4 |
| `S3_busy` | 3 | 16/120 | 96.0 | 82.8% | 21.3% | 11 / 14 / **4** / 0 | 0 | 72 | 39.5 |
| `S4_lossy_comms` | 1 | 43/60 | 258.0 | 76.6% | 47.5% | 18 / 9 / 0 / 0 | 4 | 100 | 44.3 |
| `S4_lossy_comms` | 2 | 40/60 | 240.0 | 64.5% | 48.7% | 15 / 0 / 0 / 0 | 0 | 39 | 41.6 |
| `S4_lossy_comms` | 3 | 36/60 | 216.0 | 72.0% | 39.5% | 23 / 4 / 0 / 2 | 8 | 108 | 43.4 |
| `S5_robot_failure` | 1 | 23/60 | 138.0 | 70.1% | 21.5% | 11 / 18 / **3** / 2 | 11 | 361 | 41.8 |
| `S5_robot_failure` | 2 | 20/60 | 120.0 | 60.6% | 26.9% | 6 / 2 / 0 / 1 | 15 | 123 | 34.5 |
| `S5_robot_failure` | 3 | 43/60 | 258.0 | 61.9% | 33.9% | 9 / 0 / 0 / 0 | 23 | 113 | 23.1 |
| `S6_density_10` | 1 | 33/60 | 198.0 | 89.9% | 63.4% | 8 / 7 / 0 / 1 | 2 | 34 | 12.2 |
| `S6_density_10` | 2 | 23/60 | 138.0 | 81.6% | 46.2% | 9 / 5 / **1** / 1 | 0 | 32 | 9.7 |
| `S6_density_10` | 3 | 10/60 | 60.0 | 89.6% | 21.6% | 2 / 13 / **4** / 0 | 0 | 76 | 16.9 |

### 3.3 Collision & Near-Miss Root Causes

1. **`S2_blockages` seed 3 (2 static collisions — scenario spawn artifact):**
   - `t=60.05s`: `AMR_11` vs `obs_1` at `(-9.71, -2.0)`, `rel=1.8 m/s` (`obs_1` spawns at `t_on=60.0s`).
   - `t=120.05s`: `AMR_13` vs `obs_3` at `(12.84, -10.0)`, `rel=1.8 m/s` (`obs_3` spawns at `t_on=120.0s`).
   - Both obstacles appeared 0.05 s (1 control tick) before impact at full cruise speed — physically unavoidable.
2. **`S5_robot_failure` seed 1 (1 REAL robot–robot collision + 4 near misses):**
   - `t=565.45s` → `570.45s` → `572.60s` → `576.45s`: `AMR_1` and `AMR_11` closed slowly from gap `0.10 m` → `0.06 m` → `0.06 m` → `0.03 m` at `rel=0.05–0.12 m/s`.
   - `t=590.80s`: **COLLISION** (`overlap`) at `(-28.74, 9.06)`, `rel=0.02 m/s`.
   - **Flagged risk:** `SafetySupervisor.filter` (`core/nrda_fleet/safety.py`) gates both the hard-stop cone and protective field behind `if abs(v) > 0.02:`. Very slow creeping drift/manoeuvres at `|v| <= 0.02` bypass the hard-stop check entirely.

### 3.4 Threshold Check (`docs/FINAL_AUDIT.md` §13)

| Threshold | Result | Verdict |
|---|---|---|
| Robot–robot collisions = 0 | **1** (`S5_robot_failure` s1) | **FAIL** |
| Robot–static collisions = 0 | **2** (`S2_blockages` s3, spawn artifact) | **FAIL (artifact)** |
| Escalated deadlocks = 0 | **22** across 5/6 scenarios (124/330 rungs timed out) | **FAIL** |
| Throughput S1, S3 > 120 tasks/h | S1 mean 212.0/h (min 162.0); S3 mean 272.0/h (min **96.0** in s3) | **PASS mean / FAIL s3** |
| Fleet utilisation > 70% | Engaged% meets on S3/S4/S6 only; **Moving%** is only 27–47% | **MIXED** |
| Planning time p95 < 50 ms | S1 s1 = **55.2 ms**, S2 s3 = **62.0 ms** | **FAIL** |
| Station pair reachability = 1,892/1,892 | Verified 44/44 stations reachable | **PASS** |

---

## 4. Documentation Drift (`docs/FINAL_AUDIT.md` vs Live Code)

| Section | Documented Value | Actual Live Code |
|---|---|---|
| §14.2 `AMR01Spec` | `v_cruise=1.2, a=b=0.8, e_decel=1.0, v_station=0.6, v_reverse=0.4` | `v_cruise=1.8, a=b=1.2, e_decel=1.6, v_station=0.9, v_reverse=0.6` (`amr.py`) |
| §4.1 `AgentConfig.window` | `≈ 12 s` | `8.0` (`agent.py:69`; `Scheduler` class default is `12.0`) |
| §12 test count | `180 passed in ~35 s` | `413` core + `16` ROS 2 + `10` JS checks |
| §5 / §15.2 deadlock | Refers to `agent._check_deadlock` | Superseded by `_drp_tick`; `_check_deadlock` is dead code |
| §14.7 `NEAR_MISS` | "relative speed > 0.05 m/s" | Now checks gap-closing derivative `(gap - next_gap)/dt > 0.05` |
| §14.9 `CommProfile.lossy` | Old buggy formula | Code fixed to `pgb = pbg * share / (1 - share)` |

---

## 5. Additional Observations

- **Web UI API integrity:** Every `fetch()` / `EventSource()` endpoint in `ros2_ws/src/nrda_fleet_ros/web/app.js` matches a live route in `gateway_node.py`.
- **Peer traffic:** ~126–170 KB/robot/s at 20 robots (~2.5–3.4 MB/s aggregate bus traffic), dominated by `ClaimMsg` snapshots.
- **L2b (`standoff.py`) zero triggers:** Not a single in-aisle chain reverse fired in 18 runs. Either the triggering condition is rarely hit or needs targeted scenario coverage in `benchmarks/scenarios/scenarios.yaml`.
- **`utilisation_pct` metric clarity:** `benchmarks/report.py` prints `utilisation_pct` (which aliases `mission_engaged_pct`, counting stationary waiting as utilised). Surfacing `mission_moving_pct` alongside it prevents misleading readings like `S6_density_10` s3 showing `89.6%` utilisation while only delivering `10/60` tasks (`21.6%` moving).
- **Benchmark fidelity:** Re-running benchmarks with `beams=271` and `latency=0.1` would match the Gazebo/emulator configuration.

VERDICT: PASS (audit complete; open defects documented above)
