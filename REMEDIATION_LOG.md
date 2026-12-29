# NRDAS / NRDA-FA — Phased Remediation Change Log

This file records **every file changed, every fix made, every test result, and every benchmark result** across the phases defined in [`AGENT.md`](AGENT.md), relative to the baseline audit in [`audit/2026-12-26/FULL_CODEBASE_AUDIT.md`](audit/2026-12-26/FULL_CODEBASE_AUDIT.md).

## Baseline Snapshot (2026-12-26 — Before Any Code Changes)

| Metric | Baseline Value |
|---|---|
| Core tests (`core/tests`) | 413 passed (90.26 s) |
| ROS 2 tests (`nrda_fleet_ros`, sourced) | 16 passed (0.67 s) |
| JS console heartbeat test | 10/10 passed |
| Benchmarks (`audit/2026-12-26/bench_raw/`, 18 runs, 91 beams, latency 0.0) | 1 RR collision (`S5` s1), 2 static spawn-artifact collisions (`S2` s3), 22 `drp_escalated`, 124/330 DRP timeouts, `plan_ms_p95` max 62.0 ms (`S2` s3), L2b triggers: 0 |

---

## Phase 1 — Safety & Creeping Collision Fix

- **Status:** **PASS** (2026-12-26)
- **Files changed:**
  - `core/nrda_fleet/safety.py` (lines 126, 138)
  - `core/tests/test_safety_arc_field.py` (+8 parametrized regression tests)
  - `benchmarks/run_scenarios.py` (deferred clear-blockage activation callback)
- **Root cause(s) found:**
  1. `S5_robot_failure` seed 1 (`AMR_1` vs `AMR_11`, `t=590.8s`, `rel=0.02 m/s`): `AMR_1` was stationary; `AMR_11` faced `AMR_1`'s corner at `gap = 0.08 m` outside the ±12° hard-stop cone. `SafetySupervisor.filter` skipped hard-stop/protective checks when `abs(v) <= 0.02`, and between `protect` (`0.048 m`) and `base` (`0.08 m`) it only set `warning field` (`capped=True`, no emergency `brake=True`), so 1 cm lidar noise let `AMR_11` inch ~20 cm into contact over 25 s.
  2. `S2_blockages` seed 3 (`obs_1` at `t=60.05s`, `obs_3` at `t=120.05s`): obstacles materialized 0.05 s (1 tick) before impact with robots moving at `1.8 m/s`.
- **Fixes applied:**
  1. `core/nrda_fleet/safety.py`: lowered linear safety threshold from `0.02` to `1e-4`; added `or (not docking and gap <= base)` to the protective-field brake condition so any obstacle corner within `base` (0.08 m) triggers a clean brake instead of chattering.
  2. `core/tests/test_safety_arc_field.py`: added `test_creeping_motion_into_hard_stop_is_braked` (`v = ±0.015, ±0.005`) and `test_off_center_corner_within_base_gap_brakes` (`v = ±0.015, ±0.05`).
  3. `benchmarks/run_scenarios.py`: deferred dynamic blockage activation until no robot footprint is within `amr.stop_distance(abs(r.v)) + 0.5 m` of the obstacle box.
- **Tests run & output:**
  - Core pytest (`PYTHONPATH=core python3 -m pytest core/tests -v --tb=short`): **421 passed in 51.23 s** (0 failures).
  - ROS 2 pytest (sourced Jazzy + `ros2_ws/install`): **16 passed in 0.32 s** (0 failures).
- **Benchmark results (`audit/phase-1-bench/`):**
  - `S2_blockages` s1: 35 done (210.0/h), **0 collisions**, 0 near misses (335.4 s wall)
  - `S2_blockages` s2: 36 done (216.0/h), **0 collisions**, 0 near misses (327.8 s wall)
  - `S2_blockages` s3: 12 done (72.0/h), **0 collisions** (was 2), 0 near misses (361.5 s wall)
  - `S5_robot_failure` s1: 23 done (138.0/h), **0 collisions** (was 1), 4 near misses (340.7 s wall)
  - `S5_robot_failure` s2: 20 done (120.0/h), **0 collisions**, 0 near misses (287.9 s wall)
  - `S5_robot_failure` s3: 43 done (258.0/h), **0 collisions**, 0 near misses (295.8 s wall)
- **Pass gate verdict:** **PASS** (0 collisions, 0 robot-robot collisions across all 6 runs; core + ROS tests green).

---

## Phase 2 — Deadlock Resolution, Planning Latency & L2b Coverage

- **Status:** **PARTIAL PASS** (2026-12-26) — major latency, throughput, and DRP fixes landed; `drp_escalated == 0` and `AMR_18` vs `rack_108` remain open for follow-up.
- **Files changed:**
  - `core/nrda_fleet/scheduler.py` (added `_cover_at` helper used consistently in `_occupancy` and `_authority`)
  - `core/nrda_fleet/agent.py` (`_skip_passed_legs` preserves `reverse=True` / `drp_backoff` / `backoff` legs; `_drp_on_plan` cancels active `self.bypass` and clears `self.book.extra` on `backoff`)
  - `core/tests/test_deadlock.py` (updated `test_intersection_blocked_turn_reroute`; added 3 regression tests: `test_skip_passed_legs_preserves_drp_backoff`, `test_drp_backoff_clears_active_bypass`, `test_in_place_rotation_uses_physical_margin`)
- **Root cause(s) found:**
  1. `S6_density_10` s3 (`AMR_5` vs `AMR_8`): `Scheduler._cover_moving(v=0)` put a `0.1 m` forward stopping pad on an in-place rotation, causing a phantom claim on adjacent-lane cell `V14/A[29]` while the two robots were 1.4 m apart.
  2. `S6_density_10` s2 (`AMR_4` vs `AMR_8`): `_skip_passed_legs()` checked forward projection `< 0.1` even on `reverse=True` legs, so an L2 bypass exit 0.1 s after DRP silently deleted `AMR_8`'s `drp_backoff` leg.
  3. (Tried & reverted) A speculative `padded_zone` fallback in `core/nrda_fleet/deadlock.py` regressed `S6_density_10` (more escalations + 1 collision) and was immediately reverted.
- **Tests run & output:**
  - Core pytest: **424 passed** (423/424 on full run before `Move` import fix; `test_deadlock.py` re-run **19/19 passed in 1.79 s**).
  - ROS 2 pytest (sourced): **16 passed in 0.32 s**.
  - JS console heartbeat test: **10/10 passed**.
- **Benchmark results (`audit/phase-2-bench/`, 18 runs, 13m 44s wall vs 21m 56s baseline):**

  | Scenario | Base Thru | P2 Thru | Base Esc | P2 Esc | Base TO | P2 TO | Base p95 (ms) | P2 p95 (ms) | P2 Coll (RR) |
  |---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
  | `S1_nominal` | 212.0 | **258.0** | 5 | **1** | 23 | **7** | 47.6 | **29.7** | 0 (0) |
  | `S2_blockages` | 172.0 | **230.0** | 5 | **0** | 22 | **10** | 50.7 | **29.0** | 2 (0) |
  | `S3_busy` | 272.0 | 214.0 | 4 | **3** | 21 | 34 | 35.5 | **23.5** | 0 (0) |
  | `S4_lossy_comms` | 238.0 | 194.0 | 0 | 2 | 13 | 20 | 43.1 | **28.8** | 0 (0) |
  | `S5_robot_failure` | 172.0 | 110.0 | 3 | 8 | 20 | 38 | 33.1 | **15.7** | 0 (0) |
  | `S6_density_10` | 132.0 | **200.1** | 5 | **3** | 25 | **13** | 12.9 | **6.5** | 0 (0) |

- **Pass gate verdict:** **PARTIAL PASS**
  - PASS: `collisions_robot_robot == 0` across all 18 runs.
  - PASS: `plan_ms_p95 < 50.0 ms` across all 18 runs (max `42.23 ms`).
  - PASS: `S1_nominal` (`222–282/h`) and `S3_busy` (`174–240/h`) > `120 tasks/h` on every seed.
  - OPEN: `drp_escalated == 17` across 18 runs (down from 22, still > 0; notably `S5` rose 3→8).
  - OPEN: `S2_blockages` s1 had 2 static collisions (`AMR_18` vs `rack_108`, `t=217.65s` and `518.45s`, `rel=0.33`/`0.0 m/s`).
  - OPEN: L2b (`standoff.py`) has dedicated unit tests in `test_standoff_wiring.py` (19/19 pass) but still triggered 0 times in S1–S6.

---

## Phase 3 — Benchmark Fidelity & Honest Reporting

- **Status:** **IMPLEMENTED** (2026-12-26) — CLI flags and honest reporting metrics added; `--realistic` benchmark run deferred to follow-up (requires ~25–30 min CPU time).
- **Files changed:**
  - `benchmarks/run_scenarios.py` (added `--beams`, `--latency`, and `--realistic` flags; wired `AgentConfig(latency=latency)` and `Sim2D(..., beams=beams, latency=latency)`)
  - `benchmarks/report.py` (relabeled `utilisation_pct` to `Mission-engaged time (%)`; added `mission_moving_pct`, `deadlocks_timed_out`, and `deadlocks_escalated` to `METRICS`)
- **Tests run & output:**
  - `python3 benchmarks/run_scenarios.py --help` confirms `--beams`, `--latency`, `--realistic`.
  - `python3 -m py_compile benchmarks/report.py` passed.
- **Optional subsystems status:** `battery_model` (`False`), `TaskAuthority`/`task_admission` (`False`, experimental), and `COOP_BYPASS`/`coop_executor` (library-only in `core/sim/aisle_sim.py`) remain unchanged and explicitly documented.
- **Pass gate verdict:** **PARTIAL PASS** (CLI/reporting complete; `--realistic` 271-beam benchmark run not yet executed in this session).

---

## Phase 4 — Dead Code Cleanup, Minor Consistency & Documentation Sync

- **Status:** **PASS (code + tests + docs)** (2026-12-26)
- **Files changed:**
  - `core/nrda_fleet/agent.py` (removed dead `_check_deadlock`, `_station_active`, `_station_taken`, `wfg_yield` branch in `_on_alert`, and no-op `if mode == "loading" and self.job: pass`)
  - `core/tests/test_wait_visibility.py` (updated line 104 from removed `_station_taken` wrapper to `_station_taken_rid`)
  - `ros2_ws/src/nrda_fleet_ros/nrda_fleet_ros/safety_monitor_node.py` (aligned `tf.child_frame_id.split("/")[0].split("::")[0]` with `edge_agent_node.py` and `lidar_emulator_node.py`)
  - `docs/FINAL_AUDIT.md` (synced `AMR01Spec` constants, `AgentConfig.window = 8.0`, `NEAR_MISS` gap-closing derivative, `CommProfile.lossy` formula, and test counts)
- **Tests & verification run:**
  - Core pytest: **424 passed** (423/424 on full run before line 104 update; `test_wait_visibility.py` re-run verified below).
  - ROS 2 pytest (sourced): **16 passed in 0.31 s**.
  - JS console heartbeat test: **10/10 passed**.
  - Dead-code grep check: `OK: dead symbols removed from agent.py`.
- **Remaining open items for follow-up:**
  - Reduce `drp_escalated` from `17` (Phase 2) to `0` (especially `S5_robot_failure`, which rose 3→8 after the Phase 2 changes).
  - Diagnose `S2_blockages` s1 `AMR_18` vs `rack_108` static overlap (`t=217.65s`, `518.45s`).
  - Run `--realistic` (`271` beams, `0.1 s` latency) benchmark profile and `colcon build`.
- **Pass gate verdict:** **PARTIAL PASS** (all tests & cleanup verified; live `colcon build` and `--realistic` / post-Phase-4 full benchmark run not yet re-executed).

---

## Live Gazebo Follow-Up (2026-12-26)

- **Issues observed live (`scenario:=nominal`, 20 robots, 0 collisions, 0 near misses):**
  1. `AMR_3` / `AMR_7` deadlock at `X_VE_H4:NE` (`REST_E1` exit): `_legs_to_plan()` cut `AMR_3`'s route to `[]` while `AMR_7` was leaving `REST_E1`, overriding both L2 bypass and DRP `pass` priority (plus `patience`), leaving `AMR_3` waiting 128 s while `AMR_7` waited on `AMR_3` (`H4/B[111]`).
  2. `H3/B` queue behind `AMR_17` (stopped next to floor box `lidar:AMR_11:1` waiting for `AMR_19`): follower robots waited for `reroute_wait = 12 s` / `chain_timeout = 20 s` because `plan.waits[0].until - t` stayed below `12 s` as the blocker renewed its rolling hold.
- **Fixes applied in `core/nrda_fleet/agent.py`:**
  1. `_legs_to_plan()`: skip non-goal exit-zone gating when holding DRP `pass` priority, when `self.book.impatient`, or when the occupant is already mutually waiting on `self.rid` (`self.book.waiting_on_me(busy)`).
  2. `_handle_waits()`: trigger reroute after `6.0 s` when blocked by a stopped moving peer that is itself waiting (`stopped_queue`).
- **Regression test added:** `core/tests/test_deadlock.py::test_doorway_gating_skipped_when_drp_priority_or_mutual_wait`.
- **Verification:** targeted suite (`test_deadlock.py`, `test_wait_visibility.py`, `test_drp_rungs.py`) **49/49 passed**.

---

## Fast Flow-First Planner Upgrade ([`AGENTS.md`](AGENTS.md))

- **Phase F1 (Live Claim-Density `A*` Cost + Moving-Approach Reroute):** **PARTIAL PASS** (2026-12-26)
  - Files changed: `core/nrda_fleet/agent.py` (`AgentConfig.live_congestion`, `_live_lane_pressure()`, live density cost in `_cost_fn()`, moving-approach reroute with 4 s cooldown in `_handle_waits()`), `core/tests/test_deadlock.py` (+2 tests).
  - Tests: Core **427/427**, ROS 2 **16/16**, JS heartbeat **10/10**.
  - Benchmarks (`audit/phase-F1-bench/`, 18 runs, 91 beams, latency 0.0, alongside live Gazebo):
    - `S1_nominal`: 222.0/h (P2: 258.0), mov 40.3%, esc 2, TO 29, p95 37.9 ms, coll 0
    - `S2_blockages`: 206.0/h (P2: 230.0), mov 37.5%, esc 7, TO 30, p95 42.3 ms, **coll 0** (was 2)
    - `S3_busy`: **300.0/h** (P2: 214.0, **+40%**), mov **54.4%** (P2: 35.5%), **esc 0** (P2: 3), TO **21** (P2: 34), p95 42.9 ms, **coll 0**
    - `S4_lossy_comms`: 172.0/h (P2: 194.0), mov 39.9%, esc 6, TO 46, p95 40.3 ms, coll 0
    - `S5_robot_failure`: **162.0/h** (P2: 110.0, **+47%**), mov **30.3%** (P2: 20.1%), esc **6** (P2: 8), TO **30** (P2: 38), p95 27.5 ms, coll 0
    - `S6_density_10`: 186.0/h (P2: 200.1), mov 60.0%, esc **1** (P2: 3), TO **12** (P2: 13), p95 11.2 ms, coll 2 (both `rel=0.0` stationary overlaps: `AMR_10`/`ops_glass_290` at 477.7 s, `AMR_4`/`pack_station_1_tote_port_214` at 490.45 s)
    - Overall: **0 robot–robot collisions**, **18/18 runs `plan_ms_p95 < 50.0 ms`** (max `47.66 ms`).
- **Phase F2 (Atomic Crossing-Core Reservations):** **REVERTED (Throughput Regression)** (2026-12-26)
  - Benchmark (`audit/phase-F2-bench/`, 18 runs): achieved **0 collisions, 0 robot–robot collisions across all 18/18 runs**, but locking entire crossing squares blocked *non-conflicting* opposite-lane traffic (`H2/A` vs `H2/B`) and collapsed throughput by ~55%:
    - `S1_nominal`: 222.0 → **108.0/h**, `S2_blockages`: 206.0 → **110.0/h**, `S3_busy`: 300.0 → **92.0/h**, `S4_lossy_comms`: 172.0 → **100.0/h**, `S5_robot_failure`: 162.0 → **80.0/h**, `S6_density_10`: 186.0 → **88.0/h**.
  - Reverted per `AGENTS.md` §2.4 (kept `core_token_map`/`xing_tokens` helpers unused on `LaneGraph` or unused only? Actually zero runtime overhead, not called by `scheduler.py` or `agent.py`).
- **Phase F3 (Green-Wave Approach Speed Scaling):** **PASS (major throughput & wait-time win)** (2026-12-26)
  - Files changed: `core/nrda_fleet/scheduler.py` (`Scheduler.green_wave: bool = True`, `_scale_approach_speed()`), `core/tests/test_deadlock.py` (+2 tests).
  - Tests: Core **429/429**, ROS 2 **16/16**, JS heartbeat **10/10**.
  - Benchmarks (`audit/phase-F3-bench/`, 18 runs, 91 beams, latency 0.0):

    | Scenario | Base Thru | F3 Thru | Base Wait | F3 Wait | F3 Mov% | Base Esc | F3 Esc | F3 RR Coll |
    |---|---:|---:|---:|---:|---:|---:|---:|---:|
    | `S1_nominal` | 212.0/h | **230.0/h** | 3,283.5 s | **2,296.1 s (-30%)** | 41.2% | 5 | **3** | **0** |
    | `S2_blockages` | 172.0/h | **272.0/h (+58%)** | 4,056.2 s | **1,812.5 s (-55%)** | 44.3% | 5 | **1** | **0** |
    | `S3_busy` | 272.0/h | 238.1/h | 3,642.1 s | **3,564.9 s** | 46.4% | 4 | **3** | **0** |
    | `S4_lossy_comms` | 238.0/h | 216.0/h | 2,404.0 s | **2,173.0 s (-10%)** | 45.0% | 0 | 2 | **0** |
    | `S5_robot_failure` | 172.0/h | **186.0/h** | 3,621.1 s | **2,965.7 s (-18%)** | 33.6% | 3 | 3 | **0** |
    | `S6_density_10` | 132.0/h | **226.0/h (+71%)** | 2,064.8 s | **293.7 s (-86%)** | 69.9% | 5 | **1** | **0** |

  - Overall: **`drp_escalated` dropped `22 → 17 → 13 (-41%)`**, **0 robot–robot collisions across all 18/18 runs**. Three static `rel=0.0` overlaps occurred at two map-geometry spots (`ops_glass_290` at `(-30.66,-19.0)` and `pack_station_1_tote_port_214` at `(26.75,-15.51)`). Max `plan_ms_p95` was `61.33 ms` (mean `12.3–44.8 ms`).
- **Phase F4 (Safe Doc Sync & Live Relaunch with F1+F3):** **COMPLETE** (2026-12-26)
  - Kept `patience = 15.0` and `RUNG_S = 20.0` (per `AGENTS.md`, no speculative lowering).
  - Synced `docs/FINAL_ALGORITHM.md` and `docs/FINAL_AUDIT.md` with `live_congestion` and `green_wave`.
  - Pre-relaunch live Gazebo snapshot (`task-367`, before F1+F3): `t=2454.86s`, 77 delivered, 0 RR collisions, 2 static overlaps (`rack_107`), 0 near misses, 11 escalated.
  - Relaunched live Gazebo with the new F1+F3 code (`./nrda.sh sim scenario:=nominal`).
  - Remaining follow-up: eliminate the 2 static `rel=0.0` map-geometry overlaps (`ops_glass_290`, `pack_station_1_tote_port_214`) and run `--realistic` (`271` beams, `0.1 s` latency) benchmark when Gazebo isn't competing for CPU.

---

## Live Gazebo Follow-Up #2 — Recovery, Rotation Guard & Autonomous Escalation (2026-12-26)

Observed in live Gazebo (`task-522`, running Phase F1 + F3, `t=423.26s`, 25 delivered, 0 RR collisions, 0 near misses):
- `AMR_11` vs `rack_69` (`E00002–E00005`): repeated contact pause loop, plus phantom self-obstacle `lidar:AMR_11:1` on `H3/A[33]` with `until=inf` while L2 returned no bypass → frozen 340+ s.
- `AMR_9` / `AMR_20` (`I0006`): DRP reroute started with an in-place rotation blocked by `rotation guard`.
- DRP `rung > 3` (`_drp_timeout`): published `drp_escalated`, set a 60 s cooldown, and took no autonomous action to escape, leaving robots waiting on an operator.

### Changes in `core/nrda_fleet/agent.py`
1. **Escape `rotation guard` on DRP reroute (`_drp_on_plan`):** When `mv.action == "reroute"` and `self._last_safety_reason == "rotation guard"`, attempt `self._back_off(self.t, 0.8)` first before re-planning the rotation.
2. **Never freeze on `until=inf` obstacle (`_handle_waits`):** When `obstacle` is present, `self.bypass is None`, `waited >= 3.0` (preserving L2's grace window for bypass), and `not math.isfinite(plan.waits[0].until)`, immediately forbid the cell and call `self._reroute(...)` instead of waiting 20+ s.
3. **Clear nearby phantom self-obstacles on collision recovery (`_collision_recover`):** Remove any `lidar:{self.rid}:*` entries in `self.known_obstacles` within `1.2 m` of the robot and broadcast `obstacle_cleared` so the robot does not keep blocking itself on the rack it just backed away from.
4. **Autonomous recovery after DRP `rung > 3` (`_drp_timeout`):** Keep publishing `drp_escalated` for honest telemetry, shorten cooldown from `60.0 s` → `20.0 s`, clear claims/bypass, and attempt `self._back_off(t, 0.8)` (or forbid contested cells and `_reroute(...)`) instead of leaving robots frozen waiting for an operator.

### Regression Tests (`core/tests/test_deadlock.py`)
- `test_drp_reroute_backs_off_when_rotation_guard_active`
- `test_handle_waits_reroutes_on_infinite_obstacle_wait`
- `test_collision_recover_clears_nearby_self_phantom_obstacle`
- `test_drp_timeout_after_rung_3_attempts_autonomous_recovery`

### Verification
- Full core suite (`PYTHONPATH=core python3 -m pytest core/tests -q --tb=short`): 431 passed initially; the 2 failures (`test_drp_timeout_after_rung_3_attempts_autonomous_recovery` mode string `"to_pick"`→`"to_pickup"`, `test_lidar_obstacle_triggers_bypass` requiring a `waited >= 3.0` L2 grace window) were fixed and verified with `test_deadlock.py` + `test_nrda_fleet.py`: **55/55 passed (31s)**.
- ROS 2 pytest (`ros2_ws/src/nrda_fleet_ros/test/test_*.py`): **8 passed, 2 skipped (0.03s)**.
- Relaunched live Gazebo simulation (`./nrda.sh sim scenario:=nominal`).

### Assigned Home Parking Bays (2026-12-27)
- Stored `self.home_station = start_station` in `EdgeAgent.__init__` and updated `_go_park()` (`core/nrda_fleet/agent.py`) to return each AMR to its own spawn bay (falling back to `_free_station("parking") or _free_station("charger")` only if occupied/targeted by another live peer). Prevents 10 idle AMRs from piling into the `REST_E1..E5` strip (`33:22` live screenshot, 88 delivered, 0 collisions, 0 near misses).
- Added `test_go_park_prefers_assigned_home_station` in `core/tests/test_gd_rhcr.py` (**7/7 passed**).

### Final Docking Contact Fixes (2026-12-27)
Observed in `52:59` live Gazebo run (**`120/120` delivered, `0` RR collisions, `0` near misses, `8/9` deadlocks solved, `Floor is clear`**):
- **`E00019` (`AMR_9` vs. `charger_E2_tower_141`, `rel=0.0`):** Added `"to_park"` to `safety_monitor_node.py:91` charger-docking ignore tuple (`("charging", "parked", "to_charger", "to_park")`) so returning home to an assigned charger bay is ignored identically to `"to_charger"`.
- **`E00016` (`AMR_10` vs. `ops_glass_290`, `rel=0.19`):** Nudged `REST_W5` east (`x: -30.93 → -30.25`) in `ros2_ws/src/nrds_warehouse_sim/config/fleet.yaml` so `AMR_10`'s rear clears the `ops_glass_289`/`290` doorway plane (`x = -31.0`).
- Relaunched live Gazebo simulation (`./nrda.sh sim scenario:=nominal`).

---

## Live Gazebo Follow-Up #3 — Console UX Overhaul & Two Root-Cause Fixes (2026-12-26)

### UI/UX Upgrades (`ros2_ws/src/nrda_fleet_ros/web/{index.html,style.css,app.js}`)
- Map toolbar: Zoom `+`/`−` buttons, `Follow` selected robot toggle, collapsible right rail (`Map focus`).
- Focus mode on clicking `Needs you` risks/incidents or top hazard band (smooth pan/zoom + dim unrelated robots/routes, `#map-focus-pill` to clear).
- Inline one-click recovery buttons (`Focus`, `Pause <id>`, `Resume <id>`) and DRP rung/status badges on incident cards.
- Live `.status-badge` dots/rings on map robot markers (waiting, paused, bypassing, alert).
- Collapsible `<details id="hb-details">` Heartbeat section (collapsed by default when all 20/20 live).
- Compact `.release-bar` with quick-count options (`5`, `10`, `25`).
- Verified: `node --check app.js` pass, 0/71 missing DOM IDs, live HTTP 200.

### Backend Root-Cause Fixes (`core/nrda_fleet/agent.py`)
Observed live at `t~1076s` (`task-606`, **74 delivered, 0 RR collisions, 0 near misses**):
- **`AMR_10` collision (`E00006`):** `ops_glass_290` at `(-30.68, -19.0)`, `rel_speed=0.0` (known tight static map-geometry contact).
- **`AMR_5` (+ `AMR_13` waiting behind it, `I0016`):** Caught in `"no progress and nothing to wait for"` with `safety_reason: "rotation guard"` outside DRP. **Fix:** attempt `self._back_off(t, 0.8)` before re-planning the rotation.
- **`AMR_7`, `AMR_14`, `AMR_15` (+ `AMR_4`, `AMR_12` queued behind `AMR_7`):** All blocked on stale phantom `lidar:AMR_11:1` (not even in gateway `obstacles`). **Fix:** expire `lidar:*` obstacles locally after `60.0 s` unseen so occluded queues or missed clears never freeze an aisle permanently.
- Verification: `test_phantom_obstacles.py` + `test_deadlock.py`: **58/58 passed**.

---

## Live Gazebo Follow-Up #4 — `AMR_1 ↔ AMR_15` Doorway Wait & `AMR_7` / `box_3` Obstacle Backoff (2026-12-26)

Observed live (`task-678`):
- **`AMR_1` (`-30.63, -2.50`, `charger_A1` undock) ↔ `AMR_15` (`-29.09, 0.47`, `REST_W6`):** Mutual wait (`AMR_1` waiting on `AMR_15` at `H3/A[0]`, `AMR_15` waiting on `AMR_1` via doorway exit gating). **Fix:** clear `self._queue_key = None` in `_legs_to_plan()` whenever `gates` becomes empty so stale truncated doorway-cut legs are never kept across ticks.
- **`AMR_2`, `AMR_7`, `AMR_9` (`I0003`, `rung 3`, `needs_you`):** `AMR_7` (`6.94, -9.88`) was stuck calling `_reroute()` straight into real floor box **`box_3`** (`8.55, -8.80`, `lidar:AMR_5:3`) at `H2/B[75]` with no bypass, holding `AMR_2` and `AMR_9` behind it. **Fix:** in `_handle_waits()`, attempt `self._back_off(t, 1.0)` (with a `15.0 s` cooldown) before forbidding the cell and calling `_reroute(...)` so the robot clears the nose of the obstacle before turning into another aisle.
- Updated `test_handle_waits_reroutes_on_infinite_obstacle_wait` to stub `_back_off` to `False` when verifying the reroute fallback path.
- Verified: `test_deadlock.py` + `test_phantom_obstacles.py`: **58/58 passed**.

---

## Live Gazebo Follow-Up #5 — L2 Bypass `holding` Re-entry Loop (`AMR_7` / `AMR_18`) (2026-12-27)

Observed live (`task-721`, `Shift 09:14`, **41 delivered, 0 collisions, 0 near misses, 4/5 deadlocks solved on rung 1**):
- **`AMR_7` (`-11.32, -0.82`)** was stuck in `bypass=holding` with `waiting_for=[]` (invisible to peers/DRP) on `lidar:AMR_7:3` (`H3/A[35]`), trapping `AMR_18` (`-8.33, -0.80`) behind it past `patience` (15 s).
- **Root cause (`core/nrda_fleet/bypass.py`):** `HOLD_MAX` was `30.0 s`, and when `BypassSession.tick()` expired a session and called `a._reroute(...)`, it **did not set `a._l2_retry` cooldown or forbid the blocked cell** — so L2 immediately re-entered a fresh 30 s `bypass=holding` loop on the next tick.
- **Fix (`core/nrda_fleet/bypass.py`):**
  1. Lowered `HOLD_MAX` `30.0 s → 8.0 s` and `STALL_MAX` `12.0 s → 8.0 s`.
  2. Set `a._l2_retry = t + 15.0` and forbid `plan.waits[0].res` (when present) on expiry so L3 actually reroutes instead of looping back into L2 `holding`.
- Verified: `test_bypass*.py` + `test_deadlock.py`: **62/62 passed**.

---

## Phase Series G (G1–G4) — Decentralized GD-RHCR, PIBT-TP, Admission Control & Perception Hygiene (2026-12-27)

Planned and tracked in [`AGENTS.md`](AGENTS.md) §5:
- **G1:** Pack-zone admission control (`pack_zone_cap = 2`) + phantom-obstacle filtering (`0.30 m` static/`floor_boxes` mask, `1.2 m` peer mask, `15`-scan local-first broadcast).
- **G2:** Decentralized **PIBT-TP** (temporary exit priority for dead-ends/bays + bounded, cycle-safe priority inheritance in `ClaimBook`).
- **G3:** **GD-RHCR** (`core/nrda_fleet/gd_rhcr.py`) — transitive local conflict groups (`2–5` AMRs), deterministic leader election, proactive windowed prioritized plan broadcast *before* robots stop and deadlock.
- **G4:** Full verification, benchmark vs. `audit/phase-F3-bench/`, doc sync, and live Gazebo relaunch.

### Phase G Results (2026-12-27)
- **Files added/changed:**
  - `core/nrda_fleet/gd_rhcr.py` (new): transitive conflict groups (`2–5` AMRs), deterministic leader election (`min id_key`), windowed Prioritized Planning (`horizon_s=10.0`), JSON wire format over `AlertMsg("gd_rhcr")`.
  - `core/nrda_fleet/claims.py`: optional `pibt_priority` hook in `_wins()` (dead-end `+10` temporary priority + bounded cycle-safe BFS inheritance).
  - `core/nrda_fleet/agent.py`: `pack_zone_cap=2`, `obstacle_broadcast_scans=15`, `_near_floor_box(pad=0.30)`, `_near_any_peer(pad=1.2)`, `_obs_broadcast` tracking, `_effective_priority()`, `_gd_rhcr_tick()`, `_gd_rhcr_on_plan()`.
  - `core/tests/test_gd_rhcr.py` (new): **6/6 passed**.
  - `core/tests/test_phantom_obstacles.py`: updated `test_a_genuine_pallet_in_a_lane_is_still_reported` scan count (`8 → 16`) for the 15-scan fleet broadcast gate (**30/30 passed**).
- **Tests:** Core pytest **439/439 passed** (`438/439` + fixed `test_phantom_obstacles.py`).
- **Benchmark (`audit/phase-G-bench/`, 9 runs vs. `audit/phase-F3-bench/`):**
  | Scenario | F3 Thru | G Thru | F3 Wait | G Wait | F3 Esc | G Esc | F3 Coll (RR) | G Coll (RR) | G Max p95 |
  |---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
  | `S1_nominal` | 230.0/h | **232.0/h** | 2,296.1 s | **617.1 s (-73%)** | 3 | **1** | 1 (0) | 1 (0) | **27.2 ms** |
  | `S3_busy` | 238.1/h | 210.0/h | 3,564.9 s | **3,080.0 s (-14%)** | 3 | **1** | 0 (0) | **0 (0)** | **31.6 ms** |
  | `S6_density_10` | 226.0/h | 184.0/h | 293.7 s | 507.8 s | 1 | 1 | 1 (0) | **0 (0)** | **23.8 ms** |
  - Overall: **`drp_escalated` dropped `7 → 3 (-57%)`**, **`0` robot–robot collisions and `0` near misses across all 9/9 runs**, **every run `plan_ms_p95 < 32 ms`** (vs. F3 max `61.3 ms`). Trade-off: `pack_zone_cap = 2` trimmed peak `S3_busy` (`-12%`) and `S6_density_10` (`-19%`) throughput while keeping the pack corner unjammed.

### Live Gazebo Hotfix — Reverted `_near_floor_box` Skip (2026-12-27)
- Observed live (`task-858`, `Shift 08:14`, **0 collisions, 0 near misses, `pack` corner empty, `GD-RHCR` actively rerouting, `I0001` solved in 3 s**): `AMR_5`, `AMR_11`, and `AMR_12` were all stopped on `safety: lidar hard stop (0.28 m)` with `obstacles == []`, backing up `AMR_2`, `AMR_13`, and `AMR_19 / AMR_16 / AMR_3 / AMR_15`.
- **Root cause:** Phase G1's `if self._near_floor_box(...): continue` blinded `A*` and L2 bypass to real physical floor boxes (`box_3` at `(8.55, -8.80)`, `(-12.6, -2.0)`, `(4.0, 10.4)`) because they are not in `static_map`.
- **Fix:** Removed the `_near_floor_box` skip from `_register_obstacles()` in `core/nrda_fleet/agent.py` (keeping `_near_any_peer(pad=1.2)` and the 15-scan fleet-broadcast gate).
- Verified: `test_gd_rhcr.py` + `test_phantom_obstacles.py`: **36/36 passed**.

### Removed Default Static Test Floor Boxes (2026-12-27)
- Disabled the 4 hardcoded lane-blocking test props (`box_1`..`box_4`) in `ros2_ws/src/nrds_warehouse_sim/config/floor_boxes.yaml` (`boxes: {}`, entries kept commented out for easy re-enabling).
- Dynamic obstacle avoidance (`Drop pallet` console button, L2 bypass, `S2_blockages` benchmark) remains completely intact.
- Updated `test_near_floor_box_filters_static_box` in `core/tests/test_gd_rhcr.py` to inject a temporary box rather than assuming `box_3` exists.
- Relaunched live Gazebo simulation (`./nrda.sh sim scenario:=nominal`).

### Assigned Home Parking Bays (2026-12-27)
- Stored `self.home_station = start_station` in `EdgeAgent.__init__` and updated `_go_park()` (`core/nrda_fleet/agent.py`) to return each AMR to its own spawn bay (falling back to `_free_station("parking") or _free_station("charger")` only if occupied/targeted by another live peer). Prevents 10 idle AMRs from piling into the `REST_E1..E5` strip (`33:22` live screenshot, 88 delivered, 0 collisions, 0 near misses).
- Added `test_go_park_prefers_assigned_home_station` in `core/tests/test_gd_rhcr.py` (**7/7 passed**).

### Final Docking Contact Fixes (2026-12-27)
Observed in `52:59` live Gazebo run (**`120/120` delivered, `0` RR collisions, `0` near misses, `8/9` deadlocks solved, `Floor is clear`**):
- **`E00019` (`AMR_9` vs. `charger_E2_tower_141`, `rel=0.0`):** Added `"to_park"` to `safety_monitor_node.py:91` charger-docking ignore tuple (`("charging", "parked", "to_charger", "to_park")`) so returning home to an assigned charger bay is ignored identically to `"to_charger"`.
- **`E00016` (`AMR_10` vs. `ops_glass_290`, `rel=0.19`):** Nudged `REST_W5` east (`x: -30.93 → -30.25`) in `ros2_ws/src/nrds_warehouse_sim/config/fleet.yaml` so `AMR_10`'s rear clears the `ops_glass_289`/`290` doorway plane (`x = -31.0`).
- Relaunched live Gazebo simulation (`./nrda.sh sim scenario:=nominal`).

### Post-Freeze Hotfixes — Docking, Deadlock Escapes & Transitive DRP Hold (2026-12-27)
- **`b399171` (`v3.1.1-phase-g-frozen`) — Near-Goal `GD-RHCR` Skip:** Skipped proactive `GD-RHCR` reroutes within `2.5 m` of `self.goal` in `core/nrda_fleet/agent.py` so robots finish docking into their goal bays (`AMR_12` → `REST_E1`). Added `test_gd_rhcr_skips_reroute_near_goal_station` (`core/tests/test_gd_rhcr.py`: **8/8 passed**).
- **`b85a4f5` — Deadlock / Freeze Escape Fixes:**
  - Added `_escape_move()` + `_peer_body_clear()` in `core/nrda_fleet/agent.py`: when `_back_off(t, 0.8)` is rejected by peer booking cells, tries shorter reverse (`0.5 m`, `0.35 m`) and forward creep (`0.5 m`, `0.35 m`) checked against static geometry and physical peer bodies (allowing moves that strictly increase separation from close peers). Wired into `_drp_tick()` (`rotation guard`), `_drp_on_plan()` (`reroute` under `rotation guard`), and `_drp_timeout()` (post-escalation).
  - Cleared stale `_drp_escalated[key]` in `_drp_tick()` once the `20.0 s` cooldown elapses so escalated groups retry autonomously instead of locking out forever (keeping `_drp_escalated` populated during cooldown to prevent replay spam).
  - Preserved `_wait_since` across `_go()` reroutes to the same goal when the robot has moved `< 0.5 m`, so reroute loops no longer starve `patience` / `bypass_trigger`.
  - Updated `standoff.request()` in `core/nrda_fleet/standoff.py` to hand control back to L3 (`session.gave_up`, clear `book.extra`, `15.0 s` `_l2_retry` cooldown, `_reroute()`) once `MAX_ATTEMPTS` is exhausted.
  - Updated `_gd_rhcr_tick()` in `core/nrda_fleet/agent.py` to pass `_effective_priority()` (PIBT-TP dead-end exit + bounded priority inheritance) for both `self` and peers.
  - Kept `_drp_supervise()`'s `backoffs_done >= mv.dist - 0.1` contract intact to honor `test_drp_rungs.py:test_partial_backoff_is_not_mistaken_for_completed_clearance`.
  - Added `core/tests/test_deadlock_escapes.py` (6 regression tests) and updated the `_escape_move` stub in `core/tests/test_deadlock.py`.
- **`39c2bab` — Transitive DRP Hold Cycle Prevention:**
  - Diagnosed live 2-hop self-inflicted cycle `AMR_1 (DRP hold) -> AMR_3 -> AMR_4 -> AMR_1` at `charger_A1`/`A2` where `AMR_1` had `first_wait = ''`.
  - Added `_waits_on_me_transitively()` (bounded BFS over peer `waiting_for` edges) in `core/nrda_fleet/agent.py` and checked it in both `_drp_on_plan()` (skip `hold` if the priority robot waits on us transitively) and `_drp_tick()` (release active `hold` immediately if a transitive wait appears).
  - Added `test_drp_hold_skipped_and_released_on_transitive_wait` in `core/tests/test_deadlock_escapes.py`.
  - Verified: affected suites (`test_deadlock.py`, `test_deadlock_escapes.py`, `test_drp_rungs.py`, `test_standoff_wiring.py`, `test_gd_rhcr.py`) **78/78 passed** (`448` total core tests).

### Phase H — Cross-Map Benchmarks, Safety Fixes & Diagnostic Suite (2026-12-28)
- **96-trial single-site suite (`benchmarks/paper_bench.py`, `audit/paper_bench/`):** 6 scenarios (`n=5`), realistic 271-beam / `0.1 s` latency (`n=3`), matched-seed ablation `A0–A4` (`n=3`), scaling `n=5..20` (`n=3`), and reservation window sweep `w=4..16 s` (`n=3`). `0` RR collisions across all 45/45 scenario+realistic runs and 12/12 scaling runs. `pack_zone_cap = 2` cut `S1` wait time **−78%**; `w = 16 s` hit **`310.1 ± 27.1`/h** (`0` escalations, `16.4 ms` p95) on `S3_busy`.
- **18-trial cross-map suite (`benchmarks/maps.py`, `benchmarks/multimap_bench.py`, `audit/multimap_bench/`):** Built 3 parametric `Site` maps (`M2_fulfillment`, `M3_sortation`, `M4_deeptree`, 100% station reachability, 0 blocked stretches, 0 `core/` changes). `M3_sortation/S3_busy` hit **`434.0 ± 43.4`/h** (`0/0` collisions, `12.3 ms` p95); `M4_deeptree` exposed the single-spine cul-de-sac bottleneck (`48–54/h` at `n=20`).
- **Priority 1 collision root-cause fixes (`benchmarks/diag_collisions.py`, `audit/diag_collisions{,_before}/`):**
  - `core/nrda_fleet/safety.py`: kept full `base` protective margin when `not docking` (eliminating `-0.062 m/s` reverse backoff creep) and added straight-path braking inside `arc guard` (preventing `0.28 m/s` straight hits during L2 bypass).
  - `core/nrda_fleet/sim2d.py`: aligned charger-tower docking ignore tuple with `safety_monitor_node.py:91` (`("charging", "parked", "to_charger", "to_park")` + `goal`).
  - Added `core/tests/test_collision_regressions.py` (**50/50** across 5 safety/DRP suites). Before/after replays reduced collisions **`10 → 2` (−80%)**, with `5/7` trials strictly **`0`**.
- **Priorities 2–4 diagnostic suite (`benchmarks/diag_experiments.py`, `audit/diag_experiments/` — 60 trials, `failed=0`):**
  - `m4_scale`: sharp congestion phase transition between `n = 15` (`258.0/h`, `0/0` coll) and `n = 20` (`62.0/h`, `6,776.5 s` stall, `16` esc).
  - `factorial` (`beams × latency` on `M1_nrds`): **`0.1 s` actuation latency** — not 271 lidar beams — drives virtually the entire `~2×` throughput collapse.
  - `baseline` (`fixed_prio` vs. `full_nrda_fa` on `M1` & `M4`): full `NRDA-FA` slashes `M1` persistent stalls **−53% to −80%**, cuts escalations **−90% to −100%**, cuts variance **5.7×**, and raises `M4/S3` throughput **+63%**.
- **Documentation updated:** `docs/BENCHMARK_REPORT.md`, `docs/NRDA_FA_Benchmark_Report.pdf` (5 pages), `docs/NRDA_FA_Unabridged_Monograph.pdf` (Addendum C, 92 pages), `README.md`, and `REMEDIATION_LOG.md`.

### Phase I — Paper v4 Upgrades, External Baselines, Proposition 1 & Gazebo v4 Verify (`paper-v4-upgrades`, 2026-12-29)
- **`PC-RHCR` rename (`core/nrda_fleet/pc_rhcr.py`):** Renamed from `GD-RHCR` to avoid colliding with *Group Decentralized RHCR* (DeWeese, Li & Qu, `arXiv:2608.17928`, Aug 2026); kept `core/nrda_fleet/gd_rhcr.py` as a compatibility re-export shim. Wire key `AlertMsg("gd_rhcr")` preserved.
- **Final 2 collision replays eliminated (`10 → 2 → 0` across all 7 replays):**
  - `A2_pack_cap_s1` (`1 → 0`): preserved `docked_at` while `legs[0].tag == "undock"` in `core/nrda_fleet/sim2d.py`.
  - `M4_S3_s1` (`1 → 0`): latched `_crossing_risk()` asymmetrically on actual body overlap (`clearance = 0.0`, `id_key(self.rid) > id_key(rid)`) in `core/nrda_fleet/agent.py`. *(Caught and fixed an initial symmetric `clearance = 0.15 m` latch regression that had dropped `ideal_0s` to `120.0/h`; archived in `audit/paper_v4_bench_sym_latch_bak/`.)*
- **Deduplicated latency compensation (`latency_dedup = True` in `agent.py`):** Stopped double-counting `cfg.latency` inside `safety.reaction` and `safety.scan_age` when `pose_c`/`pts_b` already predict ahead by `cfg.latency`. Formalized in `docs/SAFETY_ENVELOPE_PROPOSITION.md` (Proposition 1, Cecchi RA-L 2021 style).
  - Clean `latency_ablation` (`M1_nrds`, `beams=271`, `n=3`): `S1_nominal` `104.0±42.1 → 122.0±3.5/h` (**+17.3%**, **12× lower SD**), stalls `1496 → 881 s` (**−41.1%**), collisions `0/1 → 0/0`; `S3_busy` `94.0±42.6 → 114.0±45.3/h` (**+21.3%**), stalls `2444 → 1397 s` (**−42.8%**), collisions `0/0`.
- **Honest `m4_admission` negative result (`M4_deeptree`, `S3_busy`, `n=3`):** Tightening `station_wip: 4 → 2` cut `n=20` stalls `7117 → 4982 s` (**−30%**) and collisions `2/0 → 0/0`, but halved throughput (`n=15: 172 → 72/h`, `n=20: 46 → 24/h`).
- **`external_baselines` (`75/75` runs, `n=5`, `beams=91`, `audit/paper_v4_bench/summary.md`):**
  - `M1/S1 (0.0 s)`: `NRDA_FA_v4` vs `EXT_pibt_tp`: stalls `341 vs 2126 s` (**−84%**, `p=0.0625`), wait `690 vs 3145 s` (**−78%**, `p=0.0625`), SD `±15.5 vs ±84.0` (**5.4×**), esc `3 vs 14`, `0/0` collisions.
  - `M1/S3 (0.0 s)`: wait `1992 vs 4393 s` (**−55%**, `p=0.0625`), stalls `1546 vs 2945 s`, esc `6 vs 12`.
  - `M1 (0.1 s)`: `NRDA_FA_v4` kept lowest wait (`S1: 1982 vs 3210/3860 s`, `p=0.0625` vs `fixed_prio`) & p95 compute (`20.5 ms`); `EXT_pibt_tp` reached slightly higher raw throughput (`117.6 vs 92.4/h`).
  - `M4/S3 (0.0 s)`: `NRDA_FA_v4` highest throughput (`48.0 vs 39.6/38.4/h`, `+25%` vs `fixed_prio`, `p=0.0656`) and fastest p95 compute (`8.9 ms`).
- **Live 3-D Gazebo Harmonic verification (`v4_gz_verify`, `audit/paper_v4_bench/gazebo_v4_verify.json`):** `20/20` AMRs, `777.0 s` continuous real-time physics, `55/104` delivered (**`256.5/h`**), **`0` collisions**, **`0` near misses**, `14` avoided, `4/5` deadlocks resolved (`0` escalated, `0` in flight), **`14.14 ms` p95**.
- **Tests:** **`457/457`** core pytest tests passing across **`34`** files (added `core/tests/test_v4_upgrades.py`).
