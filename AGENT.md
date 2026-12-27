# AGENT.md — Phased Remediation Execution Rules (NRDAS / NRDA-FA)

This file defines the strict, gated remediation workflow for the issues documented in
[`audit/2026-12-26/FULL_CODEBASE_AUDIT.md`](audit/2026-12-26/FULL_CODEBASE_AUDIT.md).

## Global Rules (Apply to Every Phase)

1. **One phase at a time.** Do NOT begin Phase *N+1* until **all** pass gates for Phase *N* are executed and verified green in this session.
2. **Never fabricate or weaken evidence.** Do not skip failing tests, loosen thresholds, or hide failures behind mocks/filters.
3. **Minimal, surgical diffs.** Touch only the files listed in the active phase unless a failing test proves another file is the root cause.
4. **Preserve baseline comparison.** Never overwrite `audit/2026-12-26/bench_raw/`. Write new verification benchmark runs to `audit/phase-<N>-bench/`.
5. **Test commands (canonical):**
   - Core unit & integration tests:
     ```bash
     PYTHONPATH=core python3 -m pytest core/tests -v --tb=short
     ```
   - ROS 2 tests (must be sourced):
     ```bash
     bash -c 'source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && python3 -m pytest ros2_ws/src/nrda_fleet_ros/test/test_*.py -v --tb=short'
     ```
   - Web console JS heartbeat test:
     ```bash
     node ros2_ws/src/nrda_fleet_ros/test/test_console_heartbeat.js
     ```
   - Targeted single-scenario benchmark:
     ```bash
     python3 benchmarks/run_scenarios.py --scenarios <SCENARIOS> --seeds 3 --out audit/phase-<N>-bench
     ```
   - Full benchmark suite + report:
     ```bash
     python3 benchmarks/run_scenarios.py --seeds 3 --out audit/phase-<N>-bench
     ```

---

## Phase 1 — Safety & Creeping Collision Fix

**Goal:** Eliminate the real robot–robot collision observed in `S5_robot_failure` seed 1 (`AMR_1` vs `AMR_11` at `t=590.8s`, `rel=0.02 m/s`) and remove the obstacle spawn-on-top-of-robot artifact in `S2_blockages` seed 3.

### Instructions
1. **Reproduce first** (before editing): run `S5_robot_failure` seed 1 and inspect the final 30 s around `t=560..595s` for `AMR_1` and `AMR_11` (pose, velocity, `SafetySupervisor` output, active arbiter intent, DRP state).
2. **Fix creeping hard-stop blind spot in `core/nrda_fleet/safety.py`:**
   - Currently `SafetySupervisor.filter` gates both the hard-stop cone and protective field behind `if abs(v) > 0.02:`.
   - Ensure any non-zero forward/reverse motion command (`abs(v) > 1e-4` or equivalent below creep threshold) toward a return inside `hard_stop` (0.28 m) triggers an unconditional stop when `not docking`.
   - Do **not** alter `docking=True` behavior or break existing `test_safety_arc_field.py` / `test_crossing_safety.py`.
3. **Add regression test** in `core/tests/test_safety_arc_field.py` (or a new focused test file) verifying that a slow creep (`v = 0.015 m/s` and `v = -0.015 m/s`) into a return within `0.28 m` is unconditionally braked.
4. **Fix spawn artifact in `benchmarks/scenarios/scenarios.yaml` (and/or `benchmarks/run_scenarios.py`):**
   - In `S2_blockages` seed 3, `obs_1` (`t_on=60.0s`) and `obs_3` (`t_on=120.0s`) spawned 0.05 s in front of robots moving at `1.8 m/s`.
   - Either adjust the blockage `t_on` / coordinates or defer activation in `run_scenarios.py` until no robot footprint is within stopping distance of the obstacle box (record actual `t_on` if deferred).

### Phase 1 Pass Gate (ALL required before Phase 2)
- [ ] Full core pytest suite: **0 failures** (≥ 414 tests passing, including the new creeping hard-stop regression test).
- [ ] ROS 2 pytest suite (sourced): **16/16 passed**.
- [ ] Targeted benchmark (`S2_blockages`, `S5_robot_failure`, 3 seeds each):
  - `python3 benchmarks/run_scenarios.py --scenarios S2_blockages S5_robot_failure --seeds 3 --out audit/phase-1-bench`
  - **Gate:** `collisions == 0` and `collisions_robot_robot == 0` across **all 6 runs**.

---

## Phase 2 — Deadlock Resolution, Planning Latency & L2b Coverage

**Goal:** Eliminate escalated deadlocks (`drp_escalated == 0`), stabilize seed-to-seed throughput, bring `plan_ms_p95 < 50 ms`, and verify L2b (`standoff.py`) triggers and resolves in-aisle standoffs.

### Instructions
1. **Diagnose timeouts first** on the worst baseline runs: `S6_density_10` seed 3 (4 escalated, 13 timeouts, 60 tasks/h), `S3_busy` seed 3 (4 escalated, 14 timeouts, 96 tasks/h), and `S1_nominal` seed 1 (5 escalated, 14 timeouts).
   - Log each `drp_plan`, `drp_done` (reason / `timeout`), `drp_escalated`, and member pose deltas.
2. **Fix root causes in `core/nrda_fleet/deadlock.py` and `core/nrda_fleet/agent.py` (`_drp_tick`, `_drp_supervise`, `_drp_timeout`, `_drp_on_plan`, `_forbid_resource`):**
   - Do **not** hide timeouts by raising `RUNG_S` blindly or suppressing `drp_escalated`.
   - Fix the underlying reason plans fail to break the cycle (e.g., blocked back-offs, un-extended holds, reroutes re-entering the same contested node, stale/missing progress checks).
3. **Optimize planning latency** in `core/nrda_fleet/scheduler.py` / `core/nrda_fleet/lane_graph.py` / `core/nrda_fleet/claims.py` only where profiling shows hotspots in `S1_nominal` s1 (`55.2 ms`) and `S2_blockages` s3 (`62.0 ms`).
   - Add or verify a unit test ensuring schedule outputs remain deterministic and identical in semantics.
4. **Add L2b standoff verification:**
   - Add a deterministic test or scenario in `benchmarks/scenarios/scenarios.yaml` (e.g., `S7_in_aisle_standoff`) that reliably triggers `standoff_reverse` (L2b) and verifies the bypasser clears the obstacle without colliding or escalating.

### Phase 2 Pass Gate (ALL required before Phase 3)
- [ ] Full core pytest suite: **0 failures**.
- [ ] ROS 2 pytest suite (sourced): **16/16 passed**.
- [ ] Full benchmark suite (all scenarios including `S7_in_aisle_standoff` if added, 3 seeds each):
  - `python3 benchmarks/run_scenarios.py --seeds 3 --out audit/phase-2-bench`
  - **Gates:**
    - `collisions == 0` and `collisions_robot_robot == 0` across **every run**.
    - `drp_escalated == 0` across **every run**.
    - `S1_nominal` and `S3_busy`: **every seed** > `120` tasks/h.
    - `plan_ms_p95 < 50.0` ms across **every run**.
    - L2b (`standoffs > 0` and `standoff_yields > 0`) verified in the targeted standoff scenario/test.

---

## Phase 3 — Benchmark Fidelity & Honest Reporting

**Goal:** Ensure benchmark defaults and reports honestly reflect Gazebo/emulator runtime configuration and real productivity.

### Instructions
1. **Add realistic sensor/latency flags to `benchmarks/run_scenarios.py`:**
   - Add `--beams` (default `91` for fast mode, support `271`) and `--latency` (default `0.0`, support `0.1`), and optionally a `--realistic` flag (`beams=271`, `latency=0.1`).
2. **Surface honest utilization metrics in `benchmarks/report.py`:**
   - Keep `utilisation_pct` (mission-engaged) for backwards compatibility, clearly labeled as `Mission-engaged time (%)`, and add `mission_moving_pct` labeled `Mission-moving time (%)`.
   - Also include `deadlocks_timed_out` and `deadlocks_escalated` in `METRICS`.
3. **Document or resolve optional subsystems** (do NOT silently enable breaking features without full tests):
   - Explicitly note in `README.md` / `AGENT.md` status table whether `battery_model`, `TaskAuthority` (`task_admission`), and `COOP_BYPASS` (`coop_executor`) are enabled or experimental/library-only.
   - If enabling `task_admission` by default, add partition-safety regression verification to the gate below.

### Phase 3 Pass Gate (ALL required before Phase 4)
- [ ] Full core pytest suite: **0 failures**.
- [ ] ROS 2 pytest suite (sourced): **16/16 passed**.
- [ ] JS heartbeat test: **10/10 passed**.
- [ ] Run `benchmarks/report.py` against `audit/phase-3-bench` and confirm `summary.md` and `summary.csv` render with `mission_moving_pct`, `deadlocks_timed_out`, and `deadlocks_escalated`.
- [ ] Realistic benchmark run (`--realistic --scenarios S1_nominal S2_blockages S5_robot_failure --seeds 2 --out audit/phase-3-bench`):
  - **Gates:**
    - `collisions == 0` and `collisions_robot_robot == 0` across **all 6 runs**.
    - `drp_escalated == 0` across **all 6 runs**.
    - `plan_ms_p95 < 50.0` ms (report actual value honestly if 271-beam raycast/perception increases tick time vs plan time).

---

## Phase 4 — Dead Code Cleanup, Minor Consistency & Documentation Sync

**Goal:** Remove confirmed dead code, align minor ROS 2 inconsistencies, and bring `docs/FINAL_AUDIT.md` in sync with live code and verified Phase 1–3 results.

### Instructions
1. **Remove confirmed dead code in `core/nrda_fleet/agent.py`:**
   - `_check_deadlock`
   - `_station_active`
   - `_station_taken`
   - No-op branch `if mode == "loading" and self.job: pass`
   - `wfg_yield` branch in `_on_alert` (verify nothing publishes it; update comments in `bus.py` and `Alert.msg` only if safe for message compatibility — do not break `nrda_msgs` field layout).
2. **Align `tf.child_frame_id` parsing** in `ros2_ws/src/nrda_fleet_ros/nrda_fleet_ros/safety_monitor_node.py` to match `edge_agent_node.py` and `lidar_emulator_node.py` (`tf.child_frame_id.split("/")[0].split("::")[0]`).
3. **Sync `docs/FINAL_AUDIT.md` with live code:**
   - Update `AMR01Spec` constants (`v_cruise=1.8`, `a=b=1.2`, `e_decel=1.6`, `v_station=0.9`, `v_reverse=0.6`).
   - Update `AgentConfig.window = 8.0` (noting `Scheduler` default `12.0`).
   - Update test counts to exact observed counts after Phase 4.
   - Replace references to `_check_deadlock` with `_drp_tick`.
   - Update `NEAR_MISS` description (gap-closing derivative `(gap - next_gap) / dt > 0.05`).
   - Update `CommProfile.lossy` formula to match `core/nrda_fleet/bus.py`.
   - Replace §12 benchmark table with the actual Phase 3 / Phase 4 benchmark output.

### Phase 4 Pass Gate (Final Acceptance — ALL required)
- [ ] Full core pytest suite: **0 failures**.
- [ ] ROS 2 pytest suite (sourced): **16/16 passed**.
- [ ] Web console JS heartbeat test: **10/10 passed**.
- [ ] Clean `colcon build` (if `nrda_msgs` or ROS nodes changed) succeeds with **4/4 packages**.
- [ ] Final full benchmark run (`python3 benchmarks/run_scenarios.py --seeds 3 --out audit/phase-4-bench` + `report.py`):
  - `collisions == 0`, `collisions_robot_robot == 0`, `drp_escalated == 0`, `plan_ms_p95 < 50.0` ms, `S1`/`S3` > `120` tasks/h on every seed.
- [ ] AST / grep check confirms `_check_deadlock`, `_station_active`, and `_station_taken` are gone from `core/nrda_fleet/agent.py`.
- [ ] Summary of all changes and exact command outputs recorded in `audit/2026-12-26/REMEDIATION_SUMMARY.md`.
