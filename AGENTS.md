# AGENTS.md — Fast, Flow-First Deadlock-Free Planner Plan (NRDA-FA)

This file is the research-backed, strictly gated implementation contract for upgrading NRDA-FA from a **reactive stop-and-wait** planner into a **fast, flow-first, decentralized planner** that prevents deadlocks by construction and routes around congestion while still moving.

> **Relationship to other docs:**
> - [`AGENT.md`](AGENT.md) tracks the completed/partial remediation phases (Phases 1–4: safety creep fix, rotate-pad fix, DRP backoff preservation, dead-code cleanup, honest metrics).
> - [`REMEDIATION_LOG.md`](REMEDIATION_LOG.md) is the chronological change log where **every phase below must be recorded** after completion.
> - [`audit/2026-12-26/FULL_CODEBASE_AUDIT.md`](audit/2026-12-26/FULL_CODEBASE_AUDIT.md) is the baseline audit.

---

## 1. Codebase Research Findings (Verified on Live Code)

| Finding | Evidence | Design Consequence |
|---|---|---|
| **Only 4/2,160 crossing core cells overlap >1 crossing** | `118` intersections total; only `HB/B[109]`, `HB/A[109]`, `H2/A[109]`, `H2/B[109]` are shared by 2 crossings (where `VE` and `VP` are adjacent). | Atomic `("X:<crossing_name>", 0)` tokens are clean and disjoint on 114/118 crossings; adjacent overlapping pairs must either merge into one super-crossing token or acquire both tokens atomically. |
| **`LaneGraph` is tiny** | `923` move edges, avg edge cost `1.42 s`. | Precomputing a live `edge_pressure` dict once per `_cost_fn()` call from existing gossiped `self.peers` and `self.book.peers` takes **< 0.1 ms** and adds **0 bytes/s** of radio traffic. |
| **Why `A*` piles robots into the same aisle** | `agent._cost_fn()` only reads `edge_extra` (past EWMA learned *after* exiting an edge), `zone_rules`, and `known_obstacles` rotation checks. It is completely blind to where live peers are *right now* or heading in the next 8 s. | Adding live peer occupancy/claim density directly to `_cost_fn()` immediately load-balances `H3/B`, `H4/B`, `VE`, and cross-aisles before queues form. |
| **Why robots stack nose-to-tail** | `obstacle_ahead_l2()` only runs for `known_obstacles`, not stopped peers. Followers wait until stopped, then wait `reroute_wait = 12 s` / `stopped_queue = 6 s`. | Evaluating parallel-aisle reroute / L2 bypass **while moving** (`6–9 m` ahead) prevents queues from forming. |
| **Do NOT blindly slash `patience` or `RUNG_S`** | `agent.py:83` notes `patience = 8.0` previously caused robots to wedge into occupied REST bays. `deadlock.py` notes `RUNG_S = 12.0` caused `16/19` plans to time out. Earlier `padded_zone` fallback in `deadlock.py` regressed `S6_density_10` (reverted). | Keep `patience = 15.0` and `RUNG_S = 20.0` until Phases F1–F3 eliminate most deadlocks. Tighten only **proactive** reaction timers (`bypass_trigger`, `stopped_queue`, `reroute_wait`) after measuring. |
| **Safety layer is already solid** | Live Gazebo run reached `1017.56 s` with `71` delivered, **0 collisions, 0 near misses**; core suite `424+` passing. | **Never weaken L1** (`SafetySupervisor`, `ORCA-DD`, `EmergencyMonitor`, `MotionArbiter`). All changes stay strictly in L2/L3. |

---

## 1.5 Online SOTA Literature Comparison (2024–2026)

| Method | Strengths | Limitations for 20-AMR Warehouse | Fit for NRDA-FA |
|---|---|---|---|
| **PIBT / EPIBT** *(Okumura; 2025 League of Robot Runners winner)* | Ultra-fast (ms), decentralized/local, **provably deadlock-free** on biconnected/cycle graphs via **priority inheritance + backtracking**. | Greedy 1-step horizon → jagged paths, needs global guidance graphs and fallback for deep dead-end pockets. | **Do NOT replace the whole stack with raw PIBT.** Adopt its **priority inheritance** idea for immediate sub-second yielding on blocked cells/crossings instead of waiting for 4 s cycles + 20 s DRP rungs. |
| **RHCR** *(Receding Horizon Conflict Resolution)* | Windowed lookahead prevents bottlenecks before robots enter them; near-optimal inside the window. | Usually centralized or clustered; stalls if deadlock depth exceeds window `H`. | Already conceptually present via our `8.0 s` rolling window; strengthened by **live claim-density `A*` (F1)** and **atomic crossing tokens (F2)**. |
| **SIPP** *(Safe Interval Path Planning)* | Continuous-time, exact safe-interval window booking (no discrete time-step discretization). | Single-agent; multi-agent liveness depends entirely on priority & reservation design. | Already present in `visison/intervals.py` + `scheduler.py`; improved by **green-wave speed scaling (F3)** so robots glide into safe intervals without stopping. |
| **Online Guidance Graphs / Traffic Flow** *(LoRR 2024–2025)* | Shapes flow into highway-like corridors, slashing rotations and corridor congestion with tiny CPU cost. | Needs live feedback so dynamic blockages don't get stale. | **Direct match for Phase F1** (live peer occupancy + claim-density cost in `agent._cost_fn()`). |
| **Action Dependency Graph (ADG)** | Enforces *causal orderings* ("B enters after A clears") instead of rigid wall-clock synchronization under wheel slip/jitter. | Requires causal dependency tracking across replicas. | Already approximated by `claims.py` owner-authoritative precedence; **atomic crossing tokens (F2)** make causal crossing clearance explicit. |

**Conclusion:** Our **hybrid architecture** (`LaneGraph` + **live guidance/density `A*`** + **atomic crossing tokens** + **green-wave speed scaling** + **local priority inheritance** on top of existing `ORCA-DD` / `SafetySupervisor` / `MotionArbiter`) matches the winning pattern in modern warehouse MAPF/AMR systems without throwing away our verified 0-collision safety stack.

---

## 2. Hard Invariants (Never Violate)

1. **Zero safety regressions:** L1 (`core/nrda_fleet/safety.py`, `visison/orca.py`, `visison/emergency.py`, `visison/arbiter.py`) remains the single motor-command writer and final veto.
2. **100% decentralized:** No central dispatcher, no shared memory between `EdgeAgent` instances. Use only existing `/fleet/state`, `/fleet/claims`, `/fleet/alerts`.
3. **One phase at a time:** Do NOT start Phase *F(N+1)* until every pass gate for Phase *FN* is executed and recorded in `REMEDIATION_LOG.md`.
4. **No speculative hacks kept on regression:** If a benchmark metric regresses without clear root-cause justification, revert immediately and record it honestly.
5. **Preserve prior baselines:** Never overwrite `audit/2026-12-26/bench_raw/` or `audit/phase-*-bench/`. Write new runs to `audit/phase-F<N>-bench/`.

---

## 3. Canonical Verification Commands

```bash
# Core tests (ROS-free)
PYTHONPATH=core python3 -m pytest core/tests -q --tb=short

# ROS 2 tests (must be sourced)
bash -c 'source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && python3 -m pytest ros2_ws/src/nrda_fleet_ros/test/test_*.py -q'

# Web console JS heartbeat test
node ros2_ws/src/nrda_fleet_ros/test/test_console_heartbeat.js

# Fast benchmark profile (91 beams, latency 0.0)
python3 benchmarks/run_scenarios.py --seeds 3 --out audit/phase-F<N>-bench

# Realistic Gazebo-like benchmark profile (271 beams, latency 0.1)
python3 benchmarks/run_scenarios.py --realistic --scenarios S1_nominal S2_blockages S5_robot_failure --seeds 2 --out audit/phase-F<N>-bench-real
```

---

## 4. Phased Implementation Plan

### Phase F1 — Live Claim-Density `A*` Cost + Moving-Approach Reroute/Bypass

**Goal:** Stop robots from piling into already-congested cross-aisles (`H3/B`, `VE`) and start diverting around stopped queues **while still moving**.

#### Instructions
1. **Add live density cost in `core/nrda_fleet/agent.py` (`_cost_fn()`):**
   - Once per `_cost_fn()` call, build a lightweight pressure map from live peers (`t - self.peer_heard.get(rid, -1e9) <= self.cfg.peer_timeout`):
     - Stopped peer (`abs(p.v) < 0.05` and `p.mode in MOVING`) on lane `(line, lane)` adds a strong penalty (e.g. `+6.0 s` if `p.waiting_for`, `+3.0 s` otherwise) to edges in that lane stretch.
     - Moving peer claiming lane cell inside `[t, t + 6.0]` adds a modest load-balancing penalty (e.g. `+1.0 s` per peer on that lane edge, capped at `+8.0 s`) so `A*` prefers an open parallel aisle when travel times are close.
   - Keep `A*` fast and deterministic (sort/quantize nothing nondeterministic; do not iterate unordered sets for tie-breaks).
   - Expose a config flag `AgentConfig.live_congestion: bool = True` so unit tests and ablations can toggle it cleanly.
2. **Add moving-approach reroute on congested ahead (`core/nrda_fleet/agent.py`):**
   - When a robot is moving (`mode in MOVING`, `bypass is None`, not in a station/docking) and its current `plan.waits` or upcoming route within `8.0 m` hits a **stopped, waiting peer** (`abs(p.v) < 0.05`, `p.mode in MOVING`, `bool(p.waiting_for)`), trigger an immediate `_reroute()` if an alternate route exists (cooldown `>= 4.0 s` to prevent route thrashing/oscillation).
   - Never trigger oscillation on the final leg to the goal station or inside single-file station pockets.
3. **Add unit tests** in `core/tests/` verifying:
   - Live stopped peer on `H3/B` causes `A*` to pick a parallel cross-aisle when one is open.
   - Cooldown prevents route thrashing when no cheaper alternate route exists.
   - `live_congestion=False` preserves original routing behavior.

#### Phase F1 Pass Gate
- [ ] Core pytest: **0 failures**.
- [ ] ROS 2 pytest (sourced): **16/16 passed**.
- [ ] JS heartbeat test: **10/10 passed**.
- [ ] Full 18-run benchmark (`audit/phase-F1-bench/`):
  - `collisions == 0` and `collisions_robot_robot == 0` across **all 18 runs**.
  - `plan_ms_p95 < 50.0 ms` across **all 18 runs**.
  - `S1_nominal` and `S3_busy`: every seed > `120 tasks/h`.
  - Compare `wait_time_s`, `mission_moving_pct`, `drp_escalated`, and `throughput_per_hour` honestly against `audit/phase-2-bench/`.
- [ ] Record exact changes, metrics, and verdict in `REMEDIATION_LOG.md`.

---

### Phase F2 — Atomic Crossing-Core Reservations (Eliminate Half-Owned Intersections)

**Goal:** Make "Robot A owns half the intersection while Robot B owns the other half" (`AMR_5` vs `AMR_8`) impossible by construction.

#### Instructions
1. **Add atomic crossing-core resource keys in `core/nrda_fleet/lane_graph.py`:**
   - Define `xing_token(name) -> ("X:" + name, 0)`.
   - Resolve the 4 shared boundary cells (`HB/B[109]`, `HB/A[109]`, `H2/A[109]`, `H2/B[109]` between adjacent `VE`/`VP`) deterministically — e.g. merge overlapping crossings into one shared super-crossing token or emit both tokens atomically in sorted order.
2. **Integrate into `core/nrda_fleet/scheduler.py` and `core/nrda_fleet/claims.py`:**
   - Whenever a robot's occupancy interval enters any cell belonging to crossing `name` (`core_cell_map()`), also cover the crossing token `("X:" + name, 0)` for the entire `[t_enter, t_exit]` span through that crossing.
   - Because all crossing cells are covered by one token, `_first_conflict()` automatically holds the second robot at the **legal hold point outside the crossing** until the first robot clears completely.
   - **Important:** Check `ClaimMsg` wire size in `core/nrda_fleet/bus.py` and `ros2_ws/src/nrda_msgs/msg/Claim.msg` (`key` is already a `string`, so `"X:..."` requires **zero** ROS message schema changes!).
   - Also check `core_map` / `tokens` in `claims.py` so DRP anti-relapse tokens work identically on `("X:" + name, 0)`.
3. **Add unit tests** in `core/tests/` verifying:
   - Two perpendicular robots arriving at the same crossing cannot both confirm entry simultaneously.
   - The second robot's hold point lies strictly outside the crossing core (`not in_intersection(...)`).
   - Adjacent `VE`/`VP` crossings sharing cell `109` do not allow simultaneous conflicting entry.
   - A robot physically inside a crossing always keeps precedence to clear it.

#### Phase F2 Pass Gate
- [ ] Core pytest: **0 failures**.
- [ ] ROS 2 pytest (sourced): **16/16 passed**.
- [ ] Full 18-run benchmark (`audit/phase-F2-bench/`):
  - `collisions == 0`, `collisions_robot_robot == 0` across **all 18 runs**.
  - `drp_escalated` reduced vs Phase F1 (target: **`0` across all 18 runs**).
  - `plan_ms_p95 < 50.0 ms` across **all 18 runs**.
  - Verify `bytes_per_robot_s` did not regress significantly.
- [ ] Record exact changes, metrics, and verdict in `REMEDIATION_LOG.md`.

---

### Phase F3 — Green-Wave Approach Speed Scaling (Avoid Brake-to-Zero Stops)

**Goal:** When a crossing or ahead cell frees up shortly after arrival (`0 < delay <= 4.0 s`), smoothly modulate approach speed instead of inserting a full stop (`Leg("wait")`).

#### Instructions
1. **In `core/nrda_fleet/scheduler.py`:**
   - Before calling `_insert_wait(legs, geo, u_hold, wait_for, ...)`, check if:
     - `0.1 < wait_for <= 4.0` s,
     - the conflict is at distance `u_hold >= 1.5` m ahead on straight `move` leg(s),
     - the required average speed `v_green = u_hold / (t_arrival + wait_for - now)` satisfies `0.35 * v_cruise <= v_green < v_cruise`.
   - If so, scale `v_max` on the approach segment(s) down to `v_green` instead of inserting `Leg("wait")`, and re-run the conflict check iteration.
   - If the scaled trajectory still conflicts (or `wait_for > 4.0 s`), fall back cleanly to the existing `_insert_wait()` hold-point logic.
   - Guard behind `Scheduler.green_wave: bool = True` for clean A/B testing.
2. **Add unit tests** in `core/tests/` verifying:
   - A crossing blocked for `1.5 s` ahead at `5.0 m` produces a speed-scaled approach with **zero `Leg("wait")`** and enters strictly after `until`.
   - A crossing blocked for `10.0 s` still falls back cleanly to `Leg("wait")` outside the crossing.
   - `green_wave=False` matches prior behavior identically.

#### Phase F3 Pass Gate
- [ ] Core pytest: **0 failures**.
- [ ] ROS 2 pytest (sourced): **16/16 passed**.
- [ ] Full 18-run benchmark (`audit/phase-F3-bench/`):
  - `collisions == 0`, `collisions_robot_robot == 0` across **all 18 runs**.
  - `drp_escalated == 0` (or honestly report exact count if non-zero).
  - Measurable reduction in `waits` / `wait_time_s` and/or increase in `mission_moving_pct` vs Phase F2.
  - `plan_ms_p95 < 50.0 ms` across **all 18 runs**.
- [ ] Record exact changes, metrics, and verdict in `REMEDIATION_LOG.md`.

---

### Phase F4 — Safe Fast-Cycle Tuning, Realistic Benchmark & Live Gazebo Verification

**Goal:** Safely tighten *only* proactive reaction timers (backed by Phases F1–F3 data), run the realistic 271-beam benchmark profile, verify live in Gazebo, and sync all docs.

#### Instructions
1. **Conservative timer tuning** (one change measured at a time — revert any that increase collisions or escalations):
   - `AgentConfig.bypass_trigger`: test `2.5 → 1.0 s`.
   - `AgentConfig.reroute_wait`: test `12.0 → 6.0 s`.
   - `AgentConfig.deadlock_persist`: test `4.0 → 2.0 s`.
   - **Keep** `patience = 15.0` and `RUNG_S = 20.0` unless measured evidence proves lower values do not regress.
2. **Run realistic 271-beam / 0.1 s latency benchmarks** (`--realistic`).
3. **Rebuild and verify live Gazebo (`./nrda.sh sim scenario:=nominal`):**
   - Run at least `10 min` simulated time; verify via `http://localhost:8080/api/snapshot` that `collisions == 0`, `near_misses == 0`, `drp_escalated == 0`, and no persistent queue stalls form.
4. **Update documentation** (`README.md`, `docs/FINAL_ALGORITHM.md`, `docs/FINAL_AUDIT.md`, `docs/COMPLETE_TECHNICAL_REFERENCE.md`, `docs/TUNING_DISTANCES.md`, `REMEDIATION_LOG.md`) to reflect the exact verified design, parameters, and benchmark numbers.

#### Phase F4 Final Acceptance Gate
- [ ] Core pytest: **0 failures**.
- [ ] ROS 2 pytest (sourced): **16/16 passed**.
- [ ] JS heartbeat test: **10/10 passed**.
- [ ] `colcon build` succeeds cleanly (4/4 packages).
- [ ] Fast + `--realistic` benchmarks: **0 collisions, 0 robot–robot collisions, `plan_ms_p95 < 50 ms`**.
- [ ] Live Gazebo snapshot recorded in `REMEDIATION_LOG.md`.
- [ ] Zero stale parameter references across active docs.

---

## 5. Phase Series G (G1–G4) — Decentralized PC-RHCR (formerly GD-RHCR), PIBT-TP, Admission Control & Perception Hygiene

> **Naming update (`paper-v4-upgrades`, 2026-12-29):** Phase G3's heuristic planner is now **`PC-RHCR`** (`core/nrda_fleet/pc_rhcr.py`; `gd_rhcr.py` kept as a compatibility shim) to avoid colliding with *Group Decentralized RHCR (GD-RHCR)* (DeWeese, Li & Qu, `arXiv:2608.17928`, Aug 2026).

This phase series moves beyond reactive symptom patches to eliminate **capacity cul-de-sac deadlocks** (`pack 1/2/3`), **phantom `lidar:*` obstacles**, and **reactive-only conflict resolution** — while staying **100% decentralized** (zero central server).

### Research Basis
- **GD-RHCR** *(Group Decentralized Rolling-Horizon Collision Resolution)*: Transitive space-time overlap partitioning forms compact local conflict groups (`2–5` AMRs) on demand. A deterministically elected group leader runs a fast windowed Prioritized Planning / PBS-lite solve over horizon `w = 10 s` **while robots are still moving**, preventing deadlocks before they form.
- **PIBT-TP** *(Priority Inheritance with Backtracking + Temporary Priorities)*: Extends priority inheritance to real-world warehouse **dead-ends** (bays, `pack`, `REST_W*`, `charger_*`) by giving exiting robots temporary override priority and propagating priority through blocked chains.
- **Station Admission Control**: Prevents `6–9` robots from simultaneously bidding on/entering the tiny `5 m × 7 m` `pack 1/2/3` corner where no solver can physically back them out.

---

### Phase G1 — Pack/Station Admission Control & Phantom-Obstacle Hygiene
**Files:** `core/nrda_fleet/agent.py`, `core/nrda_fleet/allocation.py`, `core/tests/`
- **Perception hygiene (`agent.py`):**
  1. Widen static-map and `floor_boxes` filter margin (`0.30 m`) so grazing rack corners and known static boxes (e.g., `box_3`) never become `lidar:*` unmapped obstacles.
  2. Widen peer-robot exclusion radius (`1.2 m`) so delayed peer poses never become `lidar:*` pallets.
  3. Local-first confirmation: keep a `lidar:*` detection local after `5` scans (`0.5 s`), and only broadcast `AlertMsg("obstacle", ...)` fleet-wide after `15` scans (`1.5 s`).
- **Admission control (`agent.py` + `allocation.py`):**
  - Track live count of peers targeting/occupying each station (`packing_induct_*` cluster capped at `2` active robots total by default via `AgentConfig.pack_zone_cap: int = 2` so at most 1 docks + 1 stages outside).
  - Add a steep CBBA bid penalty / eligibility gate when the `pack` zone is full (never locks out already-carrying `to_drop` robots).
- **Gate:** Core pytest passes; new unit tests verify phantom filtering + `pack` cap behavior.

### Phase G2 — Decentralized PIBT-TP (Priority Inheritance + Dead-End Temporary Priority)
**Files:** `core/nrda_fleet/claims.py`, `core/nrda_fleet/agent.py`, `core/tests/`
- Add bounded, cycle-safe **priority inheritance** (`effective_priority(rid)`) in `ClaimBook`:
  - Exiting robots inside reverse-approach stations / dead-ends receive temporary exit priority (`+10`) over entering traffic (`PIBT-TP`).
  - When a higher-effective-priority robot is blocked by a peer, the blocker temporarily inherits that effective priority (max hop depth `4`, cycle-guarded) so the head of a chain drains forward cleanly.
- Feature flag: `AgentConfig.pibt_tp: bool = True`.
- **Gate:** Core pytest passes; unit tests verify dead-end exit priority, transitive inheritance, and cycle safety.

### Phase G3 — GD-RHCR (Group Decentralized Rolling-Horizon Collision Resolution)
**Files:** `core/nrda_fleet/gd_rhcr.py` (new), `core/nrda_fleet/agent.py`, `core/tests/test_gd_rhcr.py` (new)
- Implement transitive local conflict group formation over rolling `horizon_s = 10.0` (capped at `max_group = 5` robots).
- Deterministic leader election (lowest `id_key` in group — zero central coordinator).
- Fast windowed Prioritized Planning / PBS-lite over the group's lane/path conflicts:
  - Orders members by `(exiting_deadend, loaded_to_drop, wait_age, priority, -id_key)`.
  - Produces proactive entry-order holds (`hold` / `pass` / `reroute` hints) broadcast via `AlertMsg("gd_rhcr", ...)` **while robots are still moving**, before DRP would ever trigger.
- Feature flag: `AgentConfig.gd_rhcr: bool = True`.
- **Gate:** Dedicated `test_gd_rhcr.py` passes + full core pytest green.

### Phase G4 — Verification, Benchmark vs. F3, Doc Sync & Relaunch
- Run full core pytest + ROS 2 pytest.
- Run `S1_nominal`, `S3_busy`, `S6_density_10` (`--seeds 3`) into `audit/phase-G-bench/` and compare honestly against `audit/phase-F3-bench/`.
- Record exact results in `REMEDIATION_LOG.md`, update `docs/FINAL_ALGORITHM.md` and `docs/FINAL_AUDIT.md`, and relaunch Gazebo (`./nrda.sh sim scenario:=nominal`).
