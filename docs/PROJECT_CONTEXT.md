# NRDAS — complete project context and engineering handoff

Updated: **26 December 2026 (Asia/Kolkata)**. This is a repository context file for the owner and future contributors/assistants. It records the actual local layout, implementation, retained changes, validation history, runbook, known failures and proposed research. It is not a new experiment report. No simulation or test campaign was rerun to create this document.

## 1. Read this first

NRDAS is a warehouse autonomous mobile robot (AMR) fleet platform. Its main strength is integration: task allocation, lane routing, rolling time reservations, continuous local motion, perception, safety intervention, recovery, simulation and an operations console work within one system. Most underlying algorithms are established methods; the integration alone does not prove a new algorithm or superiority to industrial fleets.

The architecture is decentralized at the robot decision layer. Each robot has its own agent, allocator, claim replica, route/schedule, perception state and motion controller. The demo shares a simulated computer and by default hosts four logical agents per OS process. That does not demonstrate physical deployment across twenty independent computers. The gateway issues tasks, exposes controls and aggregates telemetry; it is not the main route planner. Simulator ground truth, the emulator and the evaluation safety monitor are shared simulation infrastructure.

The active checkout contains uncommitted fixes. A **separate frozen checkout** contains the implementation used for the latest systematic validation. Do not reset, clean, overwrite, merge or silently switch either checkout just to simplify the workspace. Do not label historical results as fresh measurements of a different tree.

Known safety failures and packed-queue liveness remain open. The latest post-fix campaign completed, but it was not collision-free. Experimental exclusive task admission is off by default. Research ideas about route-history-guided reverse recovery are proposals, not implemented contributions.

## 2. Names, ownership and purpose

| Name | Meaning in this workspace |
| --- | --- |
| NRDA | Networked Robotic Decentralized Architecture; architecture name used in project discussion |
| NRDAS | Main checkout/project directory name |
| NRDASV7 | Parent workspace holding the active checkout and independent validation checkout |
| NRDA Fleet OS | User-facing integrated fleet platform / console branding |
| NRDA-FA | Fleet coordination integration name used in source descriptions |
| `nrda_fleet` | ROS-free fleet Python package |
| `visison` | Actual Python package spelling for local planning/control; do not casually rename it to `vision` |
| `nrda_core` | ROS/ament package distributing the Python core |
| `nrda_fleet_ros` | ROS nodes, fleet launch and web console |
| `nrda_msgs` | Custom ROS messages |
| `nrds_warehouse_sim` | Legacy warehouse namespace retained in package, model and resource paths; not a second fleet algorithm |

Owner/developer: Raghav Gangrade. The owner reports building the entire implementation. Do not invent contributions for teammates or insert informal team jokes into examiner-facing material. The work began as a college/SIH project and is now being developed personally toward research. There is no current submission deadline. Simulation is preferred; physical robots are optional future work.

Presentation history: an examiner-facing presentation was constrained to 13 slides; Gamma Palais and then Exploded View were requested visual references. Those preferences apply to presentation work, not proof of technical validation. The engineering reference should explain the system and limitations clearly rather than imitate a college report format.

## 3. Absolute workspace locations and which tree to use

| Absolute path | Role |
| --- | --- |
| `/home/raghav/SIH/NRDASV7` | Parent workspace and current tool working directory |
| `/home/raghav/SIH/NRDASV7/NRDAS` | Active development repository; normal launch commands run here |
| `/home/raghav/SIH/NRDASV7/validation_snapshot` | Separate Git checkout with tagged implementation and validation evidence |
| `/home/raghav/SIH/NRDASV7/NRDAS/PROJECT_CONTEXT.md` | This handoff, intended first read for future work |
| `/home/raghav/SIH/NRDASV7/NRDAS/audit/2026-12-09` | Historical audits, remediation stages, diagnostics and rejected candidates |
| `/home/raghav/SIH/NRDASV7/validation_snapshot/validation/2026-12-13` | Latest systematic post-fix campaign artifacts |
| `/tmp/nrda_live_launch/launch.log` | 26 December assistant launch attempt; temporary and may disappear |
| `/tmp/nrda_live_launch/ros_logs` | ROS logs from that attempt; temporary |
| `/opt/ros/jazzy/setup.bash` | Installed ROS distribution setup |
| `~/.nrda/runs/<run_id>.json` | Gateway persisted runs; outside repository |
| `~/.gz` and `~/.gz/sim/log` | Gazebo user data/log locations; outside repository |
| `~/.ros/log` | Usual ROS logging location unless `ROS_LOG_DIR` overrides it |

There are also restricted environment metadata directories in the parent workspace (`.agents`, `.codex`, `.aws`, `.git`). They are not application source directories. Do not inspect credentials or copy account configuration into handoff artifacts. This inventory excludes their contents.

### Git provenance

The active development base has moved past historical snapshot `c2ad181dddc40f6ed085dbfe4db46fbd407ca06c` to Phase H (`3df88e6` on `main`). See `REMEDIATION_LOG.md` and `docs/BENCHMARK_REPORT.md` for current status.
The validated implementation is `86b61e1f127a167f71111a72d930589eede8edf4`, tag `report-validation-2026-12-13` in the validation checkout.
The evidence/documentation revision is `69c5f8b03f1743aa197162ed892da18cfe9aa77d`, tag `report-evidence-2026-12-13`.
The evidence commit adds validation and corrects stale cadence comments; `documentation_equivalence.json` records checks that the listed corrections do not alter runtime semantics. The active checkout can still contain those older comments. Treat configuration and executed code as authoritative over stale prose.

The active tree's tracked diff at this inventory contains 15 changed files, 454 insertions and 92 deletions, before adding this context. Additional untracked source, tests, evidence and report files are enumerated later. Do not attribute every uncommitted byte to the current conversation; the inventory identifies current state rather than reconstructing authorship.

## 4. Technology stack and actual responsibilities

| Technology | Use |
| --- | --- |
| Ubuntu 24.04 / Python | Development and runtime platform; observed Python 3.12 environment, core declares >=3.10 |
| ROS 2 Jazzy / `rclpy` | Per-robot nodes, topics, control and telemetry |
| DDS | ROS middleware discovery and transport; requires accessible network interfaces |
| Gazebo Harmonic / `gz sim` | Physics/world/robot simulation |
| `ros_gz_bridge` / `parameter_bridge` | Gazebo-to-ROS clock, sensor, pose and command bridging |
| RViz2 | Robot/route/map visualization |
| Nav2 map server + lifecycle manager | Static map publication/lifecycle; the fleet does not simply use Nav2 as its main planner |
| NumPy / PyYAML | Numerical operations and site/config loading |
| ament / colcon / CMake / setuptools | Four-package ROS workspace build and Python installation |
| Python HTTP server / threading | Gateway REST API and event stream |
| HTML / CSS / JavaScript | Operations dashboard, no separate npm build established here |
| pytest / Node.js checks | Core/runtime regression suites and dashboard heartbeat assertions |
| Matplotlib and report tooling | Offline plots and engineering report generation; inspect individual script dependencies |
| Git | Active development history plus separately tagged validation evidence |

No trained neural network, training dataset, GPU-based global planner or demonstrated SLAM pipeline is required for the current implementation. Perception uses geometry and tracking/risk models. Do not equate “edge AI” branding with evidence of trained machine learning. Centralized planning also does not inherently require GPUs.

## 5. Runtime architecture and full execution chain

1. **Site loading.** `Site` loads collision geometry, named stations, fleet spawns and AMR dimensions from the warehouse package. Station poses are checked against the oriented body; adjustments are recorded. The geometric world and lane graph matter more to planning than the visual mesh alone.
2. **Task release.** The gateway can release automatic scenario work or operator tasks. Robots receive task definitions. Explicit robot assignment restricts eligibility; ordinary tasks enter the distributed auction.
3. **Allocation.** Each agent's CBBA-based allocator computes lane-distance costs, maintains a small bundle and exchanges winner/bid state. Allocation agreement is separate from permission to physically start a task. Optional task admission adds that permission step.
4. **Mission state.** A job produces legs to pickup, loading dwell, delivery, unloading, and then parking or another job. Charging is available when the battery model is enabled. Cargo custody must survive faults.
5. **Global lane route.** The lane graph provides directed geometric connectivity and station approaches. A* chooses routes with constraints/congestion information; it is not a globally optimal joint fleet solver.
6. **Rolling schedule.** The scheduler books lane, station and free-space resources over a finite horizon. Claims are replicated over the peer bus; deterministic precedence resolves local conflicts. State of the current physical body must not be mistaken for a future route cell.
7. **Local maneuvers.** Blockages may trigger bypass, rerouting, standoff handling or coordinated backoff. The local planner generates smooth candidate trajectories and searches feasible departure intervals against occupancy.
8. **Deadlock/recovery.** Wait-for edges describe blockers. Bounded online cycle witnesses detect cyclic dependencies; persistent noncyclic stalled chains are considered separately. DRP elects a coordinator for a local incident and issues staged actions. Detecting a cycle or issuing a plan is not successful physical recovery.
9. **Tracking and arbitration.** Motion intents compete through an arbiter: operator control above emergency, fleet recovery and ordinary planning. The controller follows a time-scaled reference under differential-drive limits. ORCA influences local avoidance under the implementation's neighbor-selection assumptions.
10. **Final protection.** Pause/E-stop/fault gates request braking, and raw-scan safety filters the command after arbitration. Braking is acceleration-limited; an E-stop flag is not instantaneous physical disappearance of velocity.
11. **Evaluation and visibility.** Truth-based footprint checks report contacts independently of route intent. Agent diagnostics, task events and safety events feed the ledger, gateway, dashboard and saved run.

### Decentralized does not mean infrastructure-free

Agent decisions are local, but useful coordination depends on communication, common site knowledge and assumptions about freshness. The dashboard/gateway, simulation clock, map resources and evaluation monitor are shared services in this demo. No demonstrated guarantee covers arbitrary partitions, Byzantine messages or every simultaneous failure. A local incident coordinator is compatible with decentralization; it does create a temporary coordination dependency.

The reason to retain decentralization should be tested: continued useful local cooperation during coordinator/uplink failures, bounded onboard compute, or a deployment requirement. Centralized/hybrid/decentralized versions need matched workloads, compute budgets and failure models before claiming one is best. For a single warehouse with stable connectivity, a hybrid design remains a reasonable comparator.

## 6. Algorithm map, assumptions and limits

| Mechanism | Implementation / purpose | Important boundary |
| --- | --- | --- |
| CBBA | `cbba.py`, `allocation.py`; distributed bundle bidding with lane-distance costs | Auction convergence assumptions do not automatically grant exclusive execution during partitions |
| A* / lane graph | `lane_graph.py`; route generation on warehouse lanes and station connections | Not complete joint continuous fleet optimization |
| Rolling time reservations | `scheduler.py`, `claims.py`; short-horizon resource occupancy | Replicated claim views are not an atomic distributed reservation transaction |
| Claim precedence | `claims.py`; occupied-state priority and deterministic ordering | Agreement from identical inputs does not prove identical inputs under communication faults |
| Quintic local bypass | `bypass.py`, `visison/planner.py`, `kinematics.py` | Finite candidate family; feasible chosen trajectory is not a global optimum |
| Forbidden departure intervals | `visison/intervals.py`, `reservation.py` | Exact interval operations apply to the modeled candidate and discretization/occupancy assumptions |
| Wait-for graph | `waitgraph.py` | Offline exhaustive cycles can grow exponentially; online code uses bounded witnesses |
| DRP / backoff | `deadlock.py`, agent integration | Recursive blocker pushes resemble priority inheritance, but do not inherit the PIBT theorem for arbitrary warehouse geometry |
| Standoff / chain yielding | `standoff.py`, `visison/standoff.py` | Escape space and safe rejoin are necessary; no universal deadlock-free guarantee |
| ORCA-style avoidance | `visison/orca.py`, `_orca_inputs` | Disc/local velocity assumptions, filtering and rectangular-body execution must be validated independently |
| Predictive crossing guard | `safety.py`, `_crossing_risk` | Fresh peer state, approximately constant heading/translation; misses outside-model cases remain possible |
| Lidar protection | `safety.py`, `perception.py`, `raycast.py` | Occlusion, latency, stopping distance and unobserved geometry still matter |
| Geometric tracking/risk | `visison/tracking.py`, agent perception | Model-based uncertainty estimation, not learned scene understanding |
| TaskAuthority | `ownership.py` | Experimental fixed-roster, in-memory exclusivity, sacrificing availability; off by default |

The historical description “PIBT fallback” should be explained carefully. PIBT search backtracking is undoing a tentative assignment, not driving a robot physically backward. NRDA's existing backoff planner already recursively considers blockers and executes deeper moves first. Calling a new variant “reverse PIBT” does not establish novelty.

## 7. Important configuration and timing

`AgentConfig` defaults in the active source:

| Setting | Value | Interpretation |
| --- | --- | --- |
| `control_dt` | 0.05 s | 20 Hz control |
| `plan_period` | 0.33 s | About 3.03 Hz moving plan cadence; idle scheduling can use 1 s |
| `bid_period` | 0.5 s | About 2 Hz auction step |
| `state_period` | 0.15 s | About 6.67 Hz state/heartbeat, not the stale 10 Hz comment |
| `window` | 8 s | Rolling planning window |
| `tau` | 0.6 s | Scheduler configuration; inspect its exact use before retuning |
| `peer_timeout` | 3 s | Peer freshness timeout; does not certify physical space is free |
| `bypass_trigger` | 2.5 s | Local bypass considered before DRP persistence threshold |
| `deadlock_persist` | 4 s | Persistent cycle threshold |
| `reroute_wait` | 12 s | Scheduled wait before considering reroute |
| `chain_timeout` | 20 s | Persistent stalled-chain handling |
| `patience` | 15 s | Booking impatience behavior; not permission to ignore physical bodies |
| `station_wip` | 4 | Station approach work-in-progress cap |
| `arrive_tol` | 0.15 m | Arrival tolerance; body clearance still matters |
| `battery_model` | false | Batteries do not deplete by default |
| `battery_low/resume/min_task` | 0.30 / 0.92 / 0.40 | Thresholds when battery model is enabled |
| `latency` | 0 s core default | ROS node normally supplies 0.1 s actuation latency |
| `orca`, `safety`, `bypass`, `wfg`, `congestion_learning` | true | Enabled core features |

Claims are sent on signature changes or a 1-second keep-alive checked during planning, not a universal fixed 4 Hz stream. AMR body is approximately 1.2 m × 0.78 m with differential drive; cruise setting is 1.8 m/s, reverse about 0.6 m/s. Exact acceleration, angular and sensor parameters belong to `amr.py`, model SDF and effective runtime configuration.

Site configurations live in `ros2_ws/src/nrds_warehouse_sim/config`, **not** `nrda_fleet_ros/config/fleet.yaml` (that latter file does not exist). `nrda_fleet_ros/config` holds visualization configuration. Changing spawn roster, warehouse geometry, lane directions or station approach can alter safety and liveness; preserve effective copies with experiments.

The standard benchmark uses a 91-beam CPU lidar model. Earlier richer stress tests used 271 beams and 100 ms actuation latency. Live `sensor_profile:=light` uses the CPU lidar emulator; Gazebo sensor profiles can require GPU rendering. Never compare these backends as identical physics/sensing experiments.

## 8. Retained implementation changes and why they were made

These changes are supported by source diffs and the audit records. Historical stages had different test counts; later sections identify the latest consolidated evidence.

### 8.1 Operator control and health

- Pause and E-stop retain independent state. Releasing E-stop no longer releases a still-active pause.
- The final motion gate checks pause, E-stop and inability to move independently of the upstream arbiter state.
- Unknown fault strings now map to `MOTION_FAILURE` rather than `HEALTHY`.
- Faults after cargo pickup preserve job custody and resume the correct mission phase when cleared. Cargo-free work can be released on an explicit pre-pickup motion fault.
- These are fail-closed control improvements. Silent-owner failover is not implemented by assuming silence means failure.

Files: `agent.py`, `health.py`; regressions in `test_audit_regressions.py`, ownership and mission tests.

### 8.2 Communication model calibration

`CommProfile.lossy()` now validates loss in [0,1] and calibrates the good/bad Markov channel's stationary drop probability to the requested value. The former “20%” profile produced about 31% stationary loss. A post-remediation 50,000-message probe measured about 20.22%. This is a simulation channel correction, not a measurement of Wi-Fi reliability.

File: `bus.py`.

### 8.3 Cycle correctness without online combinatorial explosion

The old DFS/back-edge approach missed valid elementary cycles in an independent exhaustive oracle (157 disagreements among 500 graphs). `find_cycles()` now enumerates exact elementary cycles with canonical roots and reachability pruning for analysis. Runtime agent recovery uses `cycle_witnesses()` so dense graphs do not require exhaustive cycle enumeration. Online witnesses are not a list of every possible simple cycle.

Files: `waitgraph.py`, agent call sites, audit regressions.

### 8.4 Collision response and crossing peers

The first crossing revision broadly admitted angular peers to ORCA, but its throughput cost was unacceptable. The retained refinement admits moving, converging crossing peers outside the normal lane band and avoids applying the follower-behind exclusion to those crossing peers.

An additional predictive crossing brake checks fresh peer poses/velocities on each control tick, extrapolates age, computes rectangular constant-translation conflict time and includes reaction/actuation/braking allowance. It submits an emergency brake without waiting for a lidar track to enter the lane band. Diagnostics record the selected crossing peer and safety reason.

Historical seed-44 ownership-on contact was removed in a subsequent six-trial crossing campaign. This does not close the later stationary/angled-neighbor exclusion case. The predictor is not a general rotating-body safety proof.

Files: `agent.py`, `safety.py`, `test_crossing_safety.py`.

### 8.5 Task custody and optional admission

`Allocator.active` stores owner, original order and picked status after a task leaves the auction. Only the current owner can release an unpicked task. Active/done tasks are filtered from auction reconciliation so they are not accidentally resurrected.

`TaskAuthority` assigns each task to one authority robot using stable SHA-256 hashing over a fixed roster. Exclusive grants bind task, owner and request nonce; duplicate requests are idempotent. Release/complete retries, retired nonces and completed sets reject delayed or reordered messages. Nonces must be exact positive float64 integers (at most 2^53−1) because the reused wire field is floating-point.

The authority is not replicated durable consensus. No timeout steals a grant. An isolated owner/authority may stall work indefinitely. Restarts and roster changes require external fencing and a fresh run; this code does not perform that automatically. Retired/completed memory grows. No message authentication or Byzantine protection is established. Admission protects task starts under its assumptions, not motion safety. ROS supplies the same whole-fleet roster even when agents share a process.

Files: `ownership.py`, `allocation.py`, `agent.py`, `sim2d.py`, fleet launch and edge node, `test_ownership.py`.

### 8.6 Truthful metrics and completion semantics

- Near misses now require closing footprint gap, estimated with a short projected step; divergent nearby robots are not counted just because relative speed is nonzero.
- DRP recovery attempts are separated from reported resolved incidents, timeouts, escalations and in-flight work.
- `mission_engaged_pct` distinguishes mission state occupancy from `mission_moving_pct`; legacy `utilisation_pct` still means engaged, including waits.
- A minimum nonoverlap gap statistic excludes overlapping pairs/static contacts and is not a global clearance guarantee.
- The ledger preserves the coordinator's actual completion reason rather than automatically claiming the priority robot “got through.”

Files: `safety_monitor.py`, `metrics.py`, `benchmarks/run_scenarios.py`, DRP metric tests.

### 8.7 Live AMR_5 stall investigation and retained recovery fixes

Operator snapshots showed AMR_5 on the same pickup task, moving only 0.0412 m between 575.61 s and 692.26 s (116.65 simulated seconds). Initial waits included AMR_5 ↔ AMR_20; later reporting involved a lidar/floor-box blocker. Four default floor boxes were absent from preceding nominal benchmarks. Two snapshots do not rule out intermediate motion.

Retained changes track actual peer translation/rotation, so a fresh heartbeat and `to_pickup` label no longer prove queue-head progress. An unchanged active head can be classified as stalled. DRP completion now requires a broken cycle plus physical yielding/priority movement, and requested backoffs must reach displacement tolerance.

Two tempting approaches were tested and removed: timer-based bypass around a healthy active task owner (one candidate increased completed work but collided), and extra queue-clearance/reverse protocols that did not establish safe complete escape. Their artifacts remain historical rejected candidates. **Packed-queue liveness is still unresolved.** Better detection and accounting do not establish successful coordinated clearance.

Files: `agent.py`, `test_stalled_queue.py`, `test_drp_rungs.py`; investigation in `audit/2026-12-09/live-deadlock/INVESTIGATION.md`.

**26 December live follow-up:** a fresh Gazebo run reproduced a sustained
AMR_11/AMR_17 crossing stall. The preferred yielder could not reverse into static
geometry, while fallback rerouting retained its blocked first leg. The retained
planner now checks the opposite priority for a two-member D2/D3/D6 encounter
outside the existing station/single-file branches, using the same backoff checks.
A captured-pair 90 s experiment left the original pair stationary but allowed the
changed pair to reach both destinations with zero recorded collisions. Timeout
transitions now advance the rung on receivers without issuing success tokens,
and takeover timing starts at plan expiry. A full-rung hold candidate caused new
live stalls and was rejected; the original hold-release behavior is retained.
Slow predictive crossing-brake dependencies are now advertised to the wait graph,
and A* turn costs reject rotating-body overlap with reported static obstacles.
Captured mutual-braking and P04 pallet-approach probes reached their original
destinations with zero recorded collisions after those fixes.
This fixes specific mechanisms, not arbitrary packed-queue liveness. Current
protocols, source hashes and measured results are recorded in
`audit/2026-12-26/live-deadlock/README.md`; distinguish its retained and rejected
runs from the older tagged validation campaign.

### 8.8 Runtime diagnostics and persisted postmortems

ROS diagnostics now expose actual command, measured velocity, arbiter owner/gates, waits, crossing peer, safety reason, pose/odom age, plan authority, first wait/leg and latest event. The gateway subscribes to `/diagnostics`, retains control context per robot and includes the full snapshot in saved runs. Snapshot acquisition happens before taking the non-reentrant ledger lock to avoid recursive lock acquisition.

Files: `edge_agent_node.py`, `gateway_node.py`, `test_run_diagnostics.py`.

### 8.9 Build location and grouped-node naming

Generated CMake state had pointed to the old `/home/raghav/Downloads/NRDASV7` checkout. Historical generated build/install/log outputs were preserved and regenerated at the current SIH path. Normal and clean four-package builds subsequently passed.

The current grouped-agent launch intentionally has no global `name=` remap; such a remap would rename every node created in the process. Each logical node should name itself `/AMR_i/edge_agent`. The grouped-name correction is present in the inspected source, but a fresh successful live graph has not verified it. It predates the current tracked launch diff, which adds task admission wiring.

## 9. Validation history: use the correct snapshot

| Stage | Evidence and interpretation |
| --- | --- |
| Original audit, Dec 9 | 362 core / 14 ROS tests; line 82.85%, branch 72.13%; independent failures despite passing suite |
| Stage-one remediation | 373 core; packet-loss, controls, cycles, custody, metrics, refined crossing change |
| Ownership prototype stage | 391 core / 14 ROS; partition exclusivity probes, plus a confirmed seed-44 motion collision |
| Predictive crossing stage | 396 core / 14 ROS; six matched short trials contact-free, mixed throughput |
| Retained live-stall fixes | 404 core / 16 ROS / 10 JavaScript assertions; queue escape still unproven |
| Tagged Dec 13 verification | Fresh coverage, 18 canonical trials, ten paired seeds, historical replay and remaining-contact diagnosis |
| Dec 26 assistant launch | Incremental build completed; live Gazebo/bridge exited due interface/log access errors; no running demo confirmed |

### Latest systematic evidence

Evidence root: `../validation_snapshot/validation/2026-12-13/` relative to the active project.

- Core: 404 passing tests; ROS runtime Python: 16 passing; dashboard heartbeat: 10 JavaScript assertions.
- Fresh executable line coverage: 7,145 / 8,531 = approximately **83.75%**.
- Fresh branch exits: 2,857 / 3,886 = approximately **73.52%**.
- Core coverage does not cover all live DDS, physics, GUI or network behavior.
- Four-package ROS build passed. Live discovery/physics campaign did not succeed in this assistant environment.
- Historical seed-42 AMR_5/AMR_11 independent SAT replay: 140 sampled frames, zero overlaps in the fixed replay versus 50 previously. That specific regression is improved; it does not certify the fleet.

### Canonical post-fix 18 trials

Six scenarios × seeds 1–3, 600 simulated seconds each. Rates use completed tasks × 3600 / 600, not a different ledger time window. Three-seed intervals remain very wide and are retained honestly.

| Scenario | Mean tasks/h | 95% half-width | Collision events | Robot–robot events |
| --- | ---: | ---: | ---: | ---: |
| S1 nominal | 224 | 149.30 | 0 | 0 |
| S2 blockages | 180 | 232.82 | 2 | 0 |
| S3 busy | 224 | 318.74 | 1 | 1 |
| S4 lossy communications | 222 | 64.97 | 0 | 0 |
| S5 robot failure | 162 | 194.91 | 0 | 0 |
| S6 density 10 | 138 | 180.71 | 1 | 0 |

Four canonical collision events remain. Two coincide with injected-obstacle activation; keep them in totals and explain the injection model rather than excluding them. S6 includes contact with static `ops_glass_290`.

### Ten-seed paired adaptive-coordination ablation

20 robots, S1 nominal, 600 s, 91 beams, zero modeled actuation latency. Full enables bypass, wait-graph recovery and congestion learning; restricted disables those three while retaining CBBA, geometry, motion limits, ORCA and raw-scan safety. Seeds 1–10 are paired.

Full mean: **213.6 tasks/h**. Restricted: **148.2 tasks/h**. Mean difference **65.4 tasks/h**, paired t interval approximately **17.33 to 113.47**. Ratio-of-means gain **44.1%**, exploratory paired bootstrap 95% interval **18.4% to 74.0%** (20,000 draws). Full had one collision; restricted had zero.

This is an internal feature ablation, not a commercial-system or nearest-task baseline. The gain interval does not establish an at-least-20% improvement, and the collision prevents interpreting it as a safe superiority result. Eighteen canonical + twenty paired trials = thirty-eight trials and five recorded collision events across those two campaigns.

### Remaining S3 contact: independently diagnosed

S3_busy seed 2, AMR_4/AMR_20, first reported event around 514.2 s. Independent diagnosis observed overlap in 116 of 200 sampled frames with maximum penetration about **20.3347 mm**. These are samples of a sustained encounter, not 116 independent collision events.

At the independently inspected contact, `_orca_inputs` excluded a stopped angled neighbor: lateral center offset **0.980269 m**, fixed lane-band threshold **0.6 m**, combined projected half-width about **0.998806 m**. The moving crossing exception requires peer speed above 0.1 m/s, so this stopped peer was excluded. This is a confirmed contributing exclusion, not proof of every upstream causal step. No repair of this defect is claimed in this context.

### Reproducibility limits

`PYTHONHASHSEED` was unset in earlier experiments; candidate enumeration may be sensitive to unordered iteration. That is a reproducibility risk, not an established explanation for a particular failure. Fix hash/random seeds, workload RNG, map/config versions and code revision before future matched experiments. Preserve collided trials and failed probes. A short finite contact-free run is not proof of collision freedom.

## 10. Live launch and terminal-access status

On 26 December a headless demo launch was attempted from the active repository:

```bash
ROS_LOG_DIR=/tmp/nrda_live_launch/ros_logs ./nrda.sh sim \
  scenario:=demo gui:=false rviz:=false open_browser:=false
```

The wrapper's incremental build succeeded and launch started infrastructure nodes. Gazebo and the bridge exited 255; shutdown followed because Gazebo was required. Logs repeatedly showed `getifaddrs: Operation not permitted` and Gazebo could not open files under `~/.gz`. The dashboard endpoint did not respond. No successful fresh live ROS graph, grouped-agent naming test or GUI screenshot was obtained. The failed attempt is stopped, not a running demo.

**Later 26 December authorized live investigation:** Gazebo GUI, the dashboard
and all 20 agents started successfully. Final run `deadlock_verified_20261226`
was observed through 444.4 simulated seconds with 35 completed tasks,
0 recorded collisions, 8 resolved recoveries and 0 escalations.
The final core/runtime/dashboard checks passed (413 / 16 / 10). The matched
600-second 2-D stress replay still had four escalations and two open incidents.
See `audit/2026-12-26/live-deadlock/README.md` for source provenance, retained
fixes, rejected candidates and the distinction between these experiments.

These are observed execution-environment failures, not established NRDAS code defects. Local file access/build capability does not imply unrestricted control of the user's desktop or network. Full terminal access settings, where available, must be changed through the host app/session; a separate unrestricted CLI is a separate session. Do not claim permissions changed without checking the active environment. Do not edit global security policy or run privileged commands as an implicit “fix.”

## 11. Launch, build, test and diagnostics runbook

Run from the active repository. The wrapper sources ROS and the built overlay itself.

```bash
cd /home/raghav/SIH/NRDASV7/NRDAS
export NRDA_ROOT="$PWD"
./nrda.sh build
```

Full automatic demo (Gazebo GUI, RViz and browser):

```bash
./nrda.sh sim scenario:=demo
```

Lower graphics load, retain dashboard and normal physics:

```bash
./nrda.sh sim scenario:=demo gui:=false rviz:=false
```

Headless without opening a browser, three independent agent processes:

```bash
./nrda.sh sim scenario:=demo robots:=3 agents_per_process:=1 \
  gui:=false rviz:=false open_browser:=false
```

Manual-task session and optional Gazebo lidar:

```bash
./nrda.sh sim scenario:=none
./nrda.sh sim scenario:=demo sensor_profile:=fleet
```

These are alternative sessions, not commands to run simultaneously. Every `sim` first calls `stop_all`, which terminates matching Gazebo, bridge, agents, gateway, lidar, monitor, viz, static-frame and RViz processes; surviving Gazebo/agents may receive SIGKILL. It then rebuilds incrementally and launches. Do not restart a user's active simulation casually. Dashboard: `http://localhost:8080`.

```bash
./nrda.sh stop
./nrda.sh test -q
./nrda.sh bench --quick
```

`test` runs core pytest and then explicitly named runtime Python test files under a sourced ROS environment. Unsourced runtime collection may skip imports; a skipped run is not a pass. The wrapper does not execute the JavaScript heartbeat file, so run it separately:

```bash
node ros2_ws/src/nrda_fleet_ros/test/test_console_heartbeat.js
```

Benchmark with explicit output to avoid replacing historical results:

```bash
python3 benchmarks/run_scenarios.py \
  --scenarios S1_nominal S2_blockages --seeds 5 --workers 2 \
  --out /tmp/nrda_new_benchmark
```

`--seeds 5` means seeds 1–5, not a single seed numbered 5. `--quick` forces S1/S2 with two seeds. The scenario runner catches per-job exceptions and prints failures; verify expected trial count and JSON completion rather than trusting process exit alone. `--no-lidar` changes safety conditions and must be labeled explicitly. The wrapper's report script uses its own input defaults; a custom output path requires inspecting report arguments before generating a summary.

For direct ROS tools in a separate terminal:

```bash
source /opt/ros/jazzy/setup.bash
source "$NRDA_ROOT/ros2_ws/install/setup.bash"
ros2 node list
ros2 topic list
ros2 topic hz /fleet/state
ros2 launch nrda_fleet_ros fleet.launch.py --show-args
curl -fsS http://localhost:8080/api/fleet
curl -fsS http://localhost:8080/api/kpi
```

`topic hz /fleet/state` sees aggregate traffic across agents; do not interpret it as the per-robot publication rate. Do not treat an empty graph after DDS permission errors as successful startup. For experiments use unique run IDs and preserve launch/build logs.

### Launch defaults

| Argument | Default |
| --- | --- |
| `robots` | `'20'` |
| `scenario` | `'none'` |
| `seed` | `'1'` |
| `run_id` | `default_run_id` |
| `sensor_profile` | `'light'` |
| `gui` | `'true'` |
| `gui_delay` | `'8.0'` |
| `sim_speed` | `'1.0'` |
| `rviz` | `'true'` |
| `console` | `'true'` |
| `port` | `'8080'` |
| `open_browser` | `'true'` |
| `on_collision` | `'stop_pair'` |
| `comm_loss` | `'0.0'` |
| `task_admission` | `'false'` |
| `agents_per_process` | `'4'` |

Default grouping is four agents per process (20 agents → five hosting processes). One process per robot uses `agents_per_process:=1`. A process crash in grouped mode affects more than one robot. Simulation startup delays robot brains until spawning completes; the browser opens later. `scenario:=none` is the default, so stationary idle robots without tasks can be normal.

Experimental admission opt-in:

```bash
./nrda.sh sim scenario:=demo task_admission:=true
```

All agents need identical fixed membership and enablement. No individual restarts or roster changes inside an admission experiment.

## 12. ROS interfaces and web operations

| Topic | Role / message |
| --- | --- |
| `/fleet/state` | `RobotState`: peer pose, speed, mode, health, wait edges, display path and heartbeat |
| `/fleet/claims` | `ClaimSet`: resource-time claim snapshot |
| `/fleet/bids` | `Bid`: CBBA winner/bid reconciliation |
| `/fleet/tasks` | `Task`: released/cancelled work, transient-local delivery |
| `/fleet/task_events` | `TaskEvent`: progress, pickup, completion and owner release |
| `/fleet/alerts` | `Alert`: recovery, risk, obstacles and experimental ownership messages |
| `/fleet/control` | `Control`: pause, E-stop, fault, zone and operational directives |
| `/fleet/safety_events` | `SafetyEvent`: evaluated incidents |
| `/fleet/obstacles` | `ObstacleList`: console-injected obstacles |
| `/diagnostics` | Per-agent command/stop/postmortem context |
| `/nrda/ground_truth` | Gazebo pose bridge used by simulator infrastructure |

Exact QoS/type conversion is in `nrda_fleet_ros/common.py` and `.msg` files. Do not infer an end-to-end delivery guarantee solely from “reliable” QoS. Robot-state display paths are truncated, not complete timed fleet trajectories (agent path up to about 40 points; gateway views further trim them). They cannot serve as a certified last-global-plan snapshot for a new recovery protocol.

Common read endpoints: `/api/site`, `/api/stream` (SSE), `/api/fleet`, `/api/robots/{id}`, `/api/tasks`, `/api/kpi`, `/api/safety/events`, `/api/safety/summary`.
Writes include task creation/cancellation, robot mode, fleet pause/E-stop/release, zone rules, obstacle injection/removal and safety-event acknowledgment. Inspect `gateway_node.py` for exact routes/payloads. If `api_token` is set, write calls require `X-NRDA-Token`. This is an application control, not evidence of audited production network security. Avoid exposing the operator API publicly without an explicit deployment/security design.

Claim keys include lane/direction cells such as `V05/A`, station keys `S:<station>` and free-space cells `F:<i>` with cell index. Lane cells are approximately 0.5 m and free-space cells 0.25 m. Bookkeeping resolution does not replace continuous oriented-body collision checks.

## 13. Directory guide and source navigation

| Directory/file | Contents and how to use it |
| --- | --- |
| `core/nrda_fleet` | Mission, routing, allocation, claims, recovery, sensors, safety and 2-D fleet simulation |
| `core/visison` | Local trajectories, intervals, models, arbiter, tracking and ORCA |
| `core/sim` | Standalone aisle simulation / local algorithm experiments |
| `core/tests` | Core regressions; see complete test-file list below |
| `core/setup.py`, `package.xml` | `nrda_core` packaging and dependencies |
| `ros2_ws/src/nrda_fleet_ros/nrda_fleet_ros` | ROS adapters/nodes; core logic should remain testable without ROS |
| `ros2_ws/src/nrda_fleet_ros/launch` | Integrated fleet launch and arguments |
| `ros2_ws/src/nrda_fleet_ros/web` | Dashboard HTML/JS/CSS |
| `ros2_ws/src/nrda_fleet_ros/test` | Runtime/pose/obstacle/diagnostic and JS heartbeat tests |
| `ros2_ws/src/nrda_msgs/msg` | Eleven custom message definitions |
| `ros2_ws/src/nrds_warehouse_sim/config` | Fleet spawns, lanes, stations, floor obstacles, RViz and legacy bridge configuration |
| `ros2_ws/src/nrds_warehouse_sim/launch` | World assembly and dynamic bridge config generation in `fleet_utils.py` |
| `ros2_ws/src/nrds_warehouse_sim/models` | Robot, warehouse, lidar proxy, charger and parking assets/SDF/meshes |
| `ros2_ws/src/nrds_warehouse_sim/worlds` | Gazebo world SDF |
| `ros2_ws/src/nrds_warehouse_sim/maps` | Occupancy image and map metadata |
| `ros2_ws/src/nrds_warehouse_sim/scripts` | Frame publication and mesh/proxy preparation tools |
| `ros2_ws/build`, `install`, `log` | Generated build/overlay/log outputs; absolute paths may become stale after moving checkout |
| `benchmarks/scenarios` | Six standard YAML workload/fault definitions |
| `benchmarks/results/raw` | Historical per-trial JSON; do not silently overwrite |
| `benchmarks/results` | Historical summary tables and plots |
| `audit/2026-12-09` | Investigation evidence by stage; later results supersede only the matching earlier claim |
| `docs` | Architecture, interfaces, algorithms, safety/runbooks and historical technical references |
| `docs/report` | Earlier Typst report, PDF and editing/build scripts; not all scripts form a single maintained build pipeline |
| `docs/report_assets`, `docs/images` | Figures and recorded screenshots; old screenshots are not fresh evidence |
| `docs/research` | Research specification/proposals |
| `docker` | Dockerfile; container availability does not establish GUI/DDS passthrough correctness |
| `.claude` | Existing assistant metadata/config; do not treat as robot runtime code |
| `nrda.sh` | Main build/sim/test/bench/stop entry point |
| `blocked_snapshot*.json` | Operator-provided snapshots used for the stall investigation |

The static ten-robot `config/bridge.yaml` is legacy. The active bridge mappings are generated by `fleet_utils.bridge_config`. Use one parameterized robot mapping when documenting them, rather than duplicating a table for every AMR.

### Main source modules: actual docstring summaries and entry symbols

The following index is generated from the inspected active Python source. It records module-level entry symbols, not invented explanations for every private helper. Open the named module and its callers for a change. Line numbers refer to this inventory snapshot and may shift.

#### `core/nrda_fleet`

- **`__init__.py`** — NRDA-FA: decentralised edge-AI fleet coordination for warehouse AMRs.
- **`agent.py`** — The edge agent: everything one AMR runs on board (NRDA-FA layers L1-L5).
  Entry symbols: `AgentConfig` (L64), `AgentStats` (L106), `EdgeAgent` (L126).
- **`allocation.py`** — NRDA-FA layer L4: decentralised task allocation with CBBA.
  Entry symbols: `StationDistances` (L36), `LaneCBBAAgent` (L77), `Allocator` (L89).
- **`amr.py`** — AMR-01 tote transporter: one place for every physical parameter.
  Entry symbols: `LidarMount` (L20), `AMR01Spec` (L30).
- **`bus.py`** — Peer-to-peer messages between edge agents, and the in-process bus used by the 2-D simulator.
  Entry symbols: `RobotStateMsg` (L23), `ClaimMsg` (L47), `BidMsg` (L60), `TaskMsg` (L73), `TaskEventMsg` (L88), `AlertMsg` (L97), `ControlMsg` (L111), `SafetyEventMsg` (L121), `to_json` (L147), `from_json` (L151), `size_of` (L160), `PeerBus` (L174), `CommProfile` (L181), `SimBus` (L209).
- **`bypass.py`** — NRDA-FA layer L2: local coordination with the visison bypass planner.
  Entry symbols: `AisleRobot` (L52), `LaneGraphRerouter` (L95), `BypassSession` (L148), `obstacle_in_frame` (L229), `try_bypass` (L234), `obstacle_ahead_l2` (L265), `_stopped_blocker` (L285), `_other_lane_obstacles` (L315), `lane_obstacle_ahead` (L334).
- **`cbba.py`** — Consensus-Based Bundle Algorithm (CBBA): decentralised task allocation.
  Entry symbols: `CBBAConfig` (L24), `CBBALocalState` (L37), `CBBAAgent` (L50).
- **`claims.py`** — Owner-authoritative, gossiped space-time claims (NRDA-FA layer L3).
  Entry symbols: `Claim` (L47), `PeerClaims` (L63), `precedence_key` (L73), `ClaimBook` (L79).
- **`deadlock.py`** — Deadlock Resolution Protocol (DRP): coordinated, rule-based recovery from fleet deadlocks.
  Entry symbols: `Member` (L52), `is_single_file_member` (L72), `Move` (L84), `DRPPlan` (L92), `deadlock_group` (L126), `classify` (L144), `_body` (L174), `corridor` (L178), `_hits` (L204), `cycle_members` (L211), `_yielder` (L235), `plan_backoffs` (L245), `make_plan` (L304), `zone_boxes` (L392), `ProgressWatch` (L397).
- **`geom.py`** — 2-D geometry helpers: oriented boxes, a spatial index, circle and sweep tests.
  Entry symbols: `wrap` (L24), `NamedBox` (L29), `inflate` (L44), `aabb` (L48), `point_box_distance` (L53), `segment_hits_box` (L63), `circle_hits_box` (L91), `BoxIndex` (L95).
- **`health.py`** — Operational health of one AMR, and the predicates that gate its behaviour.
  Entry symbols: `FaultState` (L21).
- **`ids.py`** — Robot identifiers: ``AMR_1`` ... ``AMR_N`` everywhere (model names, namespaces, frames, messages).
  Entry symbols: `robot_id` (L10), `parse_robot_id` (L17), `is_robot_id` (L25), `id_key` (L29), `fleet_ids` (L35).
- **`lane_graph.py`** — The shared road network: two-lane directed aisles, intersections, stations.
  Entry symbols: `heading_name` (L55), `Line` (L70), `Intersection` (L130), `Point` (L158), `Edge` (L167), `Maneuver` (L177), `StationNode` (L191), `LaneGraph` (L202), `_subtract` (L1059), `_reverse_legs` (L1074).
- **`metrics.py`** — Fleet KPIs from the peer-bus traffic: one ledger for the web console, the 2-D benchmark and Gazebo runs.
  Entry symbols: `_rid_key` (L29), `_has_cycle` (L34), `_loop` (L47), `TaskRecord` (L64), `FleetLedger` (L87), `_pct` (L453).
- **`ownership.py`** — Fail-closed per-task admission authority; no timeout-based ownership transfer.
  Entry symbols: `TaskAuthority` (L10).
- **`perception.py`** — Onboard lidar perception (edge AI, NRDA-FA layer L1).
  Entry symbols: `StaticMap` (L21), `scan_points` (L64), `to_body` (L79), `drop_self` (L86), `clusters` (L93).
- **`raycast.py`** — CPU 2-D lidar model: ray casting against oriented boxes.
  Entry symbols: `BoxSet` (L21), `cast` (L37), `scan` (L72).
- **`safety.py`** — NRDA-FA layer L1: the lidar safety stop, independent of every coordination strategy.
  Entry symbols: `crossing_conflict_time` (L36), `SafetyOutput` (L67), `SafetySupervisor` (L76).
- **`safety_monitor.py`** — Fleet-level ground-truth collision detection, shared by the 2-D simulator and Gazebo.
  Entry symbols: `Body` (L27), `SafetyTruth` (L37), `box_gap` (L110).
- **`scheduler.py`** — NRDA-FA layer L3: turn a route into a timed trajectory plus space-time claims.
  Entry symbols: `Wait` (L42), `Plan` (L51), `_Geo` (L71), `_geometry` (L86), `_pose_at` (L106), `Scheduler` (L117), `_insert_wait` (L400), `_truncate` (L424).
- **`sim2d.py`** — Headless 2-D warehouse simulator: the same edge agents as in Gazebo, faster than real time.
  Entry symbols: `DynObstacle` (L37), `SimRobot` (L71), `Sim2D` (L85).
- **`site.py`** — Site model: the warehouse geometry and its named stations.
  Entry symbols: `Station` (L37), `Site` (L54), `load_boxes` (L175), `load_world_towers` (L193), `default_root` (L204).
- **`standoff.py`** — NRDA-FA layer L2b: in-aisle standoff resolution by chain reverse.
  Entry symbols: `StandoffPlan` (L64), `StandoffState` (L88), `_lane_of` (L101), `_peer_state` (L109), `_commandable` (L120), `between_lanes` (L129), `plan_for` (L142), `request` (L191), `on_plan` (L217).
- **`tasks.py`** — Warehouse tasks and seeded workloads.
  Entry symbols: `Task` (L21), `generate_workload` (L44).
- **`trajectory.py`** — Time-parameterised world-frame trajectories for a differential-drive AMR.
  Entry symbols: `_quintic` (L35), `Prim` (L41), `PathTrajectory` (L83), `Leg` (L141), `Builder` (L155), `FramedTrajectory` (L269).
- **`waitgraph.py`** — Wait-for graph: cyclic-wait detection for the deadlock resolution protocol.
  Entry symbols: `WaitForGraph` (L36).

#### `core/visison`

- **`__init__.py`** — Visison: reservation-aware obstacle bypass for autonomous mobile robots.
- **`adapters.py`** — Interfaces a host system implements to run Visison on its robots.
  Entry symbols: `RobotInterface` (L19), `ReroutePlanner` (L46), `FleetReporter` (L58).
- **`arbiter.py`** — MotionArbiter: the only component that turns intents into a robot command.
  Entry symbols: `Source` (L44), `Kind` (L51), `MotionIntent` (L59), `ArbiterOutput` (L76), `MotionArbiter` (L85).
- **`controller.py`** — Runtime state machine that turns planner decisions into robot actions.
  Entry symbols: `ControllerState` (L46), `Event` (L75), `BypassController` (L82).
- **`emergency.py`** — Lidar-based collision prediction for emergency braking (MATH.md section 8).
  Entry symbols: `EmergencyConfig` (L37), `RiskLevel` (L78), `TrackedObject` (L86), `RiskAssessment` (L102), `_phi` (L119), `collision_risk` (L123), `_Track` (L181), `ObjectTracker` (L195), `matches_obstacle` (L268), `EmergencyMonitor` (L282).
- **`geometry.py`** — Aisle geometry in lane coordinates.
  Entry symbols: `Aisle` (L16), `Footprint` (L49), `Obstacle` (L55), `squeeze_offset` (L72), `OrientedBox` (L89), `boxes_overlap` (L116).
- **`intervals.py`** — Interval algebra for the space-time window search.
  Entry symbols: `Interval` (L14), `overlaps` (L23), `merge` (L28), `earliest_free_point` (L40).
- **`kinematics.py`** — 1-D motion profiles and lateral lane-change models.
  Entry symbols: `InfeasibleMotion` (L19), `MotionLimits` (L24), `Segment` (L36), `trapezoid` (L60), `travel_time` (L91), `Profile` (L96), `LaneChangeModel` (L172), `QuinticLaneChange` (L185), `HolonomicLaneChange` (L206).
- **`motion_models.py`** — Kinematic models for ORCA-DD (MATH.md section 10).
  Entry symbols: `Line` (L35), `Command` (L56), `rotate` (L64), `_window` (L69), `_interval_lines` (L78), `_clip_interval` (L84), `MotionModel` (L93), `_corner_radius` (L111), `DiffDrive` (L117), `Ackermann` (L183), `Omni` (L241), `validate_command` (L289).
- **`orca.py`** — ORCA-DD: reciprocal collision avoidance solved in the robot's command space.
  Entry symbols: `OrcaMode` (L34), `OrcaConfig` (L41), `OrcaAgent` (L52), `OrcaResult` (L61), `_det` (L76), `_dot` (L80), `_sub` (L84), `_add` (L88), `_mul` (L92), `_norm` (L96), `_lp1` (L104), `linear_program_2d` (L133), `linear_program_3d` (L153), `orca_half_plane` (L180), `static_half_plane` (L212), `wall_half_planes` (L220), `closest_on_box` (L229), `_to_command_space` (L233), `_speed_only` (L241), `solve` (L258), `orca_1d` (L318).
- **`planner.py`** — Reservation-aware obstacle bypass planner (the Visison decision core).
  Entry symbols: `RobotSpec` (L43), `RobotState` (L53), `SafetyMargins` (L70), `PlannerConfig` (L93), `RerouteEstimate` (L107), `Action` (L114), `Phase` (L125), `Pose` (L138), `LateralShift` (L147), `Trajectory` (L154), `BypassPlan` (L200), `Decision` (L245), `BypassPlanner` (L257), `oncoming_is_clear` (L613), `_arc_excess` (L632).
- **`reporting.py`** — Obstacle reports sent to the fleet so a person can clear the aisle.
  Entry symbols: `ObstacleReport` (L15), `EmergencyReport` (L46), `LoggingReporter` (L65).
- **`reservation.py`** — Space-time reservations: the interface and a reference in-memory table.
  Entry symbols: `Reservation` (L21), `ReservationProvider` (L38), `InMemoryReservationTable` (L64), `sweep_occupancy` (L122), `reservations_for_path` (L150).
- **`standoff.py`** — Fleet-level emergency braking and standoff resolution for any number of robots.
  Entry symbols: `Resolution` (L61), `StandoffPhase` (L69), `FleetMember` (L87), `default_model` (L101), `ReversePlan` (L109), `Standoff` (L120), `conflict_groups` (L147), `body_band` (L166), `is_between_lanes` (L171), `plan_chain_reverse` (L181), `displacement_trajectory` (L248), `resume_trajectory` (L261), `delayed_trajectory` (L276), `stop_distance` (L301), `EmergencyCoordinator` (L308).
- **`tracking.py`** — Trajectory tracking for a differential-drive robot (Kanayama et al., 1990).
  Entry symbols: `wrap` (L28), `UnicycleTracker` (L33), `reference` (L58).

#### `core/sim`

- **`__init__.py`**
- **`aisle_sim.py`** — Two-lane aisle simulator for the Visison controller, with any number of robots.
  Entry symbols: `Clock` (L69), `SimRobot` (L74), `sim_model` (L190), `SimLidar` (L197), `SimRerouter` (L218), `RobotSetup` (L235), `Scenario` (L245), `_r1` (L273), `_b` (L277), `SimResult` (L326), `_gap` (L365), `run` (L374), `_print` (L527), `plot` (L568), `fleet_n` (L608), `brakes` (L620), `compare` (L625), `main` (L643).

#### `ros2_ws/src/nrda_fleet_ros/nrda_fleet_ros`

- **`__init__.py`** — NRDA-FA on ROS 2 Jazzy / Gazebo Harmonic.
- **`common.py`** — Shared ROS plumbing: topics, QoS, message conversion, site loading.
  Entry symbols: `qos_for` (L33), `_fin` (L41), `to_ros` (L45), `from_ros` (L89), `sim_now` (L117), `yaw_of` (L121), `load_site` (L125).
- **`edge_agent_node.py`** — One NRDA edge agent per AMR (``ros2 run nrda_fleet_ros edge_agent --ros-args -p robot_id:=AMR_7``).
  Entry symbols: `pose_feed_age` (L48), `PeerBus` (L60), `shared_world` (L103), `EdgeAgentNode` (L111), `main_group` (L290), `main` (L333).
- **`fleet_viz_node.py`** — RViz view of the decentralised fleet.
  Entry symbols: `rgba` (L40), `robot_colour` (L44), `yaw_q` (L52), `FleetViz` (L56), `main` (L221).
- **`gateway_node.py`** — NRDA operations gateway: REST API + live stream + the web console (http://localhost:8080).
  Entry symbols: `Gateway` (L56), `_finite` (L492), `dumps` (L503), `main` (L524).
- **`lidar_emulator_node.py`** — CPU lidar emulator for the ``light`` sensor profile.
  Entry symbols: `LidarEmulator` (L40), `main` (L107).
- **`safety_monitor_node.py`** — Independent fleet safety monitor: the source of truth for the console's collision counters.
  Entry symbols: `SafetyMonitor` (L35), `main` (L139).

#### `ros2_ws/src/nrds_warehouse_sim/launch`

- **`fleet_utils.py`** — Fleet helpers for the NRDS warehouse launch files (no ROS imports, unit-testable).
  Entry symbols: `roster` (L23), `robot_sdf` (L42), `bridge_config` (L89), `floor_boxes` (L130), `box_sdf` (L138).
- **`nrds_warehouse.launch.py`**
  Entry symbols: `has_package` (L29), `_fleet` (L37), `generate_launch_description` (L91).

## 14. Audit and report artifact map

Read the following in time order only when reconstructing history; use the latest validation summary for current numerical claims:

1. `audit/2026-12-09/AUDIT_REPORT.md`: original independent checks and failures.
2. `audit/2026-12-09/remediation/REMEDIATION.md`: first retained fixes and seed-42 crossing tradeoff.
3. `audit/2026-12-09/ownership/FINDINGS.md`: admission design, literature context, protocol limits and historical seed-44 collision.
4. `audit/2026-12-09/crossing/APPLIED_FIXES.md`: predictive crossing guard, rebuilt workspace and six-trial follow-up.
5. `audit/2026-12-09/live-deadlock/INVESTIGATION.md`: AMR_5 evidence, retained progress/diagnostics changes, rejected clearance candidates and final 404/16 test state.
6. `../validation_snapshot/validation/2026-12-13/README.md`, `REVIEW_RESPONSE.md`, `analysis.json`: frozen full campaign and revised interpretation.

Key validation files:

| File/group inside `validation/2026-12-13` | Purpose |
| --- | --- |
| `snapshot.json`, `manifest.json`, `source_map.json` | Revision/source inventory and provenance |
| `environment.json`, `parameters.json`, `effective_parameters.json`, `site_facts.json` | Experiment environment and effective configuration |
| `configuration/`, `messages/` | Preserved config and wire definitions |
| `coverage.json`, `coverage_tests.log`, `collection.log` | New coverage/test evidence, not the old percentages |
| `runtime_tests.log`, `component_checks.log`, `component_checks.py` | Runtime/component verification |
| `postfix_18/`, `benchmark_18.log`, `benchmark_summary.csv` | Canonical post-fix trial records |
| `paired_protocol.json`, `paired_benchmark.py`, `paired/`, `paired.log` | Declared paired experiment and twenty trial outputs |
| `analyze.py`, `analysis.json`, `plots.py` | Campaign aggregation and figures |
| `collision_replay.py/.json/.log` | Historical AMR_5/11 regression replay |
| `busy_collision_diagnostic.py`, `busy_collision_result.json`, `busy_collision_samples.json` | Remaining S3 contact diagnosis |
| `neighbor_filter_analysis.json` | Confirmed angled stationary-neighbor exclusion |
| `ros_build.log`, `live_launch.log`, `live_result.json`, `live_nodes.log` | Build pass and live middleware failure evidence |
| `documentation_equivalence.json` | Listed comment/docstring-only semantic equivalence checks |
| `HISTORICAL_AUDIT.md` | Preserved original audit; explicitly historical |

Report evolution: the earlier approximately 170-page reference was criticized for placeholder class/method catalogs, repeated bridge tables, printed hashes/test IDs, stale coverage and cadence, broken CLI/math typography, hardcoded paths and an unexplained unresolved-deadlock screenshot. A revised engineering report removed bulk inventories from the main PDF, parameterized bridge documentation, used proper equations, clarified naming and assurance boundaries, corrected commands and incorporated tagged validation evidence. Do not assume every old PDF under `docs/report` is that revised deliverable.

Previously delivered saved-file identifiers (conversation handoff metadata; do not infer local contents from an ID):

- Revised engineering report: `libfile_509e8deec3588191a53f800085748405` (version 1).
- Source/evidence companion ZIP: `libfile_a3f4723aec0881919fe5ab3893beade3` (version 1).
- Research comparison PDF: `libfile_ad917885b80c8191851a5066c1782b9f` (version 1).
- Paper list CSV: `libfile_f41629e615f08191bea513a8553ecbcd` (version 0).
- Research notes ZIP: `libfile_152a256a6ef88191a9bf94e31def21f2` (version 1).

These identifiers were retained from conversation history and not refreshed during this inventory. Read the current saved version before editing or making claims about its contents. Previously used `/tmp/nrda_revision` and `/tmp/nrda_literature` directories are temporary working locations, not authoritative permanent project roots.

## 15. Research direction, decisions and novelty boundaries

The owner wants a publishable contribution rather than inflated claims about existing code. One possible paper describes the entire integration; a separate focused paper could investigate a new recovery/coordination mechanism. Simulation-only evaluation can be appropriate with explicit assumptions and strong baselines.

Existing design document: `docs/research/EXECUTION_CONSISTENT_RECOVERY.md`, working title **Localized Reservation Repair for Differential-Drive Warehouse Fleets under Execution Disturbances**. It specifies proposed footprint/braking envelopes, affected dependency sets, conservative plan-version cutover, protected fallback and matched evaluation. It is a proposal; no completed implementation, proof or new experiment campaign is claimed there.

The owner's later proposal is **reverse/retreat priority inheritance guided by last known fleet A* routes, space-time reservation and current lidar**. Preserve the decentralization requirement: each robot generates and checks its own local candidates with bounded compute; no omniscient central GPU server is assumed.

Necessary distinctions for a prototype:

- Old intended A* paths are not executed history and not current free space. Store these separately with timestamps and versions.
- There may be no synchronized complete fleet snapshot. Use fresh local peer evidence and the affected dependency closure; specify clock skew and message assumptions.
- Reversing path points requires new timing, full swept-body clearance, achievable braking and orientation checks. Do not reverse old reservation timestamps.
- Lidar adds current local evidence but cannot alone guarantee avoidance under occlusion, delayed actuation, stale peer data or obstacles appearing inside unavoidable stopping distance.
- A retreat must reach useful escape/passing space and provide a rejoin rule. Moving a jam backward is not resolving it.
- Existing `deadlock.py` already has recursive blocker backoffs with bounded depth/reverse distance. A new paper needs a specific additional protocol/algorithm and demonstrable effect.
- Peers need explicit commitments, protected fallback and safe retirement of old versions. Silence is not consent; a new message is not permission to erase old protection.
- Impose candidate, recursion, CPU, latency and message budgets. If no valid recovery is found in budget, preserve fallback and report failure honestly.

### Prior work to compare before claiming a gap

The previous literature deliverable covered 25 papers, with full-text sections inspected for 21 and limited primary text for four. This context is a handoff, not a new exhaustive literature review. Consult the saved paper list for exact bibliographic data.

| Work / family | Why it matters |
| --- | --- |
| CBBA / asynchronous CBBA | Task allocation convergence and communication assumptions |
| PIBT / EPIBT / multi-step reservation extensions | Priority inheritance, backtracking and temporal actions |
| MAPD token passing / TP-SIPPwRT | Lifelong pickup-delivery and continuous safe-interval execution |
| SIPP / CCBS | Safe intervals and continuous-time conflict handling |
| RHCR | Rolling-horizon warehouse multi-agent planning baseline |
| ORCA-DD | Differential-drive local collision avoidance assumptions |
| ADG warehouse execution | Robust schedule execution and dependency ordering |
| MASS | Differential-drive speed/acceleration-aware planning |
| RMADER | Delayed commitment and retained safe trajectories under bounded communication delay |
| AsyncBVC | Asynchronous decentralized trajectory constraints and constraint retirement |
| Open-RMF | Real integration comparison for task dispatch/fleet adapters; not a matched performance result |
| Protocol-observation discrepancy calibration (Wang, Zhang, Shi) | Very close selective repair concept; full text was not accessible in the earlier review, mandatory novelty gate |
| Safe-interval search with learning-guided repair | Close planning/repair comparator; distinguish runtime disturbance recovery |
| Industrial braking-clearance reservation prior art | Braking reservations are not new merely because they appear in this project |

Useful primary links already recorded in the research proposal:

- ADG: https://whoenig.github.io/publications/2019_RA-L_Hoenig.pdf
- RMADER: https://arxiv.org/pdf/2303.06222
- AsyncBVC: https://baskin.me/assets/pdf/Asynchronous_Real_time_Decentralized_Multi_Robot_Trajectory_Planning.pdf
- Discrepancy calibration: https://www.sciencedirect.com/science/article/pii/S0921889026003726
- MASS: https://arxiv.org/html/2412.13359v1
- Safe-interval repair: https://ijcai.org/proceedings/2026/842
- PIBT: https://ijcai.org/proceedings/2019/0076.pdf
- RHCR: https://jiaoyangli.me/files/2021-AAAI-2.pdf

These are reference pointers recorded previously, not newly verified links. Do not claim this project solved an open problem merely because a baseline omits the same implementation detail. No head-to-head industry superiority or solved broad open problem has been established.

### Research evaluation plan

First repair the known body-neighbor exclusion and retain an independent adversarial regression; that is prerequisite engineering, not automatically the research contribution. Branch from a known tagged implementation. Fix all random/hash seeds and permitted sensor/controller information; reserve truth for evaluation/oracle baselines.

Use both same-task/same-route execution experiments (isolate recovery) and full fleet experiments (include allocation/route interaction). Baselines should include existing corrected NRDA, a sweep of fixed conservative margins, stop-all/replan, simple local conflict replanning, and strong execution-aware published methods adapted under declared assumptions. A full-information oracle can be diagnostic, never passed off as deployable decentralized sensing.

Measure independent oriented-footprint collisions/clearance, task throughput, completion latency, recovery time, maximum wait/unserved work, induced robot-seconds of delay, number of affected robots, p95/p99 decision time, CPU/RAM and communication volume. Use paired schedules, multiple maps and mixed delays/failures. Select seeds from pilot variance and a precision target rather than a magic fixed number. Report unsafe runs in totals.

Ablate lidar validation, dependency-local repair, conservative version cutover, stopping/orientation uncertainty and local-vs-global repair. Specify fault bounds before proofs; no universal guarantee for unbounded delay, arbitrary obstacle appearance or permanent disconnection. Target a precise safety invariant and protocol preservation result if feasible, not a vague claim of “no stop and wait.”

## 16. Outstanding work and priorities

1. **Close the known continuous-body exclusion case.** Replace unjustified fixed-center-band exclusion with a validated footprint/swept-reachability criterion while measuring congestion and controller feasibility.
2. **Extend fresh live ROS/Gazebo evidence.** The later 26 December run established startup, fresh 20-agent telemetry and a successful finite demo. Extend this across faults, density and independent safety checks; preserve its unresolved stress cases.
3. **Solve or bound packed-queue recovery.** Retain captured blockers and floor boxes; require complete physical escape and safe rejoin, not disappearance of wait edges.
4. **Strengthen reproducibility and inference.** Fix seeds, isolated output directories, effective config, longer trials and adequate uncertainty estimates. Avoid resurrecting old 362-test coverage claims.
5. **Define research protocol and novelty precisely.** Read closest inaccessible prior work before investing in a large prototype. Keep proposals behind flags and separate from production assertions.
6. **Ownership durability only if in scope.** Specify restart epochs, fencing, persistence, membership and availability semantics; do not add timeout stealing to hide stalled tasks.
7. **Deployment/security/hardware later.** Real localization, sensor noise, physical braking, network deployment and commissioning require separate evidence. No certification claim exists.

## 17. Future contributor working rules

Preserve the active user's uncommitted work and original evidence. Inspect applicable local instructions before editing. Prefer small isolated changes and meaningful independent tests tied to the failure. Do not run long benchmarks or stop/restart a live demo as a side effect of a documentation task. Record what was actually tested and the exact source revision; a build is not a live pass.

Keep mathematical assumptions, code behavior and empirical observations separate. Update this context when a major change lands, including any remaining failure. User preferences are direct action, detailed explanations when needed, accurate engineering claims, and clear visuals for presentations. Avoid placeholder catalogs, fake novelty, invented team contributions and repetitive blanket disclaimers.

## 18. Captured repository status and file indexes

The following is a mechanical inventory captured immediately before creation of this context. It excludes generated caches/build trees and private environment metadata. The context itself will appear as one new untracked file after this snapshot. Empty-directory and generated-directory names are covered in the directory guide; the source indexes below list existing relevant files.

### Active checkout Git status (before this file)

```text
M benchmarks/run_scenarios.py
 M core/nrda_fleet/agent.py
 M core/nrda_fleet/allocation.py
 M core/nrda_fleet/bus.py
 M core/nrda_fleet/health.py
 M core/nrda_fleet/metrics.py
 M core/nrda_fleet/safety.py
 M core/nrda_fleet/safety_monitor.py
 M core/nrda_fleet/sim2d.py
 M core/nrda_fleet/waitgraph.py
 M core/tests/test_drp_rungs.py
 M core/tests/test_metrics_drp.py
 M ros2_ws/src/nrda_fleet_ros/launch/fleet.launch.py
 M ros2_ws/src/nrda_fleet_ros/nrda_fleet_ros/edge_agent_node.py
 M ros2_ws/src/nrda_fleet_ros/nrda_fleet_ros/gateway_node.py
?? audit/
?? blocked_snapshot.json
?? blocked_snapshot_later.json
?? core/nrda_fleet/ownership.py
?? core/tests/test_audit_regressions.py
?? core/tests/test_crossing_safety.py
?? core/tests/test_ownership.py
?? core/tests/test_stalled_queue.py
?? docs/COMPLETE_TECHNICAL_REFERENCE.md
?? docs/COMPLETE_TECHNICAL_REFERENCE.pdf
?? docs/report/
?? docs/report_assets/
?? docs/research/
?? ros2_ws/src/nrda_fleet_ros/test/test_run_diagnostics.py
```

### Recent active commit history

```text
c2ad181 test: pin the backward wait edge as correct, not a defect
ec9453f docs: tighten the three screenshots and give them room in the README
290c455 fix: a DRP plan still running is in flight, not an unaccounted deadlock
7eb632d fix: a stopped robot names its blocker however far off the wait is
7577af2 docs: put three live simulation screenshots in the README
17387e5 NRDA Fleet OS: edge-AI decentralised fleet coordination for warehouse AMRs
```

### Top-level tracked/untracked project files (excluding generated content)

- `LICENSE` (11,357 bytes)
- `README.md` (10,243 bytes)
- `blocked_snapshot.json` (42,809 bytes)
- `blocked_snapshot_later.json` (49,507 bytes)
- `nrda.sh` (3,365 bytes)

### Source, configuration, web, model and test file inventory

#### `core`

- `core/package.xml`
- `core/pytest.ini`
- `core/setup.cfg`
- `core/setup.py`
- `core/nrda_fleet/__init__.py`
- `core/nrda_fleet/agent.py`
- `core/nrda_fleet/allocation.py`
- `core/nrda_fleet/amr.py`
- `core/nrda_fleet/bus.py`
- `core/nrda_fleet/bypass.py`
- `core/nrda_fleet/cbba.py`
- `core/nrda_fleet/claims.py`
- `core/nrda_fleet/deadlock.py`
- `core/nrda_fleet/geom.py`
- `core/nrda_fleet/health.py`
- `core/nrda_fleet/ids.py`
- `core/nrda_fleet/lane_graph.py`
- `core/nrda_fleet/metrics.py`
- `core/nrda_fleet/ownership.py`
- `core/nrda_fleet/perception.py`
- `core/nrda_fleet/raycast.py`
- `core/nrda_fleet/safety.py`
- `core/nrda_fleet/safety_monitor.py`
- `core/nrda_fleet/scheduler.py`
- `core/nrda_fleet/sim2d.py`
- `core/nrda_fleet/site.py`
- `core/nrda_fleet/standoff.py`
- `core/nrda_fleet/tasks.py`
- `core/nrda_fleet/trajectory.py`
- `core/nrda_fleet/waitgraph.py`
- `core/resource/nrda_core`
- `core/sim/__init__.py`
- `core/sim/aisle_sim.py`
- `core/tests/test_arbiter.py`
- `core/tests/test_audit_regressions.py`
- `core/tests/test_bundle_head_of_line.py`
- `core/tests/test_bypass_claims.py`
- `core/tests/test_bypass_deadline.py`
- `core/tests/test_bypass_wait_edges.py`
- `core/tests/test_controller.py`
- `core/tests/test_crossing_safety.py`
- `core/tests/test_dead_chain.py`
- `core/tests/test_deadlock.py`
- `core/tests/test_deadlock_election.py`
- `core/tests/test_drp_rungs.py`
- `core/tests/test_emergency.py`
- `core/tests/test_intervals.py`
- `core/tests/test_kinematics.py`
- `core/tests/test_metrics_drp.py`
- `core/tests/test_motion_models.py`
- `core/tests/test_nrda_fleet.py`
- `core/tests/test_obstacle_clearing.py`
- `core/tests/test_orca.py`
- `core/tests/test_ownership.py`
- `core/tests/test_phantom_obstacles.py`
- `core/tests/test_planner.py`
- `core/tests/test_safety_arc_field.py`
- `core/tests/test_scenarios.py`
- `core/tests/test_stalled_queue.py`
- `core/tests/test_standoff_wiring.py`
- `core/tests/test_stationary_pairs.py`
- `core/tests/test_wait_visibility.py`
- `core/visison/__init__.py`
- `core/visison/adapters.py`
- `core/visison/arbiter.py`
- `core/visison/controller.py`
- `core/visison/emergency.py`
- `core/visison/geometry.py`
- `core/visison/intervals.py`
- `core/visison/kinematics.py`
- `core/visison/motion_models.py`
- `core/visison/orca.py`
- `core/visison/planner.py`
- `core/visison/reporting.py`
- `core/visison/reservation.py`
- `core/visison/standoff.py`
- `core/visison/tracking.py`

#### `ros2_ws/src`

- `ros2_ws/src/nrda_fleet_ros/package.xml`
- `ros2_ws/src/nrda_fleet_ros/setup.cfg`
- `ros2_ws/src/nrda_fleet_ros/setup.py`
- `ros2_ws/src/nrda_fleet_ros/config/fleet.rviz`
- `ros2_ws/src/nrda_fleet_ros/launch/fleet.launch.py`
- `ros2_ws/src/nrda_fleet_ros/nrda_fleet_ros/__init__.py`
- `ros2_ws/src/nrda_fleet_ros/nrda_fleet_ros/common.py`
- `ros2_ws/src/nrda_fleet_ros/nrda_fleet_ros/edge_agent_node.py`
- `ros2_ws/src/nrda_fleet_ros/nrda_fleet_ros/fleet_viz_node.py`
- `ros2_ws/src/nrda_fleet_ros/nrda_fleet_ros/gateway_node.py`
- `ros2_ws/src/nrda_fleet_ros/nrda_fleet_ros/lidar_emulator_node.py`
- `ros2_ws/src/nrda_fleet_ros/nrda_fleet_ros/safety_monitor_node.py`
- `ros2_ws/src/nrda_fleet_ros/resource/nrda_fleet_ros`
- `ros2_ws/src/nrda_fleet_ros/test/test_console_heartbeat.js`
- `ros2_ws/src/nrda_fleet_ros/test/test_gateway_found_obstacles.py`
- `ros2_ws/src/nrda_fleet_ros/test/test_pose_watchdog.py`
- `ros2_ws/src/nrda_fleet_ros/test/test_run_diagnostics.py`
- `ros2_ws/src/nrda_fleet_ros/web/app.js`
- `ros2_ws/src/nrda_fleet_ros/web/index.html`
- `ros2_ws/src/nrda_fleet_ros/web/style.css`
- `ros2_ws/src/nrda_msgs/CMakeLists.txt`
- `ros2_ws/src/nrda_msgs/package.xml`
- `ros2_ws/src/nrda_msgs/msg/Alert.msg`
- `ros2_ws/src/nrda_msgs/msg/Bid.msg`
- `ros2_ws/src/nrda_msgs/msg/Claim.msg`
- `ros2_ws/src/nrda_msgs/msg/ClaimSet.msg`
- `ros2_ws/src/nrda_msgs/msg/Control.msg`
- `ros2_ws/src/nrda_msgs/msg/Obstacle.msg`
- `ros2_ws/src/nrda_msgs/msg/ObstacleList.msg`
- `ros2_ws/src/nrda_msgs/msg/RobotState.msg`
- `ros2_ws/src/nrda_msgs/msg/SafetyEvent.msg`
- `ros2_ws/src/nrda_msgs/msg/Task.msg`
- `ros2_ws/src/nrda_msgs/msg/TaskEvent.msg`
- `ros2_ws/src/nrds_warehouse_sim/CMakeLists.txt`
- `ros2_ws/src/nrds_warehouse_sim/README.md`
- `ros2_ws/src/nrds_warehouse_sim/package.xml`
- `ros2_ws/src/nrds_warehouse_sim/config/bridge.yaml`
- `ros2_ws/src/nrds_warehouse_sim/config/fleet.yaml`
- `ros2_ws/src/nrds_warehouse_sim/config/floor_boxes.yaml`
- `ros2_ws/src/nrds_warehouse_sim/config/lanes.yaml`
- `ros2_ws/src/nrds_warehouse_sim/config/locations.yaml`
- `ros2_ws/src/nrds_warehouse_sim/config/nrds_warehouse.rviz`
- `ros2_ws/src/nrds_warehouse_sim/launch/fleet_utils.py`
- `ros2_ws/src/nrds_warehouse_sim/launch/nrds_warehouse.launch.py`
- `ros2_ws/src/nrds_warehouse_sim/maps/nrds_warehouse.pgm`
- `ros2_ws/src/nrds_warehouse_sim/maps/nrds_warehouse.yaml`
- `ros2_ws/src/nrds_warehouse_sim/models/amr_01/model.config`
- `ros2_ws/src/nrds_warehouse_sim/models/amr_01/model.sdf`
- `ros2_ws/src/nrds_warehouse_sim/models/nrda_charger/model.config`
- `ros2_ws/src/nrds_warehouse_sim/models/nrda_charger/model.sdf`
- `ros2_ws/src/nrds_warehouse_sim/models/nrda_parking_bay/model.config`
- `ros2_ws/src/nrds_warehouse_sim/models/nrda_parking_bay/model.sdf`
- `ros2_ws/src/nrds_warehouse_sim/models/nrds_lidar_proxy/model.config`
- `ros2_ws/src/nrds_warehouse_sim/models/nrds_lidar_proxy/model.sdf`
- `ros2_ws/src/nrds_warehouse_sim/models/nrds_warehouse/model.config`
- `ros2_ws/src/nrds_warehouse_sim/models/nrds_warehouse/model.sdf`
- `ros2_ws/src/nrds_warehouse_sim/models/nrds_warehouse/meshes/nrds_warehouse.glb`
- `ros2_ws/src/nrds_warehouse_sim/models/nrds_warehouse/meshes/nrds_warehouse_no_roof.glb`
- `ros2_ws/src/nrds_warehouse_sim/scripts/declutter_mesh.py`
- `ros2_ws/src/nrds_warehouse_sim/scripts/make_lidar_proxy.py`
- `ros2_ws/src/nrds_warehouse_sim/scripts/static_frames.py`
- `ros2_ws/src/nrds_warehouse_sim/worlds/nrds_warehouse.sdf`

#### `docker`

- `docker/Dockerfile`

#### `benchmarks/scenarios`

- `benchmarks/scenarios/scenarios.yaml`

### Documentation inventory

- `docs/ARCHITECTURE.md`
- `docs/COMPLETE_TECHNICAL_REFERENCE.md`
- `docs/COMPLETE_TECHNICAL_REFERENCE.pdf`
- `docs/FINAL_ALGORITHM.md`
- `docs/FINAL_AUDIT.md`
- `docs/INTERFACES.md`
- `docs/OPERATIONS_RUNBOOK.md`
- `docs/SAFETY_CASE.md`
- `docs/TEST_LOG_2026-10-16.md`
- `docs/TUNING_DISTANCES.md`
- `docs/images/console.png`
- `docs/images/gazebo.png`
- `docs/images/rviz.png`
- `docs/report/NRDA_Fleet_OS_Final_Report.pdf`
- `docs/report/NRDA_Fleet_OS_Final_Report.typ`
- `docs/report/NRDA_Fleet_OS_Final_Report.typ.bak`
- `docs/report/apply_audit_reconciliations.py`
- `docs/report/apply_final_polishing_edits.py`
- `docs/report/apply_precision_fixes.py`
- `docs/report/apply_v4_perfect_edits.py`
- `docs/report/build_full_report.py`
- `docs/report/check_dollars.py`
- `docs/report/clean_and_compile.py`
- `docs/report/clean_dollars.py`
- `docs/report/fix_all_math_cleanly.py`
- `docs/report/fix_exact.py`
- `docs/report/fix_report_typ.py`
- `docs/report/generate_chapter8_technical_assets.py`
- `docs/report/regenerate_all_perfect_plots.py`
- `docs/report/remove_revenue_and_rebuild_chapter8.py`
- `docs/report/report_frontmatter.py`
- `docs/report/test_bak.pdf`
- `docs/report/test_line472.pdf`
- `docs/report/test_line472.typ`
- `docs/report/test_prefix.pdf`
- `docs/report/test_prefix.typ`
- `docs/report/test_simple.pdf`
- `docs/report/test_simple.typ`
- `docs/report/test_tmp.pdf`
- `docs/report/test_tmp.typ`
- `docs/report_assets/fig_architecture_layers.png`
- `docs/report_assets/fig_commissioning_workflow.png`
- `docs/report_assets/fig_fleet_utilization.png`
- `docs/report_assets/fig_hal_architecture.png`
- `docs/report_assets/fig_latency_breakdown.png`
- `docs/report_assets/fig_probabilistic_risk.png`
- `docs/report_assets/fig_quintic_lateral.png`
- `docs/report_assets/fig_throughput_benchmarks.png`
- `docs/report_assets/suas_logo.png`
- `docs/report_assets/suas_template_img-000.png`
- `docs/research/EXECUTION_CONSISTENT_RECOVERY.md`
- `docs/visison/MATH.md`
- `docs/visison/README.md`
- `docs/visison/plans/PLAN_A_ORCA.md`

### Validation evidence inventory

- `validation_snapshot/validation/2026-12-13/HISTORICAL_AUDIT.md`
- `validation_snapshot/validation/2026-12-13/README.md`
- `validation_snapshot/validation/2026-12-13/REVIEW_RESPONSE.md`
- `validation_snapshot/validation/2026-12-13/analysis.json`
- `validation_snapshot/validation/2026-12-13/analyze.py`
- `validation_snapshot/validation/2026-12-13/benchmark_18.log`
- `validation_snapshot/validation/2026-12-13/benchmark_summary.csv`
- `validation_snapshot/validation/2026-12-13/busy_collision_diagnostic.log`
- `validation_snapshot/validation/2026-12-13/busy_collision_diagnostic.py`
- `validation_snapshot/validation/2026-12-13/busy_collision_result.json`
- `validation_snapshot/validation/2026-12-13/busy_collision_samples.json`
- `validation_snapshot/validation/2026-12-13/check_driver.log`
- `validation_snapshot/validation/2026-12-13/collection.log`
- `validation_snapshot/validation/2026-12-13/collision_replay.json`
- `validation_snapshot/validation/2026-12-13/collision_replay.log`
- `validation_snapshot/validation/2026-12-13/collision_replay.py`
- `validation_snapshot/validation/2026-12-13/component_checks.log`
- `validation_snapshot/validation/2026-12-13/component_checks.py`
- `validation_snapshot/validation/2026-12-13/configuration/fleet.yaml`
- `validation_snapshot/validation/2026-12-13/configuration/floor_boxes.yaml`
- `validation_snapshot/validation/2026-12-13/configuration/lanes.yaml`
- `validation_snapshot/validation/2026-12-13/configuration/locations.yaml`
- `validation_snapshot/validation/2026-12-13/configuration/scenarios.yaml`
- `validation_snapshot/validation/2026-12-13/coverage.json`
- `validation_snapshot/validation/2026-12-13/coverage_tests.log`
- `validation_snapshot/validation/2026-12-13/documentation_equivalence.json`
- `validation_snapshot/validation/2026-12-13/effective_parameters.json`
- `validation_snapshot/validation/2026-12-13/environment.json`
- `validation_snapshot/validation/2026-12-13/heartbeat.log`
- `validation_snapshot/validation/2026-12-13/independent.jsonl`
- `validation_snapshot/validation/2026-12-13/launch_args.log`
- `validation_snapshot/validation/2026-12-13/live_driver.log`
- `validation_snapshot/validation/2026-12-13/live_launch.log`
- `validation_snapshot/validation/2026-12-13/live_nodes.log`
- `validation_snapshot/validation/2026-12-13/live_result.json`
- `validation_snapshot/validation/2026-12-13/manifest.json`
- `validation_snapshot/validation/2026-12-13/messages/Alert.msg`
- `validation_snapshot/validation/2026-12-13/messages/Bid.msg`
- `validation_snapshot/validation/2026-12-13/messages/Claim.msg`
- `validation_snapshot/validation/2026-12-13/messages/ClaimSet.msg`
- `validation_snapshot/validation/2026-12-13/messages/Control.msg`
- `validation_snapshot/validation/2026-12-13/messages/Obstacle.msg`
- `validation_snapshot/validation/2026-12-13/messages/ObstacleList.msg`
- `validation_snapshot/validation/2026-12-13/messages/RobotState.msg`
- `validation_snapshot/validation/2026-12-13/messages/SafetyEvent.msg`
- `validation_snapshot/validation/2026-12-13/messages/Task.msg`
- `validation_snapshot/validation/2026-12-13/messages/TaskEvent.msg`
- `validation_snapshot/validation/2026-12-13/neighbor_filter_analysis.json`
- `validation_snapshot/validation/2026-12-13/paired/full_1.json`
- `validation_snapshot/validation/2026-12-13/paired/full_10.json`
- `validation_snapshot/validation/2026-12-13/paired/full_2.json`
- `validation_snapshot/validation/2026-12-13/paired/full_3.json`
- `validation_snapshot/validation/2026-12-13/paired/full_4.json`
- `validation_snapshot/validation/2026-12-13/paired/full_5.json`
- `validation_snapshot/validation/2026-12-13/paired/full_6.json`
- `validation_snapshot/validation/2026-12-13/paired/full_7.json`
- `validation_snapshot/validation/2026-12-13/paired/full_8.json`
- `validation_snapshot/validation/2026-12-13/paired/full_9.json`
- `validation_snapshot/validation/2026-12-13/paired/restricted_1.json`
- `validation_snapshot/validation/2026-12-13/paired/restricted_10.json`
- `validation_snapshot/validation/2026-12-13/paired/restricted_2.json`
- `validation_snapshot/validation/2026-12-13/paired/restricted_3.json`
- `validation_snapshot/validation/2026-12-13/paired/restricted_4.json`
- `validation_snapshot/validation/2026-12-13/paired/restricted_5.json`
- `validation_snapshot/validation/2026-12-13/paired/restricted_6.json`
- `validation_snapshot/validation/2026-12-13/paired/restricted_7.json`
- `validation_snapshot/validation/2026-12-13/paired/restricted_8.json`
- `validation_snapshot/validation/2026-12-13/paired/restricted_9.json`
- `validation_snapshot/validation/2026-12-13/paired.log`
- `validation_snapshot/validation/2026-12-13/paired_benchmark.py`
- `validation_snapshot/validation/2026-12-13/paired_protocol.json`
- `validation_snapshot/validation/2026-12-13/parameters.json`
- `validation_snapshot/validation/2026-12-13/plots.py`
- `validation_snapshot/validation/2026-12-13/postfix_18/S1_nominal__s1.json`
- `validation_snapshot/validation/2026-12-13/postfix_18/S1_nominal__s2.json`
- `validation_snapshot/validation/2026-12-13/postfix_18/S1_nominal__s3.json`
- `validation_snapshot/validation/2026-12-13/postfix_18/S2_blockages__s1.json`
- `validation_snapshot/validation/2026-12-13/postfix_18/S2_blockages__s2.json`
- `validation_snapshot/validation/2026-12-13/postfix_18/S2_blockages__s3.json`
- `validation_snapshot/validation/2026-12-13/postfix_18/S3_busy__s1.json`
- `validation_snapshot/validation/2026-12-13/postfix_18/S3_busy__s2.json`
- `validation_snapshot/validation/2026-12-13/postfix_18/S3_busy__s3.json`
- `validation_snapshot/validation/2026-12-13/postfix_18/S4_lossy_comms__s1.json`
- `validation_snapshot/validation/2026-12-13/postfix_18/S4_lossy_comms__s2.json`
- `validation_snapshot/validation/2026-12-13/postfix_18/S4_lossy_comms__s3.json`
- `validation_snapshot/validation/2026-12-13/postfix_18/S5_robot_failure__s1.json`
- `validation_snapshot/validation/2026-12-13/postfix_18/S5_robot_failure__s2.json`
- `validation_snapshot/validation/2026-12-13/postfix_18/S5_robot_failure__s3.json`
- `validation_snapshot/validation/2026-12-13/postfix_18/S6_density_10__s1.json`
- `validation_snapshot/validation/2026-12-13/postfix_18/S6_density_10__s2.json`
- `validation_snapshot/validation/2026-12-13/postfix_18/S6_density_10__s3.json`
- `validation_snapshot/validation/2026-12-13/ros_build.log`
- `validation_snapshot/validation/2026-12-13/runtime_tests.log`
- `validation_snapshot/validation/2026-12-13/site_facts.json`
- `validation_snapshot/validation/2026-12-13/snapshot.json`
- `validation_snapshot/validation/2026-12-13/source_map.json`

## 19. How to refresh this handoff

Review Git status/history in both checkouts; inspect changed source and the newest evidence before updating claims. Replace numerical summaries only when their protocol and revision are known. Keep historical failures identifiable and distinguish rejected experiments from retained code. Reconfirm launch arguments from `fleet.launch.py`, timing from `AgentConfig` plus node overrides, interfaces from `common.py`/messages, and resource paths from `Site`. This file is a detailed starting point, not a substitute for source inspection or a promise that future edits cannot invalidate it.
