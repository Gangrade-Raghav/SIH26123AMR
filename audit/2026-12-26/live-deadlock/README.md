# Live Gazebo deadlock investigation — 26 December 2026

The active working tree was used, including the owner's existing uncommitted
fixes. The frozen `validation_snapshot` checkout was not modified. Evidence in
this directory is from this investigation, separate from the December 13 campaign.

## Captured failure and root cause

Original live run: `deadlock_investigation_20261226`, 20 robots, demo seed 1,
CPU lidar, normal actuation latency, all four default floor obstacles, and ten
operator tasks. The operator task definitions are preserved in `tasks.json`.

At 301.2 simulated seconds, AMR_11 was at (4.55, -9.99, -0.021 rad), waiting
for AMR_17 at (6.00, -9.13, 2.38 rad). AMR_17 waited for AMR_11. Their zero-motion
cycle persisted beyond 100 simulated seconds and reached operator escalation.
AMR_14 and later traffic queued behind the unresolved encounter.

The preferred crossing priority selected AMR_11. AMR_17 could not back off into
static geometry, so every rung fell back to a reroute. That reroute retained the
same blocked first leg; changing its downstream route did not clear either body.
The same geometric backoff planner found a feasible 2.4 m reverse for AMR_11
when AMR_17 was given priority instead.

A second retained fix addresses distributed escalation. At plan expiry, a
higher-ranked peer could reuse its old detection timer and start rung 1 before
the coordinator's next planning tick delivered the timeout. Receivers treated
timeouts like successes, granting priority tokens instead of learning the next
rung. Repeated coordinator changes therefore replayed failed recovery stages.

A candidate that forced holds to last the entire rung was evaluated and rejected.
It passed its narrow regression but produced new sustained stalls in the full
live scene. The original release behavior is retained. Its intermediate evidence
must not be presented as measurements of the final code.

A later live run exposed two additional mechanisms. AMR_13 and AMR_17 repeatedly
braked for each other at a crossing, but an authorized route stopped by the safety
layer did not advertise that dependency. The wait graph therefore missed the
cycle. AMR_15 also stalled on its approach to P04: the shortest lane route included
an in-place turn whose rotating body intersected a reported floor pallet.
Reservation retries and downstream rerouting repeated that same unsafe turn.

## Changes

- Start the takeover timer at plan expiry instead of reusing the original
  detection time. Apply timeout/rung transitions on all replicas; timeout does
  not grant success tokens. Remember final escalation on receivers too.
- Retain expired plan metadata for one peer-timeout interval so the coordinator's
  timeout can still be interpreted after the local expiry tick. Frozen zones
  themselves expire on time.
- For a two-member D2/D3/D6 encounter outside the existing single-file and
  station branches, try the opposite priority if the preferred reverse is
  infeasible. Accept it only through the existing static/body backoff checks.
  Keep the existing reroute fallback if neither direction is feasible.
- Add slow predictive-crossing brake dependencies to the wait graph and robot
  state. Approaching robots at ordinary travel speed do not advertise a stopped
  wait merely because they are braking for crossing traffic.
- Make A* rotation-edge costs account for reported static obstacle footprints.
  Turns whose sampled, padded body sweep intersects an obstacle are unavailable.
  Straight blocked lanes retain their existing L2 bypass handling. Turn costs are
  cached within each route search and cleared with a new obstacle snapshot.
- Add timeout replication and takeover-timer regressions, plus a map-based test
  using the captured crossing positions. The all-directions-blocked test still
  requires reroute fallback.

No safety layer, speed bound or collision monitor was disabled.

## Captured-pair experiment

`captured_pair.py` initializes the two robots at their captured poses, restores
first route legs and goals, and runs 90 simulated seconds with 271-beam lidar,
100 ms actuation delay and the default floor obstacles. Other traffic is omitted,
so this isolates the encounter; it is not an exact replay of Gazebo physics.

| Implementation | AMR_11 net displacement | AMR_17 net displacement | Collision events |
|---|---:|---:|---:|
| Before these changes | 0.0111 m | 0 m | 0 |
| Retained changes | 32.0283 m | 18.5366 m | 0 |

The changed controller issued the 2.4 m backoff, closed the incident after about
12 s, and reached both original destinations within the observation window.
The original controller remained in the same circular wait throughout.
Detailed trajectories, events and results are in `baseline_pair.json` and
`verified_pair.json`. The map-based regression also checks the reverse at
100 spatial samples and checks the final body against the passage corridor.

## Additional captured probes

The second two-robot probe starts from the AMR_13/AMR_17 encounter captured at
170.2 s in the later live run. Without safety-wait visibility it remained in
repeated mutual braking for the 90 s window. With the wait edge, both original
dropoffs were reached in the window with zero collision events. See
`crossing_before_pair.json` and `verified_crossing_pair.json`.

The single-robot pallet probe restores AMR_15's pose, first turn, next lane point,
P04 goal and the reported obstacle. It omits other traffic, so it is an isolated
approximation, not exact Gazebo replay. The earlier controller did not reach P04
within 120 s. Obstacle-aware rotation costs selected an alternate approach and the
robot reached P04 and began loading, with zero collision events. See
`before_pallet.json` and `verified_pallet.json`.

A broader turn-only resource-forbidding candidate did not improve this probe and
was removed. The retained change checks the actual orientation sweep in A*.

## Verification and limits

The core suite passed with 413 tests. The ROS runtime suite passed with 16 tests,
and all ten dashboard heartbeat assertions passed. The normal four-package
build succeeded as part of the live restart. Direct ROS discovery confirmed all
20 expected `/AMR_i/edge_agent` nodes; a cached daemon listing was incomplete.

The two-member alternate is deliberately bounded. It does not solve arbitrary
packed queues, single-file encounters without escape space, or cases where every
reverse is infeasible. Finite collision-free observations are not a safety proof.
Full-scene replay and updated live-run observations are recorded below. `source_before` preserves the relevant pre-change working-tree
modules, and `session_changes.patch` excludes earlier uncommitted agent changes.

## Matched full-scene replay — final code

One seed, 20 robots, 600 simulated seconds, 91-beam CPU lidar, 100 ms modeled
actuation latency, all four floor obstacles, and the same 60 generated plus ten
captured operator tasks. `PYTHONHASHSEED=0` was fixed. This is a 2-D stress replay,
not identical Gazebo physics. Both runs used identical task definitions and timing.

| Measure | Before | Final code |
|---|---:|---:|
| Completed tasks | 16 | 19 |
| Collision events | 0 | 0 |
| Recovery plan attempts | 34 | 41 |
| Reported resolved recoveries | 6 | 20 |
| Timed-out plans | 26 | 21 |
| Operator escalations | 6 | 4 |
| Open incidents at horizon | 3 | 2 |

This single trial is exploratory. Added safety dependencies change which incidents
are visible, so recovery-count differences are not a clean performance estimand.
Most importantly, four escalations and two open incidents remain in the final
2-D run. The captured mechanisms are repaired; general packed-queue liveness is
not solved. Unsafe or unresolved cases were not removed from the results.

## Reproduction

Run from the active repository with a fresh output label, for example:

```bash
PYTHONHASHSEED=0 PYTHONPATH=core python3 audit/2026-12-26/live-deadlock/captured_pair.py new_pair_probe
PYTHONHASHSEED=0 PYTHONPATH=core python3 audit/2026-12-26/live-deadlock/crossing_pair.py new_crossing_probe
PYTHONHASHSEED=0 PYTHONPATH=core python3 audit/2026-12-26/live-deadlock/pallet_probe.py new_pallet_probe
PYTHONHASHSEED=0 PYTHONPATH=core python3 audit/2026-12-26/live-deadlock/replay_compare.py new_replay /tmp/nrda_new_replay
```

The saved harnesses use repository-relative evidence inputs and require fresh
labels/directories to avoid replacing historical results. The saved harnesses add portable evidence/output paths and overwrite guards;
the simulated dynamics and scenario logic are unchanged. Source package archives,
site configuration, captured poses/tasks and source hashes accompany the results.
Intermediate checks and rejected hold candidates are explicitly separated.

## Final live Gazebo observation

Run ID: `deadlock_verified_20261226`. The normal wrapper build succeeded and
Gazebo GUI, dashboard and 20 fresh robot agents ran with the final source.
The ten captured operator tasks were replayed at approximately their original
release times; ROS scheduling/physics make this a matched workload, not an exact
trajectory replay. At **444.4 simulated seconds**, the fleet had completed
**35 tasks**, with **0 recorded collisions**, **8 recovery plans**,
**8 reported resolved**, and **0 escalations**. The final motion scan found
no robot stationary on the same active task/heading for 30 s. AMR_15 had left its
previous pallet stall and was working later tasks.

`live_verified_final_snapshot.json` and compressed telemetry/alert traces retain
this observation. Temporary diagnostic observers were stopped after capture;
Gazebo and the dashboard were left running at `http://localhost:8080` and the
gateway continues its normal persisted-run logging. RViz emitted shader errors
while Gazebo, robot command flow and the dashboard remained operational. This
finite live run does not supersede the unresolved 2-D stress cases above.
