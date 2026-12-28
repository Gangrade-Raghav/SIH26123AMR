#!/usr/bin/env python3
"""Publication-grade benchmark suite for the NRDA-FA IEEE research paper.

Runs four controlled experiment suites in the 2-D simulator (zero changes to
core/), saves raw JSON for every single trial under ``audit/paper_bench/raw/``,
and produces aggregated mean +/- std tables in ``summary.json`` and ``summary.md``.

Suites:
  1. scenarios  -- all 6 scenarios (S1..S6), 5 seeds each (30 runs)
  2. realistic  -- Gazebo-like lidar (271 beams) + 0.1 s latency, S1..S5, 3 seeds (15 runs)
  3. ablation   -- one-knob-at-a-time on S1_nominal & S3_busy, 5 seeds (50 runs)
  4. scaling    -- agent count {5, 10, 15, 20} at peak load (16 tasks/min), 5 seeds (20 runs)
  5. window     -- reservation window {4, 8, 12, 16} s on S1_nominal & S3_busy, 3 seeds (24 runs)

Usage:
    python3 benchmarks/paper_bench.py --workers 14
    python3 benchmarks/paper_bench.py --suites scenarios realistic --workers 14
"""

from __future__ import annotations

import argparse
import json
import os
import platform
import statistics
import subprocess
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "core"))

import yaml  # noqa: E402


def _run_job(job: dict) -> dict:
    from nrda_fleet.agent import AgentConfig
    from nrda_fleet.bus import CommProfile
    from nrda_fleet.geom import OrientedBox, boxes_overlap, inflate
    from nrda_fleet.lane_graph import LaneGraph
    from nrda_fleet.metrics import FleetLedger
    from nrda_fleet.sim2d import DynObstacle, Sim2D
    from nrda_fleet.site import Site
    from nrda_fleet.tasks import generate_workload

    t_wall = time.time()
    site = Site.load()
    graph = LaneGraph.load_or_build(site)
    spec = job["spec"]
    seed = job["seed"]
    comm = CommProfile.lossy(spec["comm_loss"]) if spec.get("comm_loss") else CommProfile()
    cfg_kw = dict(job.get("cfg", {}))
    latency = job.get("latency", 0.0)
    cfg_kw["latency"] = latency
    cfg = AgentConfig(**cfg_kw)
    sim = Sim2D(
        site,
        graph,
        cfg,
        robots=spec.get("robots", 20),
        seed=seed,
        comm=comm,
        lidar=job.get("lidar", True),
        beams=job.get("beams", 91),
        latency=latency,
    )
    ledger = FleetLedger()
    sim.bus.observers.append(lambda m: ledger.on_message(m, sim.t))
    stations = {n: node.station for n, node in graph.stations.items()}
    tasks = generate_workload(stations, spec["tasks"], spec["rate"], seed, t0=5.0)
    sim.add_tasks(tasks)

    deferred_blocks = [
        [f"obs_{i + 1}", x, y, 1.1, 0.9, t_on, t_off]
        for i, (x, y, t_on, t_off) in enumerate(spec.get("blockages", []))
    ]
    for rid, t_fail in spec.get("failures", []):
        if rid in sim.robots:
            sim.fail_robot(rid, t_fail)

    def _activate_clear_blocks(s):
        for blk in list(deferred_blocks):
            name, x, y, L, W, t_on, t_off = blk
            if s.t < t_on:
                continue
            box = OrientedBox(x, y, L, W, 0.0)
            amr = s.site.amr
            blocked = any(
                boxes_overlap(
                    inflate(box, amr.stop_distance(abs(r.v)) + 0.5),
                    r.box(amr.length, amr.width),
                )
                for r in s.robots.values()
            )
            if not blocked:
                s.obstacles.append(DynObstacle(name, x, y, L, W, s.t, t_off))
                deferred_blocks.remove(blk)

    sim.run(spec["duration"], callback=_activate_clear_blocks if deferred_blocks else None)
    for ev in sim.events:
        ledger.add_safety(ev)
    k = ledger.kpis()
    agents = [r.agent for r in sim.robots.values()]
    plan = sorted(x for a in agents for x in a.stats.plan_ms)
    tick = sorted(x for a in agents for x in a.stats.tick_ms)
    res = {
        "suite": job["suite"],
        "label": job["label"],
        "scenario": job["scenario"],
        "seed": seed,
        "robots": len(agents),
        "beams": job.get("beams", 91),
        "latency": latency,
        "cfg": cfg_kw,
        "duration": spec["duration"],
        "wall_s": round(time.time() - t_wall, 1),
        "tasks_released": sum(1 for t in tasks if t.release <= spec["duration"]),
        "tasks_completed": k["tasks_completed"],
        "completion_rate_pct": k["completion_rate_pct"],
        "throughput_per_hour": k["throughput_per_hour"],
        "latency_mean_s": k["latency_mean_s"],
        "latency_p50_s": k["latency_p50_s"],
        "latency_p95_s": k["latency_p95_s"],
        "assign_wait_mean_s": k["assign_wait_mean_s"],
        "mission_engaged_pct": k["mission_engaged_pct"],
        "mission_moving_pct": k["mission_moving_pct"],
        "collisions": sum(1 for e in sim.events if e.level == "COLLISION"),
        "collisions_robot_robot": sum(
            1 for e in sim.events if e.level == "COLLISION" and e.other.startswith("AMR_")
        ),
        "collisions_static": sum(
            1 for e in sim.events if e.level == "COLLISION" and not e.other.startswith("AMR_")
        ),
        "near_misses": sum(1 for e in sim.events if e.level == "NEAR_MISS"),
        "avoided": sum(1 for e in sim.events if e.level == "AVOIDED"),
        "min_gap_m": round(sim.min_gap, 3) if sim.min_gap != float("inf") else None,
        "safety_brakes": sum(a.stats.safety_brakes for a in agents),
        "risk_brakes": sum(a.stats.risk_brakes for a in agents),
        "waits": sum(a.stats.waits for a in agents),
        "wait_time_s": round(sum(a.stats.wait_time for a in agents), 1),
        "distance_m": round(sum(a.stats.distance for a in agents), 1),
        "replans": sum(a.stats.replans for a in agents),
        "reroutes": sum(a.stats.reroutes for a in agents),
        "bypasses": sum(a.stats.bypasses for a in agents),
        "deadlocks_resolved": k["deadlocks_resolved"],
        "deadlock_recovery_attempts": sum(a.stats.deadlocks for a in agents),
        "deadlocks_timed_out": k["deadlocks_timed_out"],
        "deadlocks_escalated": k["deadlocks_escalated"],
        "standoffs": sum(a.stats.standoffs for a in agents),
        "standoff_yields": sum(a.stats.standoff_yields for a in agents),
        "dead_chains": sum(a.stats.dead_chains for a in agents),
        "plan_ms_p50": round(statistics.median(plan), 2) if plan else None,
        "plan_ms_p95": round(plan[int(0.95 * (len(plan) - 1))], 2) if plan else None,
        "tick_ms_p95": round(tick[int(0.95 * (len(tick) - 1))], 2) if tick else None,
        "messages_sent": sim.bus.sent,
        "messages_dropped": sim.bus.dropped,
        "bytes_per_robot_s": round(sim.bus.bytes / max(len(agents), 1) / spec["duration"], 1),
    }
    out_path = Path(job["out_dir"]) / f"{job['suite']}__{job['label']}__s{seed}.json"
    out_path.write_text(json.dumps(res, indent=1))
    return res


def _build_jobs(suites: list[str], scen: dict, raw_dir: Path) -> list[dict]:
    jobs: list[dict] = []
    if "scenarios" in suites:
        for name, spec in scen.items():
            for s in range(1, 6):
                jobs.append({
                    "suite": "scenarios", "label": name, "scenario": name,
                    "spec": dict(spec), "seed": s, "out_dir": str(raw_dir),
                    "beams": 91, "latency": 0.0, "cfg": {},
                })
    if "realistic" in suites:
        for name in ["S1_nominal", "S2_blockages", "S3_busy", "S4_lossy_comms", "S5_robot_failure"]:
            for s in range(1, 4):
                jobs.append({
                    "suite": "realistic", "label": name, "scenario": name,
                    "spec": dict(scen[name]), "seed": s, "out_dir": str(raw_dir),
                    "beams": 271, "latency": 0.1, "cfg": {},
                })
    if "ablation" in suites:
        variants = [
            ("A0_base", {"gd_rhcr": False, "pibt_tp": False, "pack_zone_cap": 99, "live_congestion": False}),
            ("A1_pibt_tp", {"gd_rhcr": False, "pibt_tp": True, "pack_zone_cap": 99, "live_congestion": False}),
            ("A2_pack_cap", {"gd_rhcr": False, "pibt_tp": True, "pack_zone_cap": 2, "live_congestion": False}),
            ("A3_live_cong", {"gd_rhcr": False, "pibt_tp": True, "pack_zone_cap": 2, "live_congestion": True}),
            # A4_full_nrda_fa matches scenarios/{S1_nominal,S3_busy} defaults (reused in summary)
        ]
        for sname in ["S1_nominal", "S3_busy"]:
            for vname, vcfg in variants:
                for s in range(1, 4):
                    jobs.append({
                        "suite": "ablation", "label": f"{sname}__{vname}", "scenario": sname,
                        "spec": dict(scen[sname]), "seed": s, "out_dir": str(raw_dir),
                        "beams": 91, "latency": 0.0, "cfg": vcfg,
                    })
    if "scaling" in suites:
        for n in [5, 10, 15]:  # n=20 matches scenarios/S3_busy defaults (reused in summary)
            spec = dict(scen["S3_busy"])
            spec["robots"] = n
            for s in range(1, 4):
                jobs.append({
                    "suite": "scaling", "label": f"n{n:02d}", "scenario": "S3_busy",
                    "spec": spec, "seed": s, "out_dir": str(raw_dir),
                    "beams": 91, "latency": 0.0, "cfg": {},
                })
    if "window" in suites:
        for sname in ["S1_nominal", "S3_busy"]:
            for w in [4.0, 12.0, 16.0]:  # w=8.0 matches scenarios/{S1_nominal,S3_busy} defaults
                for s in range(1, 4):
                    jobs.append({
                        "suite": "window", "label": f"{sname}__w{int(w):02d}", "scenario": sname,
                        "spec": dict(scen[sname]), "seed": s, "out_dir": str(raw_dir),
                        "beams": 91, "latency": 0.0, "cfg": {"window": w},
                    })
    return jobs


def _mean_std(vals: list[float]) -> tuple[float, float]:
    if not vals:
        return 0.0, 0.0
    if len(vals) == 1:
        return float(vals[0]), 0.0
    return float(statistics.mean(vals)), float(statistics.stdev(vals))


def _summarize(out_dir: Path) -> None:
    raw_dir = out_dir / "raw"
    rows = [json.loads(p.read_text()) for p in sorted(raw_dir.glob("*.json"))]
    grouped: dict[tuple[str, str], list[dict]] = {}
    for r in rows:
        grouped.setdefault((r["suite"], r["label"]), []).append(r)

    # Reuse exact matching default trials (seeds 1..3) so ablation/scaling/window tables are complete
    for sname in ("S1_nominal", "S3_busy"):
        base = [r for r in grouped.get(("scenarios", sname), []) if r["seed"] in (1, 2, 3)]
        if base:
            grouped.setdefault(("ablation", f"{sname}__A4_full_nrda_fa"), base)
            grouped.setdefault(("window", f"{sname}__w08"), base)
            if sname == "S3_busy":
                grouped.setdefault(("scaling", "n20"), base)

    summary = {"total_trials": len(rows), "groups": {}}
    lines = [
        "# NRDA-FA Paper Benchmark Summary",
        "",
        f"- Total trials: **{len(rows)}**",
        f"- Generated: `{time.strftime('%Y-%m-%d %H:%M:%S')}`",
        "",
    ]

    for suite in ["scenarios", "realistic", "ablation", "scaling", "window"]:
        skeys = sorted(k for k in grouped if k[0] == suite)
        if not skeys:
            continue
        lines.append(f"## Suite: `{suite}`")
        lines.append("")
        lines.append("| Config | n | Thru (/h) | Wait (s) | Lat mean (s) | Coll (RR/Stat) | Near | DRP Res | DRP Esc | Plan p95 (ms) | Bytes/r/s |")
        lines.append("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
        for _, label in skeys:
            grp = grouped[(suite, label)]
            tm, ts = _mean_std([r["throughput_per_hour"] for r in grp])
            wm, ws = _mean_std([r["wait_time_s"] for r in grp])
            lm, ls = _mean_std([r["latency_mean_s"] for r in grp])
            pm, ps = _mean_std([r["plan_ms_p95"] for r in grp if r["plan_ms_p95"] is not None])
            bm, bs = _mean_std([r["bytes_per_robot_s"] for r in grp])
            c_rr = sum(r["collisions_robot_robot"] for r in grp)
            c_st = sum(r["collisions_static"] for r in grp)
            nm = sum(r["near_misses"] for r in grp)
            res = sum(r["deadlocks_resolved"] for r in grp)
            esc = sum(r["deadlocks_escalated"] for r in grp)
            summary["groups"][f"{suite}/{label}"] = {
                "n": len(grp),
                "throughput_mean": round(tm, 2), "throughput_std": round(ts, 2),
                "wait_mean_s": round(wm, 1), "wait_std_s": round(ws, 1),
                "latency_mean_s": round(lm, 1), "latency_std_s": round(ls, 1),
                "collisions_rr": c_rr, "collisions_static": c_st,
                "near_misses": nm,
                "deadlocks_resolved": res, "deadlocks_escalated": esc,
                "plan_ms_p95_mean": round(pm, 2), "plan_ms_p95_std": round(ps, 2),
                "bytes_per_robot_s_mean": round(bm, 1),
            }
            lines.append(
                f"| `{label}` | {len(grp)} | {tm:.1f}±{ts:.1f} | {wm:.1f}±{ws:.1f} | "
                f"{lm:.1f}±{ls:.1f} | {c_rr}/{c_st} | {nm} | {res} | {esc} | "
                f"{pm:.1f}±{ps:.1f} | {bm:.0f} |"
            )
        lines.append("")

    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2))
    (out_dir / "summary.md").write_text("\n".join(lines) + "\n")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--suites", nargs="*",
        default=["scenarios", "realistic", "ablation", "scaling", "window"],
    )
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument("--out", default=str(ROOT / "audit" / "paper_bench"))
    args = ap.parse_args()

    out_dir = Path(args.out)
    raw_dir = out_dir / "raw"
    raw_dir.mkdir(parents=True, exist_ok=True)

    with open(HERE / "scenarios" / "scenarios.yaml") as f:
        scen = yaml.safe_load(f)

    # Record exact provenance once
    commit = subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"], text=True).strip()
    meta = {
        "commit": commit,
        "python": platform.python_version(),
        "os": platform.platform(),
        "cpu_count": os.cpu_count(),
        "workers": args.workers,
        "suites": args.suites,
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
    }
    (out_dir / "meta.json").write_text(json.dumps(meta, indent=2))

    # Build lane graph cache once before forking
    from nrda_fleet.lane_graph import LaneGraph
    from nrda_fleet.site import Site
    LaneGraph.load_or_build(Site.load())

    jobs = _build_jobs(args.suites, scen, raw_dir)
    # Skip already completed trials so interrupted runs resume cleanly
    todo = [j for j in jobs if not (raw_dir / f"{j['suite']}__{j['label']}__s{j['seed']}.json").exists()]
    print(f"Total jobs: {len(jobs)}, remaining: {len(todo)}, workers: {args.workers}, commit: {commit}", flush=True)
    t0 = time.time()
    done = 0
    failed = 0
    if todo:
        with ProcessPoolExecutor(args.workers) as ex:
            futs = {ex.submit(_run_job, j): j for j in todo}
            for fut in as_completed(futs):
                j = futs[fut]
                done += 1
                try:
                    r = fut.result()
                    print(
                        f"[{time.time() - t0:6.0f}s] ({done}/{len(todo)}) "
                        f"{j['suite']}/{j['label']} s{j['seed']}: "
                        f"{r['throughput_per_hour']:5.1f}/h, wait {r['wait_time_s']:6.1f}s, "
                        f"coll {r['collisions_robot_robot']}/{r['collisions_static']}, "
                        f"nm {r['near_misses']}, esc {r['deadlocks_escalated']}, "
                        f"p95 {r['plan_ms_p95']}ms ({r['wall_s']}s)",
                        flush=True,
                    )
                except Exception as e:  # noqa: BLE001
                    failed += 1
                    print(f"[ERR] {j['suite']}/{j['label']} s{j['seed']}: {e!r}", flush=True)
    _summarize(out_dir)
    print(f"DONE in {time.time() - t0:.1f}s (failed={failed}). Summary: {out_dir / 'summary.md'}", flush=True)


if __name__ == "__main__":
    main()
