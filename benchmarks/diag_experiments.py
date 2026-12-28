#!/usr/bin/env python3
"""Diagnostic experiment suite for Priorities 2, 3, and 4.

* **m4_scale** -- M4_deeptree with n in {5, 10, 15, 20} under identical S3_busy
  workload (3 seeds = 12 runs), capturing persistent stalls, backlog, oldest
  unfinished task age, censored latency, and recovery displacement.
* **factorial** -- M1_nrds 2x2 factorial of lidar beams {91, 271} x actuation
  latency {0.0, 0.1} s on S1_nominal & S3_busy (3 matched seeds = 24 runs).
* **baseline** -- Fixed-priority space-time baseline (same CBBA allocator,
  controller, safety layer; pibt_tp=False, gd_rhcr=False, pack_zone_cap=99,
  live_congestion=False, bypass=False) vs. full NRDA-FA on M1_nrds &
  M4_deeptree (S1_nominal & S3_busy, 3 matched seeds = 24 runs).

Zero changes to ``core/``. All raw JSONs saved under ``audit/diag_experiments/``.
"""

from __future__ import annotations

import argparse
import json
import os
import statistics
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "core"))
sys.path.insert(0, str(HERE))

import yaml  # noqa: E402

OUT_DIR = ROOT / "audit" / "diag_experiments"


def _run_job(job: dict) -> dict:
    from maps import load_map
    from nrda_fleet.agent import MOVING, AgentConfig
    from nrda_fleet.bus import CommProfile
    from nrda_fleet.metrics import FleetLedger
    from nrda_fleet.sim2d import Sim2D
    from nrda_fleet.tasks import generate_workload

    t_wall = time.time()
    spec = dict(job["spec"])
    n_robots = job.get("robots", spec.get("robots", 20))
    site, graph = load_map(job["map"], n_robots)
    cfg_kw = dict(job.get("cfg", {}))
    latency = job.get("latency", 0.0)
    cfg_kw["latency"] = latency
    cfg = AgentConfig(**cfg_kw)
    sim = Sim2D(
        site, graph, cfg, robots=n_robots, seed=job["seed"],
        comm=CommProfile(), lidar=True, beams=job.get("beams", 91), latency=latency,
    )
    ledger = FleetLedger()
    sim.bus.observers.append(lambda m: ledger.on_message(m, sim.t))
    stations = {n: node.station for n, node in graph.stations.items()}
    tasks = generate_workload(stations, spec["tasks"], spec["rate"], job["seed"], t0=5.0)
    sim.add_tasks(tasks)

    # Track persistent stalls (stationary >= 20 s in MOVING mode) and task completion timestamps
    last_pos: dict[str, tuple[float, float, float]] = {}
    stall_accum: dict[str, float] = {rid: 0.0 for rid in sim.robots}
    persistent_stall_s: dict[str, float] = {rid: 0.0 for rid in sim.robots}
    last_sample = -1.0

    def _cb(s):
        nonlocal last_sample
        if s.t - last_sample < 1.0:
            return
        dt = s.t - last_sample if last_sample >= 0 else 0.0
        last_sample = s.t
        for rid, r in s.robots.items():
            a = r.agent
            prev = last_pos.get(rid)
            if prev is None:
                last_pos[rid] = (r.x, r.y, s.t)
                continue
            moved = ((r.x - prev[0]) ** 2 + (r.y - prev[1]) ** 2) ** 0.5
            if a.mode in MOVING and moved < 0.25:
                stall_accum[rid] += dt
                if stall_accum[rid] >= 20.0:
                    persistent_stall_s[rid] += dt
            else:
                stall_accum[rid] = 0.0
                last_pos[rid] = (r.x, r.y, s.t)

    sim.run(spec["duration"], callback=_cb)
    for ev in sim.events:
        ledger.add_safety(ev)
    k = ledger.kpis()
    agents = [r.agent for r in sim.robots.values()]
    plan = sorted(x for a in agents for x in a.stats.plan_ms)

    # Censored latency so unfinished jobs cannot disappear
    dur = float(spec["duration"])
    released = [t for t in tasks if t.release <= dur]
    done_ids = {tid for tid, rec in ledger.tasks.items() if rec.t_done > 0.0}
    unfinished = [t for t in released if t.task_id not in done_ids]
    censored_lats = []
    for t in released:
        rec = ledger.tasks.get(t.task_id)
        if rec and rec.t_done > 0.0:
            censored_lats.append(rec.t_done - t.release)
        else:
            censored_lats.append(dur - t.release)
    oldest_age = max((dur - t.release for t in unfinished), default=0.0)

    res = {
        "suite": job["suite"],
        "label": job["label"],
        "map": job["map"],
        "scenario": job["scenario"],
        "seed": job["seed"],
        "robots": n_robots,
        "beams": job.get("beams", 91),
        "latency": latency,
        "cfg": cfg_kw,
        "duration": dur,
        "wall_s": round(time.time() - t_wall, 1),
        "tasks_released": len(released),
        "tasks_completed": k["tasks_completed"],
        "backlog": len(unfinished),
        "oldest_unfinished_age_s": round(oldest_age, 1),
        "censored_latency_mean_s": round(statistics.mean(censored_lats), 1) if censored_lats else 0.0,
        "throughput_per_hour": k["throughput_per_hour"],
        "latency_mean_s": k["latency_mean_s"],
        "wait_time_s": round(sum(a.stats.wait_time for a in agents), 1),
        "persistent_stall_robots": sum(1 for v in persistent_stall_s.values() if v > 0),
        "persistent_stall_s": round(sum(persistent_stall_s.values()), 1),
        "collisions_rr": sum(1 for e in sim.events if e.level == "COLLISION" and e.other.startswith("AMR_")),
        "collisions_static": sum(1 for e in sim.events if e.level == "COLLISION" and not e.other.startswith("AMR_")),
        "near_misses": sum(1 for e in sim.events if e.level == "NEAR_MISS"),
        "deadlocks_resolved": k["deadlocks_resolved"],
        "deadlocks_escalated": k["deadlocks_escalated"],
        "plan_ms_p95": round(plan[int(0.95 * (len(plan) - 1))], 2) if plan else None,
        "kib_per_robot_s": round(sim.bus.bytes / max(n_robots, 1) / dur / 1024.0, 1),
    }
    out_path = Path(job["out_dir"]) / f"{job['suite']}__{job['label']}__s{job['seed']}.json"
    out_path.write_text(json.dumps(res, indent=1))
    return res


def _ms(vals: list[float]) -> str:
    if not vals:
        return "0.0±0.0"
    if len(vals) == 1:
        return f"{vals[0]:.1f}±0.0"
    return f"{statistics.mean(vals):.1f}±{statistics.stdev(vals):.1f}"


def _summarize(out_dir: Path) -> None:
    raw_dir = out_dir / "raw"
    grouped: dict[tuple[str, str], list[dict]] = {}
    for p in sorted(raw_dir.glob("*.json")):
        r = json.loads(p.read_text())
        grouped.setdefault((r["suite"], r["label"]), []).append(r)

    lines = ["# Diagnostic Experiments Summary (Priorities 2, 3 & 4)", ""]
    for suite in ("m4_scale", "factorial", "baseline"):
        keys = sorted(k for k in grouped if k[0] == suite)
        if not keys:
            continue
        lines.append(f"## Suite: `{suite}`")
        lines.append("")
        lines.append("| Config | n | Thru (/h) | Backlog | Oldest (s) | Cens.Lat (s) | Stall (s) | Coll RR/St | Near | Res/Esc | p95 (ms) | KiB/r/s |")
        lines.append("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
        for _, label in keys:
            g = grouped[(suite, label)]
            lines.append(
                f"| `{label}` | {len(g)} | {_ms([r['throughput_per_hour'] for r in g])} | "
                f"{_ms([r['backlog'] for r in g])} | {_ms([r['oldest_unfinished_age_s'] for r in g])} | "
                f"{_ms([r['censored_latency_mean_s'] for r in g])} | {_ms([r['persistent_stall_s'] for r in g])} | "
                f"{sum(r['collisions_rr'] for r in g)}/{sum(r['collisions_static'] for r in g)} | "
                f"{sum(r['near_misses'] for r in g)} | "
                f"{sum(r['deadlocks_resolved'] for r in g)}/{sum(r['deadlocks_escalated'] for r in g)} | "
                f"{_ms([r['plan_ms_p95'] for r in g if r['plan_ms_p95'] is not None])} | "
                f"{statistics.mean(r['kib_per_robot_s'] for r in g):.1f} |"
            )
        lines.append("")
    (out_dir / "summary.md").write_text("\n".join(lines) + "\n")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--suites", nargs="*", default=["m4_scale", "factorial", "baseline"])
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--seeds", type=int, default=3)
    args = ap.parse_args()

    raw_dir = OUT_DIR / "raw"
    raw_dir.mkdir(parents=True, exist_ok=True)
    with open(HERE / "scenarios" / "scenarios.yaml") as f:
        scen = yaml.safe_load(f)

    jobs = []
    if "m4_scale" in args.suites:
        for n in (5, 10, 15, 20):
            for s in range(1, args.seeds + 1):
                jobs.append({
                    "suite": "m4_scale", "label": f"M4_n{n:02d}", "map": "M4_deeptree",
                    "scenario": "S3_busy", "spec": scen["S3_busy"], "robots": n,
                    "seed": s, "beams": 91, "latency": 0.0, "cfg": {}, "out_dir": str(raw_dir),
                })
    if "factorial" in args.suites:
        for sc in ("S1_nominal", "S3_busy"):
            for beams, lat in ((91, 0.0), (271, 0.0), (91, 0.1), (271, 0.1)):
                for s in range(1, args.seeds + 1):
                    jobs.append({
                        "suite": "factorial", "label": f"{sc}__b{beams}_l{int(lat*100):02d}",
                        "map": "M1_nrds", "scenario": sc, "spec": scen[sc], "robots": 20,
                        "seed": s, "beams": beams, "latency": lat, "cfg": {}, "out_dir": str(raw_dir),
                    })
    if "baseline" in args.suites:
        fixed_cfg = {"pibt_tp": False, "gd_rhcr": False, "pack_zone_cap": 99,
                     "live_congestion": False, "bypass": False}
        for m in ("M1_nrds", "M4_deeptree"):
            for sc in ("S1_nominal", "S3_busy"):
                for vname, vcfg in (("fixed_prio", fixed_cfg), ("full_nrda_fa", {})):
                    for s in range(1, args.seeds + 1):
                        jobs.append({
                            "suite": "baseline", "label": f"{m}__{sc}__{vname}",
                            "map": m, "scenario": sc, "spec": scen[sc], "robots": 20,
                            "seed": s, "beams": 91, "latency": 0.0, "cfg": vcfg, "out_dir": str(raw_dir),
                        })

    todo = [j for j in jobs if not (raw_dir / f"{j['suite']}__{j['label']}__s{j['seed']}.json").exists()]
    print(f"Total jobs: {len(jobs)}, remaining: {len(todo)}, workers: {args.workers}", flush=True)
    t0 = time.time()
    done = failed = 0
    with ProcessPoolExecutor(args.workers) as ex:
        futs = {ex.submit(_run_job, j): j for j in todo}
        for fut in as_completed(futs):
            j = futs[fut]
            done += 1
            try:
                r = fut.result()
                print(
                    f"[{time.time()-t0:5.0f}s] ({done}/{len(todo)}) {j['suite']}/{j['label']} s{j['seed']}: "
                    f"thru {r['throughput_per_hour']:5.1f}/h, bklg {r['backlog']:3d}, "
                    f"stall {r['persistent_stall_s']:6.0f}s, coll {r['collisions_rr']}/{r['collisions_static']}, "
                    f"esc {r['deadlocks_escalated']} ({r['wall_s']}s)", flush=True,
                )
            except Exception as e:  # noqa: BLE001
                failed += 1
                print(f"[ERR] {j['suite']}/{j['label']} s{j['seed']}: {e!r}", flush=True)
    _summarize(OUT_DIR)
    print(f"DONE in {time.time()-t0:.1f}s (failed={failed}). Summary: {OUT_DIR / 'summary.md'}", flush=True)


if __name__ == "__main__":
    main()
