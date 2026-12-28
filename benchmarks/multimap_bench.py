#!/usr/bin/env python3
"""Run NRDA-FA across M2_fulfillment, M3_sortation, and M4_deeptree (zero changes to core/).

Saves per-trial JSON under ``audit/multimap_bench/raw/``, combines with exact
matching ``M1_nrds`` trials (seeds 1..3) from ``audit/paper_bench/raw/``, and
writes ``audit/multimap_bench/summary.{json,md}``.
"""

from __future__ import annotations

import argparse
import json
import os
import statistics
import subprocess
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "core"))
sys.path.insert(0, str(HERE))

import yaml  # noqa: E402


def _run_job(job: dict) -> dict:
    from maps import load_map
    from nrda_fleet.agent import AgentConfig
    from nrda_fleet.bus import CommProfile
    from nrda_fleet.metrics import FleetLedger
    from nrda_fleet.sim2d import Sim2D
    from nrda_fleet.tasks import generate_workload

    t_wall = time.time()
    map_name = job["map"]
    spec = job["spec"]
    seed = job["seed"]
    site, graph = load_map(map_name, spec.get("robots", 20))
    cfg = AgentConfig()
    sim = Sim2D(site, graph, cfg, robots=spec.get("robots", 20), seed=seed,
                comm=CommProfile(), lidar=True, beams=91, latency=0.0)
    ledger = FleetLedger()
    sim.bus.observers.append(lambda m: ledger.on_message(m, sim.t))
    stations = {n: node.station for n, node in graph.stations.items()}
    tasks = generate_workload(stations, spec["tasks"], spec["rate"], seed, t0=5.0)
    sim.add_tasks(tasks)
    sim.run(spec["duration"])
    for ev in sim.events:
        ledger.add_safety(ev)
    k = ledger.kpis()
    agents = [r.agent for r in sim.robots.values()]
    plan = sorted(x for a in agents for x in a.stats.plan_ms)
    res = {
        "map": map_name,
        "scenario": job["scenario"],
        "seed": seed,
        "robots": len(agents),
        "lines": len(graph.lines),
        "xings": len(graph.xings),
        "duration": spec["duration"],
        "wall_s": round(time.time() - t_wall, 1),
        "tasks_released": sum(1 for t in tasks if t.release <= spec["duration"]),
        "tasks_completed": k["tasks_completed"],
        "throughput_per_hour": k["throughput_per_hour"],
        "latency_mean_s": k["latency_mean_s"],
        "wait_time_s": round(sum(a.stats.wait_time for a in agents), 1),
        "collisions": sum(1 for e in sim.events if e.level == "COLLISION"),
        "collisions_robot_robot": sum(1 for e in sim.events if e.level == "COLLISION" and e.other.startswith("AMR_")),
        "collisions_static": sum(1 for e in sim.events if e.level == "COLLISION" and not e.other.startswith("AMR_")),
        "near_misses": sum(1 for e in sim.events if e.level == "NEAR_MISS"),
        "deadlocks_resolved": k["deadlocks_resolved"],
        "deadlocks_escalated": k["deadlocks_escalated"],
        "plan_ms_p95": round(plan[int(0.95 * (len(plan) - 1))], 2) if plan else None,
        "bytes_per_robot_s": round(sim.bus.bytes / max(len(agents), 1) / spec["duration"], 1),
    }
    out_path = Path(job["out_dir"]) / f"{map_name}__{job['scenario']}__s{seed}.json"
    out_path.write_text(json.dumps(res, indent=1))
    return res


def _mean_std(vals: list[float]) -> tuple[float, float]:
    if not vals:
        return 0.0, 0.0
    if len(vals) == 1:
        return float(vals[0]), 0.0
    return float(statistics.mean(vals)), float(statistics.stdev(vals))


def _summarize(out_dir: Path) -> None:
    raw_dir = out_dir / "raw"
    grouped: dict[tuple[str, str], list[dict]] = {}
    for p in sorted(raw_dir.glob("*.json")):
        r = json.loads(p.read_text())
        grouped.setdefault((r["map"], r["scenario"]), []).append(r)
    # Include exact matching M1_nrds runs (seeds 1..3) from audit/paper_bench/raw/
    m1_dir = ROOT / "audit" / "paper_bench" / "raw"
    for sc in ("S1_nominal", "S3_busy"):
        for s in (1, 2, 3):
            fp = m1_dir / f"scenarios__{sc}__s{s}.json"
            if fp.exists():
                r = json.loads(fp.read_text())
                grouped.setdefault(("M1_nrds", sc), []).append(r)

    summary = {"groups": {}}
    lines = [
        "# NRDA-FA Cross-Map Benchmark Summary",
        "",
        "| Map | Scenario | n | Thru (/h) | Wait (s) | Lat (s) | Coll (RR/St) | Near | DRP Res | DRP Esc | Plan p95 (ms) | KiB/r/s |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for m in ("M1_nrds", "M2_fulfillment", "M3_sortation", "M4_deeptree"):
        for sc in ("S1_nominal", "S3_busy"):
            grp = grouped.get((m, sc), [])
            if not grp:
                continue
            tm, ts = _mean_std([r["throughput_per_hour"] for r in grp])
            wm, ws = _mean_std([r["wait_time_s"] for r in grp])
            lm, ls = _mean_std([r["latency_mean_s"] for r in grp])
            pm, ps = _mean_std([r["plan_ms_p95"] for r in grp if r["plan_ms_p95"] is not None])
            bm, _ = _mean_std([r["bytes_per_robot_s"] for r in grp])
            c_rr = sum(r["collisions_robot_robot"] for r in grp)
            c_st = sum(r["collisions_static"] for r in grp)
            nm = sum(r["near_misses"] for r in grp)
            res = sum(r["deadlocks_resolved"] for r in grp)
            esc = sum(r["deadlocks_escalated"] for r in grp)
            summary["groups"][f"{m}/{sc}"] = {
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
                f"| `{m}` | `{sc}` | {len(grp)} | {tm:.1f}±{ts:.1f} | {wm:.1f}±{ws:.1f} | "
                f"{lm:.1f}±{ls:.1f} | {c_rr}/{c_st} | {nm} | {res} | {esc} | "
                f"{pm:.1f}±{ps:.1f} | {bm/1024:.1f} |"
            )
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2))
    (out_dir / "summary.md").write_text("\n".join(lines) + "\n")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--workers", type=int, default=14)
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--out", default=str(ROOT / "audit" / "multimap_bench"))
    args = ap.parse_args()

    out_dir = Path(args.out)
    raw_dir = out_dir / "raw"
    raw_dir.mkdir(parents=True, exist_ok=True)
    with open(HERE / "scenarios" / "scenarios.yaml") as f:
        scen = yaml.safe_load(f)

    jobs = [
        {"map": m, "scenario": sc, "spec": dict(scen[sc]), "seed": s, "out_dir": str(raw_dir)}
        for m in ("M2_fulfillment", "M3_sortation", "M4_deeptree")
        for sc in ("S1_nominal", "S3_busy")
        for s in range(1, args.seeds + 1)
    ]
    todo = [j for j in jobs if not (raw_dir / f"{j['map']}__{j['scenario']}__s{j['seed']}.json").exists()]
    commit = subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"], text=True).strip()
    print(f"Total jobs: {len(jobs)}, remaining: {len(todo)}, workers: {args.workers}, commit: {commit}", flush=True)
    t0 = time.time()
    done = failed = 0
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
                        f"{j['map']}/{j['scenario']} s{j['seed']}: "
                        f"{r['throughput_per_hour']:5.1f}/h, wait {r['wait_time_s']:6.1f}s, "
                        f"coll {r['collisions_robot_robot']}/{r['collisions_static']}, "
                        f"nm {r['near_misses']}, esc {r['deadlocks_escalated']}, "
                        f"p95 {r['plan_ms_p95']}ms ({r['wall_s']}s)",
                        flush=True,
                    )
                except Exception as e:  # noqa: BLE001
                    failed += 1
                    print(f"[ERR] {j['map']}/{j['scenario']} s{j['seed']}: {e!r}", flush=True)
    _summarize(out_dir)
    print(f"DONE in {time.time() - t0:.1f}s (failed={failed}). Summary: {out_dir / 'summary.md'}", flush=True)


if __name__ == "__main__":
    main()
