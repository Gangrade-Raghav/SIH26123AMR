#!/usr/bin/env python3
"""Paper v4 upgrade benchmark suite (n=10 matched seeds, 95% CIs, paired p-values).

Leaves all frozen ``audit/paper_bench/`` and ``audit/diag_experiments/`` results
untouched. Writes raw JSONs and ``summary.md`` under ``audit/paper_v4_bench/``.

Suites:
* ``latency_ablation`` -- M1_nrds (beams=271): ideal_0s vs v3_double (latency=0.1,
  latency_dedup=False) vs v4_dedup (latency=0.1, latency_dedup=True) on S1 & S3.
* ``external_baselines`` -- Matched-controller comparison of EXT_fixed_prio,
  EXT_pibt_tp (Okumura/Fujitani priority inheritance wrapper), and NRDA_FA_v4 on
  M1_nrds (0.0 & 0.1 s latency) and M4_deeptree (0.0 s) for S1 & S3.
* ``m4_admission`` -- M4_deeptree S3_busy at n in {10, 15, 20}: default
  (station_wip=4) vs tighter pocket admission (station_wip=2).
"""

from __future__ import annotations

import argparse
import json
import math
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

OUT_DIR = ROOT / "audit" / "paper_v4_bench"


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

    dur = float(spec["duration"])
    released = [t for t in tasks if t.release <= dur]
    done_ids = {tid for tid, rec in ledger.tasks.items() if rec.t_done > 0.0}
    unfinished = [t for t in released if t.task_id not in done_ids]
    censored_lats = [
        (ledger.tasks[t.task_id].t_done - t.release)
        if (t.task_id in ledger.tasks and ledger.tasks[t.task_id].t_done > 0.0)
        else (dur - t.release)
        for t in released
    ]
    oldest_age = max((dur - t.release for t in unfinished), default=0.0)

    res = {
        "suite": job["suite"],
        "label": job["label"],
        "group": job.get("group", job["label"]),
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
        "wait_time_s": round(sum(a.stats.wait_time for a in agents), 1),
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


def _ci95(vals: list[float]) -> str:
    if not vals:
        return "0.0±0.0"
    m = statistics.mean(vals)
    if len(vals) < 2:
        return f"{m:.1f}±0.0"
    sd = statistics.stdev(vals)
    ci = 1.96 * sd / math.sqrt(len(vals))
    return f"{m:.1f}±{sd:.1f} (±{ci:.1f})"


def _paired_p(a: list[dict], b: list[dict], key: str) -> str:
    """Paired Wilcoxon signed-rank p-value (fallback: paired t approximation)."""
    ma = {r["seed"]: r[key] for r in a}
    mb = {r["seed"]: r[key] for r in b}
    seeds = sorted(set(ma) & set(mb))
    if len(seeds) < 3:
        return "n/a"
    xa = [ma[s] for s in seeds]
    xb = [mb[s] for s in seeds]
    diffs = [y - x for x, y in zip(xa, xb)]
    if all(abs(d) < 1e-12 for d in diffs):
        return "1.000"
    try:
        from scipy.stats import wilcoxon
        _, p = wilcoxon(xa, xb)
        return f"{p:.4f}"
    except Exception:  # noqa: BLE001
        md = statistics.mean(diffs)
        sd = statistics.stdev(diffs)
        if sd == 0:
            return "<0.001"
        t_stat = abs(md) / (sd / math.sqrt(len(diffs)))
        p = math.erfc(t_stat / math.sqrt(2.0))
        return f"{p:.4f}*"


def _summarize(out_dir: Path) -> None:
    raw_dir = out_dir / "raw"
    grouped: dict[tuple[str, str], list[dict]] = {}
    for p in sorted(raw_dir.glob("*.json")):
        r = json.loads(p.read_text())
        grouped.setdefault((r["suite"], r["label"]), []).append(r)

    lines = ["# Paper v4 Upgrade Benchmark Summary (n=10 Matched Seeds, 95% CIs)", ""]
    for suite in ("latency_ablation", "external_baselines", "m4_admission"):
        keys = sorted(k for k in grouped if k[0] == suite)
        if not keys:
            continue
        lines.append(f"## Suite: `{suite}`")
        lines.append("")
        lines.append("| Config | n | Thru (/h) mean±SD (±95%CI) | Backlog | Stall (s) | Wait (s) | Coll RR/St | Res/Esc | p95 (ms) |")
        lines.append("|---|---:|---|---:|---:|---:|---:|---:|---:|")
        for _, label in keys:
            g = grouped[(suite, label)]
            lines.append(
                f"| `{label}` | {len(g)} | {_ci95([r['throughput_per_hour'] for r in g])} | "
                f"{statistics.mean(r['backlog'] for r in g):.1f} | "
                f"{statistics.mean(r['persistent_stall_s'] for r in g):.0f} | "
                f"{statistics.mean(r['wait_time_s'] for r in g):.0f} | "
                f"{sum(r['collisions_rr'] for r in g)}/{sum(r['collisions_static'] for r in g)} | "
                f"{sum(r['deadlocks_resolved'] for r in g)}/{sum(r['deadlocks_escalated'] for r in g)} | "
                f"{statistics.mean(r['plan_ms_p95'] for r in g if r['plan_ms_p95'] is not None):.1f} |"
            )
        lines.append("")

    # Paired comparisons
    pairs = [
        ("latency_ablation", "S1_nominal__v3_double", "S1_nominal__v4_dedup"),
        ("latency_ablation", "S3_busy__v3_double", "S3_busy__v4_dedup"),
        ("external_baselines", "M1_nrds__S1_nominal_l00__EXT_pibt_tp", "M1_nrds__S1_nominal_l00__NRDA_FA_v4"),
        ("external_baselines", "M1_nrds__S3_busy_l00__EXT_pibt_tp", "M1_nrds__S3_busy_l00__NRDA_FA_v4"),
        ("external_baselines", "M1_nrds__S1_nominal_l10__EXT_fixed_prio", "M1_nrds__S1_nominal_l10__NRDA_FA_v4"),
        ("external_baselines", "M1_nrds__S3_busy_l10__EXT_fixed_prio", "M1_nrds__S3_busy_l10__NRDA_FA_v4"),
        ("external_baselines", "M4_deeptree__S3_busy_l00__EXT_fixed_prio", "M4_deeptree__S3_busy_l00__NRDA_FA_v4"),
        ("m4_admission", "M4_n20__wip4", "M4_n20__wip2"),
    ]
    lines.append("## Paired Statistical Comparisons (Wilcoxon / approx.*)")
    lines.append("")
    lines.append("| Suite | A | B | Thru p | Stall p | Wait p |")
    lines.append("|---|---|---|---|---|---|")
    for s, la, lb in pairs:
        if (s, la) in grouped and (s, lb) in grouped:
            ga, gb = grouped[(s, la)], grouped[(s, lb)]
            lines.append(
                f"| `{s}` | `{la}` | `{lb}` | "
                f"{_paired_p(ga, gb, 'throughput_per_hour')} | "
                f"{_paired_p(ga, gb, 'persistent_stall_s')} | "
                f"{_paired_p(ga, gb, 'wait_time_s')} |"
            )
    lines.append("")
    (out_dir / "summary.md").write_text("\n".join(lines) + "\n")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--suites", nargs="*", default=["latency_ablation", "m4_admission", "external_baselines"])
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--seeds", type=int, default=10)
    args = ap.parse_args()

    raw_dir = OUT_DIR / "raw"
    raw_dir.mkdir(parents=True, exist_ok=True)
    with open(HERE / "scenarios" / "scenarios.yaml") as f:
        scen = yaml.safe_load(f)

    fixed_cfg = {"pibt_tp": False, "gd_rhcr": False, "pack_zone_cap": 99,
                 "live_congestion": False, "bypass": False, "latency_dedup": True}
    pibt_cfg = {"pibt_tp": True, "gd_rhcr": False, "pack_zone_cap": 99,
                "live_congestion": False, "bypass": False, "latency_dedup": True}
    v4_cfg = {"pibt_tp": True, "gd_rhcr": True, "pack_zone_cap": 2,
              "live_congestion": True, "bypass": True, "latency_dedup": True}

    jobs = []
    if "latency_ablation" in args.suites:
        for sc in ("S1_nominal", "S3_busy"):
            for lname, lat, dedup in (
                ("ideal_0s", 0.0, True),
                ("v3_double", 0.1, False),
                ("v4_dedup", 0.1, True),
            ):
                for s in range(1, args.seeds + 1):
                    jobs.append({
                        "suite": "latency_ablation", "label": f"{sc}__{lname}",
                        "map": "M1_nrds", "scenario": sc, "spec": scen[sc], "robots": 20,
                        "seed": s, "beams": 271, "latency": lat,
                        "cfg": {**v4_cfg, "latency_dedup": dedup}, "out_dir": str(raw_dir),
                    })
    if "m4_admission" in args.suites:
        for n in (15, 20):
            for wip in (4, 2):
                for s in range(1, args.seeds + 1):
                    jobs.append({
                        "suite": "m4_admission", "label": f"M4_n{n:02d}__wip{wip}",
                        "map": "M4_deeptree", "scenario": "S3_busy", "spec": scen["S3_busy"], "robots": n,
                        "seed": s, "beams": 91, "latency": 0.0,
                        "cfg": {**v4_cfg, "station_wip": wip}, "out_dir": str(raw_dir),
                    })
    if "external_baselines" in args.suites:
        combos = [
            ("M1_nrds", "S1_nominal", 0.0),
            ("M1_nrds", "S3_busy", 0.0),
            ("M1_nrds", "S1_nominal", 0.1),
            ("M1_nrds", "S3_busy", 0.1),
            ("M4_deeptree", "S3_busy", 0.0),
        ]
        for m, sc, lat in combos:
            for vname, vcfg in (("EXT_fixed_prio", fixed_cfg), ("EXT_pibt_tp", pibt_cfg), ("NRDA_FA_v4", v4_cfg)):
                for s in range(1, args.seeds + 1):
                    jobs.append({
                        "suite": "external_baselines",
                        "label": f"{m}__{sc}_l{int(lat*100):02d}__{vname}",
                        "map": m, "scenario": sc, "spec": scen[sc], "robots": 20,
                        "seed": s, "beams": 91, "latency": lat,
                        "cfg": vcfg, "out_dir": str(raw_dir),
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
                    f"thru {r['throughput_per_hour']:5.1f}/h, stall {r['persistent_stall_s']:5.0f}s, "
                    f"coll {r['collisions_rr']}/{r['collisions_static']}, esc {r['deadlocks_escalated']} "
                    f"({r['wall_s']}s)", flush=True,
                )
            except Exception as e:  # noqa: BLE001
                failed += 1
                print(f"[ERR] {j['suite']}/{j['label']} s{j['seed']}: {e!r}", flush=True)
    _summarize(OUT_DIR)
    print(f"DONE in {time.time()-t0:.1f}s (failed={failed}). Summary: {OUT_DIR / 'summary.md'}", flush=True)


if __name__ == "__main__":
    main()
