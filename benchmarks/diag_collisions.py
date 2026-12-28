#!/usr/bin/env python3
"""Replay the 7 collision-bearing benchmark trials with a 5 s flight recorder.

Captures ground-truth poses, commanded vs. executed velocities, safety vetoes,
arbiter ownership, waits, legs, bypass state, peer-heard ages, and DRP state
leading up to every COLLISION event. Zero changes to ``core/``.
"""

from __future__ import annotations

import collections
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "core"))
sys.path.insert(0, str(HERE))

import yaml  # noqa: E402

OUT_DIR = ROOT / "audit" / "diag_collisions"

CASES = [
    {"id": "A1_pibt_tp_s1", "map": "M1_nrds", "scenario": "S1_nominal", "seed": 1, "beams": 91, "latency": 0.0,
     "cfg": {"gd_rhcr": False, "pibt_tp": True, "pack_zone_cap": 99, "live_congestion": False}},
    {"id": "A2_pack_cap_s1", "map": "M1_nrds", "scenario": "S1_nominal", "seed": 1, "beams": 91, "latency": 0.0,
     "cfg": {"gd_rhcr": False, "pibt_tp": True, "pack_zone_cap": 2, "live_congestion": False}},
    {"id": "window_w12_s1", "map": "M1_nrds", "scenario": "S3_busy", "seed": 1, "beams": 91, "latency": 0.0,
     "cfg": {"window": 12.0}},
    {"id": "realistic_S2_s1", "map": "M1_nrds", "scenario": "S2_blockages", "seed": 1, "beams": 271, "latency": 0.1,
     "cfg": {}},
    {"id": "realistic_S2_s2", "map": "M1_nrds", "scenario": "S2_blockages", "seed": 2, "beams": 271, "latency": 0.1,
     "cfg": {}},
    {"id": "S5_failure_s4", "map": "M1_nrds", "scenario": "S5_robot_failure", "seed": 4, "beams": 91, "latency": 0.0,
     "cfg": {}},
    {"id": "M4_S3_s1", "map": "M4_deeptree", "scenario": "S3_busy", "seed": 1, "beams": 91, "latency": 0.0,
     "cfg": {}},
]


def _replay_one(case: dict) -> dict:
    from maps import load_map
    from nrda_fleet.agent import AgentConfig
    from nrda_fleet.bus import CommProfile
    from nrda_fleet.geom import OrientedBox, boxes_overlap, inflate
    from nrda_fleet.sim2d import DynObstacle, Sim2D
    from nrda_fleet.tasks import generate_workload

    t0 = time.time()
    with open(HERE / "scenarios" / "scenarios.yaml") as f:
        scen = yaml.safe_load(f)
    spec = dict(scen[case["scenario"]])
    site, graph = load_map(case["map"], spec.get("robots", 20))
    comm = CommProfile.lossy(spec["comm_loss"]) if spec.get("comm_loss") else CommProfile()
    cfg_kw = dict(case.get("cfg", {}))
    cfg_kw["latency"] = case["latency"]
    cfg = AgentConfig(**cfg_kw)
    sim = Sim2D(
        site, graph, cfg, robots=spec.get("robots", 20), seed=case["seed"],
        comm=comm, lidar=True, beams=case["beams"], latency=case["latency"],
    )
    stations = {n: node.station for n, node in graph.stations.items()}
    tasks = generate_workload(stations, spec["tasks"], spec["rate"], case["seed"], t0=5.0)
    sim.add_tasks(tasks)

    deferred_blocks = [
        [f"obs_{i + 1}", x, y, 1.1, 0.9, t_on, t_off]
        for i, (x, y, t_on, t_off) in enumerate(spec.get("blockages", []))
    ]
    for rid, t_fail in spec.get("failures", []):
        if rid in sim.robots:
            sim.fail_robot(rid, t_fail)

    ring: dict[str, collections.deque] = {rid: collections.deque(maxlen=40) for rid in sim.robots}
    recorded_idx = 0
    captures: list[dict] = []

    def _snap_robot(rid: str, r) -> dict:
        a = r.agent
        w0 = a.plan.waits[0] if (getattr(a, "plan", None) and a.plan.waits) else None
        l0 = a.legs[0] if a.legs else None
        cmd = getattr(a, "_last_cmd", (0.0, 0.0))
        arb_gates = list(getattr(a.arbiter, "active_gates", lambda: [])()) if hasattr(a, "arbiter") else []
        return {
            "t": round(sim.t, 2),
            "x": round(r.x, 3), "y": round(r.y, 3), "th": round(r.th, 3),
            "v": round(r.v, 3), "w": round(r.w, 3),
            "cmd": [round(float(cmd[0]), 3), round(float(cmd[1]), 3)] if isinstance(cmd, (tuple, list)) else str(cmd),
            "mode": a.mode, "goal": a.goal,
            "wait": list(a.waiting_for),
            "first_wait": repr(w0) if w0 else "",
            "first_leg": repr(l0) if l0 else "",
            "safety_reason": getattr(a, "_last_safety_reason", ""),
            "bypass": a.bypass.state_name() if a.bypass is not None else "",
            "impatient": bool(a.book.impatient),
            "backed_off": bool(getattr(a, "_backed_off", False)),
            "drp_prio": getattr(a, "_drp_prio_rid", ""),
            "drp_plans": len(getattr(a, "_drp_plans", {})),
            "last_ev": repr(a.events[-1]) if getattr(a, "events", None) else "",
        }

    def _cb(s):
        nonlocal recorded_idx
        for blk in list(deferred_blocks):
            name, x, y, L, W, t_on, t_off = blk
            if s.t < t_on:
                continue
            box = OrientedBox(x, y, L, W, 0.0)
            amr = s.site.amr
            blocked = any(
                boxes_overlap(inflate(box, amr.stop_distance(abs(r.v)) + 0.5), r.box(amr.length, amr.width))
                for r in s.robots.values()
            )
            if not blocked:
                s.obstacles.append(DynObstacle(name, x, y, L, W, s.t, t_off))
                deferred_blocks.remove(blk)
        # sample ring buffer ~ every 0.15 s
        if abs((s.t * 20) % 3) < 0.5:
            for rid, r in s.robots.items():
                ring[rid].append(_snap_robot(rid, r))
        while recorded_idx < len(s.events):
            ev = s.events[recorded_idx]
            recorded_idx += 1
            if ev.level == "COLLISION":
                rids = list(ev.robots)
                rid = rids[0] if rids else ""
                other = ev.other or (rids[1] if len(rids) > 1 else "")
                peer_ages = {}
                if rid in s.robots and other in s.robots:
                    peer_ages[other] = round(s.t - s.robots[rid].agent.peer_heard.get(other, -1e9), 3)
                    peer_ages[rid] = round(s.t - s.robots[other].agent.peer_heard.get(rid, -1e9), 3)
                captures.append({
                    "event": ev.__dict__,
                    "peer_ages": peer_ages,
                    "robot_trace": list(ring.get(rid, ()))[-25:],
                    "other_trace": list(ring.get(other, ()))[-25:] if other in ring else [],
                })

    sim.run(spec["duration"], callback=_cb)
    out = {
        "id": case["id"],
        "case": case,
        "wall_s": round(time.time() - t0, 1),
        "n_collisions": len(captures),
        "captures": captures,
    }
    (OUT_DIR / f"{case['id']}.json").write_text(json.dumps(out, indent=1))
    return {"id": case["id"], "wall_s": out["wall_s"], "n_collisions": len(captures),
            "events": [c["event"] for c in captures]}


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    print(f"Replaying {len(CASES)} collision trials on 7 workers...", flush=True)
    t0 = time.time()
    with ProcessPoolExecutor(7) as ex:
        futs = {ex.submit(_replay_one, c): c["id"] for c in CASES}
        for fut in as_completed(futs):
            cid = futs[fut]
            try:
                r = fut.result()
                print(f"[{time.time()-t0:5.0f}s] {cid:18s}: {r['n_collisions']} collisions ({r['wall_s']}s)", flush=True)
                for ev in r["events"]:
                    print("   ", ev, flush=True)
            except Exception as e:  # noqa: BLE001
                print(f"[ERR] {cid}: {e!r}", flush=True)


if __name__ == "__main__":
    main()
