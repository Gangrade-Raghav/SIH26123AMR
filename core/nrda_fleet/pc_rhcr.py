"""Peer-Claim Windowed Replanner (PC-RHCR).

Heuristic peer-claim overlap planner inspired by rolling-horizon collision
resolution (RHCR; Li et al., AAAI 2021). **Naming note:** To avoid colliding
with *Group Decentralized RHCR (GD-RHCR)* introduced with a formal LI-MDP
duality proof by DeWeese, Li & Qu (arXiv:2608.17928, Aug 2026), this module
is named **PC-RHCR** — an ad-hoc ROS 2 / DDS claim-overlap adaptation rather
than a formal LI-MDP partition solver.

Partitions robots dynamically into small overlapping conflict groups (2..5 AMRs)
based on transitive space-time claim overlaps over a rolling horizon ``w``.
A deterministically elected leader (lowest ``id_key``) solves the group using
windowed prioritized planning **while robots are still moving**, broadcasting
proactive ``pass`` / ``yield`` / ``reroute`` directives over ``AlertMsg("gd_rhcr")``
(wire topic string retained for backwards compatibility with existing ROS 2 bags
and tests) so conflicts are cleared *before* robots stop and deadlock.

Zero central server, zero ROS message schema changes.
"""

from __future__ import annotations

import json
from dataclasses import asdict, dataclass

from .ids import id_key

Res = tuple[str, int]
HORIZON_S = 10.0
PLAN_TTL_S = 4.0
MAX_GROUP = 5
SHORT_DELAY_S = 4.0


@dataclass(frozen=True)
class MemberState:
    rid: str
    priority: int
    exiting_deadend: bool
    loaded: bool
    wait_age: float
    claims: tuple[tuple[str, int, float, float], ...]  # (key, idx, start, end)


@dataclass(frozen=True)
class Directive:
    rid: str
    action: str  # "pass" | "yield" | "reroute"
    delay_s: float = 0.0
    avoid_res: Res | None = None


@dataclass(frozen=True)
class RHCRPlan:
    epoch: str
    leader: str
    members: tuple[str, ...]
    t_plan: float
    expires: float
    directives: tuple[Directive, ...]

    def directive_of(self, rid: str) -> Directive | None:
        return next((d for d in self.directives if d.rid == rid), None)

    def to_json(self) -> str:
        raw = asdict(self)
        for d in raw["directives"]:
            if d["avoid_res"] is not None:
                d["avoid_res"] = list(d["avoid_res"])
        return json.dumps(raw, separators=(",", ":"))

    @staticmethod
    def from_json(s: str) -> RHCRPlan:
        d = json.loads(s)
        dirs = tuple(
            Directive(
                x["rid"],
                x["action"],
                float(x.get("delay_s", 0.0)),
                tuple(x["avoid_res"]) if x["avoid_res"] is not None else None,
            )
            for x in d["directives"]
        )
        return RHCRPlan(
            d["epoch"],
            d["leader"],
            tuple(d["members"]),
            float(d["t_plan"]),
            float(d["expires"]),
            dirs,
        )


def _overlaps_window(a: MemberState, b: MemberState, now: float, horizon_s: float) -> bool:
    """True if members ``a`` and ``b`` have overlapping claims within [now, now + horizon_s]."""
    hi = now + horizon_s
    by_res: dict[Res, list[tuple[float, float]]] = {}
    for k, i, s, e in a.claims:
        if e <= now or s >= hi:
            continue
        by_res.setdefault((k, i), []).append((max(s, now), min(e, hi)))
    if not by_res:
        return False
    for k, i, s, e in b.claims:
        if e <= now or s >= hi:
            continue
        s0, e0 = max(s, now), min(e, hi)
        for as0, ae0 in by_res.get((k, i), ()):
            if as0 < e0 and s0 < ae0:
                return True
    return False


def find_conflict_group(
    me_rid: str,
    states: dict[str, MemberState],
    now: float,
    horizon_s: float = HORIZON_S,
    max_group: int = MAX_GROUP,
) -> list[str]:
    """Transitive closure of space-time overlaps containing ``me_rid``, capped at ``max_group``."""
    if me_rid not in states:
        return []
    group = {me_rid}
    frontier = [me_rid]
    while frontier and len(group) < max_group:
        cur = frontier.pop(0)
        sc = states[cur]
        for other in sorted(states, key=id_key):
            if other in group or len(group) >= max_group:
                continue
            if _overlaps_window(sc, states[other], now, horizon_s):
                group.add(other)
                frontier.append(other)
    return sorted(group, key=id_key) if len(group) >= 2 else []


def elect_leader(group: list[str]) -> str:
    """Deterministic decentralized leader election: lowest AMR number in the group."""
    return min(group, key=id_key)


def _rank_key(st: MemberState) -> tuple:
    """Higher urgency sorts first: dead-end exiters, loaded deliveries, longest waiters, higher priority."""
    return (
        -int(st.exiting_deadend),
        -int(st.loaded),
        -round(st.wait_age, 1),
        -st.priority,
        id_key(st.rid),
    )


def solve_group(
    group_states: list[MemberState],
    now: float,
    horizon_s: float = HORIZON_S,
    ttl_s: float = PLAN_TTL_S,
) -> RHCRPlan:
    """Windowed prioritized planning over one compact local conflict group."""
    members = tuple(sorted((s.rid for s in group_states), key=id_key))
    leader = elect_leader(list(members))
    ranked = sorted(group_states, key=_rank_key)
    hi = now + horizon_s
    reserved: dict[Res, list[tuple[float, float]]] = {}
    directives: list[Directive] = []

    for st in ranked:
        max_delay = 0.0
        worst_res: Res | None = None
        for k, i, s, e in st.claims:
            if e <= now or s >= hi:
                continue
            s0, e0 = max(s, now), min(e, hi)
            for rs, re in reserved.get((k, i), ()):
                if rs < e0 and s0 < re:
                    delay = re - s0
                    if delay > max_delay:
                        max_delay = delay
                        worst_res = (k, i)
        if max_delay <= 0.05:
            directives.append(Directive(st.rid, "pass", 0.0, None))
            shift = 0.0
        elif max_delay <= SHORT_DELAY_S:
            directives.append(Directive(st.rid, "yield", round(max_delay, 2), worst_res))
            shift = max_delay
        else:
            directives.append(Directive(st.rid, "reroute", round(max_delay, 2), worst_res))
            shift = 0.0
        if worst_res is None or max_delay <= SHORT_DELAY_S:
            for k, i, s, e in st.claims:
                if e <= now or s >= hi:
                    continue
                reserved.setdefault((k, i), []).append((max(s, now) + shift, min(e, hi) + shift))

    epoch = f"pcrhcr:{leader}:{int(round(now * 10))}"
    return RHCRPlan(epoch, leader, members, now, now + ttl_s, tuple(directives))
