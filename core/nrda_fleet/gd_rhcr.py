"""Deprecated compatibility shim for :mod:`nrda_fleet.pc_rhcr`.

Renamed to **PC-RHCR** (*Peer-Claim Windowed Replanner*) to avoid colliding
with *Group Decentralized RHCR (GD-RHCR)* (DeWeese, Li & Qu, arXiv:2608.17928,
Aug 2026). All symbols re-export directly from :mod:`nrda_fleet.pc_rhcr`.
"""

from .pc_rhcr import (  # noqa: F401
    HORIZON_S,
    MAX_GROUP,
    PLAN_TTL_S,
    SHORT_DELAY_S,
    Directive,
    MemberState,
    RHCRPlan,
    Res,
    elect_leader,
    find_conflict_group,
    solve_group,
)
