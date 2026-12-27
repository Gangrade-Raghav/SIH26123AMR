"""Wait-for graph: cyclic-wait detection for the deadlock resolution protocol.

Nodes are robots. A directed edge u -> v means robot u is waiting for robot v
to release a resource, so a cycle in this graph is a circular wait: the
classical necessary condition for deadlock in a resource-allocation system.

:meth:`WaitForGraph.find_cycles` enumerates the *elementary cycles* by
depth-first search rooted at each cycle's lexicographically smallest member,
with reachability pruning and no globally visited shortcut. Every
robot therefore derives the same cycle set from the same gossiped edges, with
no negotiation. Note this is cycle enumeration, not a strongly-connected-
component decomposition: a clique of five mutually waiting robots yields every
elementary cycle among them, not one component of five. Online agent control
uses bounded :meth:`WaitForGraph.cycle_witnesses` instead, because exhaustive
enumeration can grow exponentially on dense fleet graphs.

    Holt, "Some Deadlock Properties of Computer Systems", ACM Computing
    Surveys 4(3):179-196, 1972 (the wait-for graph and circular wait).
    Knapp, "Deadlock Detection in Distributed Databases", ACM Computing
    Surveys 19(4):303-328, 1987 (detection from a replicated graph).

The fleet rebuilds this graph each planning tick from the ``waiting_for`` edges
gossiped on :class:`nrda_fleet.bus.RobotStateMsg`. Persistence, grouping,
classification and recovery are :mod:`nrda_fleet.deadlock` (the DRP).
"""

import time
from collections import deque
from typing import Any, Dict, List, Optional, Set, Tuple

Position = Tuple[int, int]
"""Edge metadata only. The fleet passes ``(0, 0)``: NRDA-FA keys waits by
robot, not by grid cell, so there is no grid behind this type."""


class WaitForGraph:
    """
    Directed Wait-For Graph (WFG) representing resource dependencies.

    Nodes: Robot IDs.
    Directed edge (u -> v): Robot u is waiting for Robot v to vacate or release a resource.
    """

    def __init__(self) -> None:
        """Initialize adjacency lists and edge metadata."""
        # Map: waiter_id -> Dict[blocking_id, Dict[str, Any]]
        self._adj: Dict[str, Dict[str, Dict[str, Any]]] = {}

    def add_wait(
        self,
        waiter_id: str,
        blocking_id: str,
        resource: Position,
        time_step: int,
        timestamp: Optional[float] = None,
    ) -> None:
        """Add or update a directed waiting edge waiter_id -> blocking_id."""
        if waiter_id == blocking_id:
            return
        t_now = timestamp if timestamp is not None else time.time()
        self._adj.setdefault(waiter_id, {})[blocking_id] = {
            'resource': resource,
            'time_step': time_step,
            'created_at': t_now,
        }

    def remove_wait(self, waiter_id: str, blocking_id: Optional[str] = None) -> None:
        """Remove waiting edge(s) for waiter_id."""
        if waiter_id not in self._adj:
            return
        if blocking_id is None:
            self._adj.pop(waiter_id, None)
        else:
            self._adj[waiter_id].pop(blocking_id, None)
            if not self._adj[waiter_id]:
                self._adj.pop(waiter_id, None)

    def clear_robot(self, robot_id: str) -> None:
        """Remove all incoming and outgoing edges involving robot_id."""
        self._adj.pop(robot_id, None)
        for waiter in list(self._adj.keys()):
            self._adj[waiter].pop(robot_id, None)
            if not self._adj[waiter]:
                self._adj.pop(waiter, None)

    def get_waiting_for(self, waiter_id: str) -> Optional[str]:
        """Return the primary blocking robot ID that waiter_id is waiting on."""
        outgoing = self._adj.get(waiter_id)
        if not outgoing:
            return None
        return next(iter(outgoing.keys()))

    def get_edges(self) -> List[Tuple[str, str, Position, int]]:
        """Return list of all directed edges as (waiter, blocker, resource, time_step)."""
        edges = []
        for u, targets in self._adj.items():
            for v, meta in targets.items():
                edges.append((u, v, meta['resource'], meta['time_step']))
        return edges

    def find_cycles(self) -> List[List[str]]:
        """
        Find all simple elementary cycles in the WFG using DFS.

        Returns cycles in canonical order (minimum element first) without duplicates.
        """
        nodes = sorted(set(self._adj) | {v for targets in self._adj.values() for v in targets})
        cycles = []
        for root in nodes:
            # Only traverse nodes that can return to root without visiting a
            # lexicographically smaller vertex. Each cycle has one such root.
            reachable = {root}
            frontier = [root]
            while frontier:
                v = frontier.pop()
                for u in nodes:
                    if u >= root and u not in reachable and v in self._adj.get(u, {}):
                        reachable.add(u)
                        frontier.append(u)
            path = [root]
            active = {root}
            def dfs(u):
                for v in sorted(self._adj.get(u, {})):
                    if v == root and len(path) >= 2:
                        cycles.append(path.copy())
                    elif v in reachable and v not in active:
                        active.add(v)
                        path.append(v)
                        dfs(v)
                        path.pop()
                        active.remove(v)
            dfs(root)
        return cycles


    def cycle_witnesses(self, through: str | None = None) -> List[List[str]]:
        """Polynomial cycle witnesses for online control, one per cyclic edge.

        Unlike exhaustive enumeration, this remains bounded on dense graphs.
        A cycle through any selected root is detected if one exists.
        """
        roots = [through] if through is not None else sorted(self._adj)
        found = set()
        for root in roots:
            for first in sorted(self._adj.get(root, {})):
                queue = deque([(first, [root, first])])
                seen = {root, first}
                while queue:
                    u, path = queue.popleft()
                    if root in self._adj.get(u, {}):
                        k = path.index(min(path))
                        found.add(tuple(path[k:] + path[:k]))
                        break
                    for v in sorted(self._adj.get(u, {})):
                        if v not in seen:
                            seen.add(v)
                            queue.append((v, path + [v]))
        return [list(c) for c in sorted(found)]
