"""Parametric multi-map warehouse topologies for NRDA-FA cross-map benchmarks.

Generates three physically valid, metric continuous-space ``Site`` layouts
compatible with ``LaneGraph.build(site)`` and ``Sim2D`` (zero changes to
``core/``):

* **M2_fulfillment** -- symmetric Kiva-style pod warehouse (modeled after
  Li et al., AAAI 2021, Fig. 3a): 6 columns x 4 rows of storage blocks, wide
  2.6 m two-way aisles and cross-aisles, perimeter pick/drop stations.
* **M3_sortation** -- high-crossing-density sortation center (modeled after
  Li et al., AAAI 2021, Fig. 3b): 8 compact chute columns x 4 rows with 3
  horizontal cross-aisles and perimeter induction / central drop stations.
* **M4_deeptree** -- deep dead-end rack bays (modeled after Fujitani et al.,
  Procedia CS 2022, Fig. 4): minimal cross-aisle connectivity (1 central
  horizontal spine) and narrow 1.95 m one-way side corridors forcing long
  dead-end excursions and bottleneck circulation.
"""

from __future__ import annotations

import math
import os
from pathlib import Path

from nrda_fleet.amr import AMR01
from nrda_fleet.geom import NamedBox, OrientedBox
from nrda_fleet.lane_graph import LaneGraph
from nrda_fleet.site import Site, Station


def _wall_boxes(x_min: float, x_max: float, y_min: float, y_max: float, t: float = 0.5) -> list[NamedBox]:
    w = x_max - x_min
    h = y_max - y_min
    cx, cy = (x_min + x_max) / 2, (y_min + y_max) / 2
    return [
        NamedBox("wall_north", OrientedBox(cx, y_max + t / 2, w + 2 * t, t, 0.0)),
        NamedBox("wall_south", OrientedBox(cx, y_min - t / 2, w + 2 * t, t, 0.0)),
        NamedBox("wall_west", OrientedBox(x_min - t / 2, cy, t, h, 0.0)),
        NamedBox("wall_east", OrientedBox(x_max + t / 2, cy, t, h, 0.0)),
    ]


def _make_site(
    name: str,
    col_xs: list[float],
    row_ys: list[float],
    rack_depth: float,
    rack_len: float,
    bounds: tuple[float, float, float, float],
    picker_stations: list[Station],
    drop_stations: list[Station],
    parking_stations: list[Station],
    n_robots: int = 20,
) -> Site:
    root = f"/tmp/nrda_synth_maps/{name}"
    Path(root).mkdir(parents=True, exist_ok=True)
    boxes = _wall_boxes(*bounds)
    idx = 1
    for cx in col_xs:
        for cy in row_ys:
            boxes.append(NamedBox(f"rack_{idx}", OrientedBox(cx, cy, rack_depth, rack_len, 0.0)))
            idx += 1
    stations: dict[str, Station] = {}
    for st in (*picker_stations, *drop_stations, *parking_stations):
        stations[st.name] = st
    robots = {f"AMR_{i + 1}": parking_stations[i].name for i in range(n_robots)}
    battery = {rid: 1.0 for rid in robots}
    return Site(root=root, boxes=boxes, stations=stations, robots=robots, amr=AMR01, battery=battery)


def _perimeter_bays(prefix: str, x_west: float, x_east: float, y_lo: float, y_hi: float, count: int = 20) -> list[Station]:
    """Place ``count`` parking bays evenly along west (facing +x) and east (facing -x) walls."""
    half = count // 2
    bays: list[Station] = []
    for i in range(half):
        y = y_lo + (y_hi - y_lo) * i / max(half - 1, 1)
        bays.append(Station(f"{prefix}_W{i + 1}", "parking", x_west, round(y, 2), 0.0, "lane", 0.0))
    for i in range(count - half):
        y = y_lo + (y_hi - y_lo) * i / max((count - half) - 1, 1)
        bays.append(Station(f"{prefix}_E{i + 1}", "parking", x_east, round(y, 2), math.pi, "lane", 0.0))
    return bays


def build_fulfillment(n_robots: int = 20) -> Site:
    """M2: Symmetric 6x4 Kiva-style fulfillment warehouse (Li et al. 2021 Fig. 3a)."""
    rack_depth, rack_len = 1.0, 5.0
    aisle = 2.6
    cross = 2.6
    pitch_x = rack_depth + aisle
    pitch_y = rack_len + cross
    col_xs = [-(2.5 * pitch_x) + i * pitch_x for i in range(6)]
    row_ys = [-(1.5 * pitch_y) + j * pitch_y for j in range(4)]

    x_outer = col_xs[-1] + rack_depth / 2
    y_outer = row_ys[-1] + rack_len / 2
    # Leave 2.6 m corridors around the rack field + outer wall room
    bounds = (-x_outer - 5.2, x_outer + 5.2, -y_outer - 3.6, y_outer + 3.6)

    # Pickers on west side of interior aisles, drops on east side
    pickers = []
    drops = []
    for i in range(5):
        ax = (col_xs[i] + col_xs[i + 1]) / 2
        pickers.append(Station(f"P{i * 2 + 1:02d}", "picker", round(ax, 2), round(row_ys[0], 2), math.pi / 2, "lane", 6.0))
        pickers.append(Station(f"P{i * 2 + 2:02d}", "picker", round(ax, 2), round(row_ys[3], 2), -math.pi / 2, "lane", 6.0))
    for i in range(5):
        ax = (col_xs[i] + col_xs[i + 1]) / 2
        drops.append(Station(f"drop_{i + 1}", "drop", round(ax, 2), round(row_ys[1 if i % 2 == 0 else 2], 2), math.pi / 2, "lane", 6.0))

    bays = _perimeter_bays("REST", round(-x_outer - 1.3, 2), round(x_outer + 1.3, 2),
                           round(-y_outer + 1.0, 2), round(y_outer - 1.0, 2), n_robots)
    return _make_site("M2_fulfillment", col_xs, row_ys, rack_depth, rack_len, bounds, pickers, drops, bays, n_robots)


def build_sortation(n_robots: int = 20) -> Site:
    """M3: High-crossing 8x4 sortation center (Li et al. 2021 Fig. 3b)."""
    rack_depth, rack_len = 1.0, 2.8
    aisle = 2.6
    cross = 2.6
    pitch_x = rack_depth + aisle
    pitch_y = rack_len + cross
    col_xs = [-(3.5 * pitch_x) + i * pitch_x for i in range(8)]
    row_ys = [-(1.5 * pitch_y) + j * pitch_y for j in range(4)]

    x_outer = col_xs[-1] + rack_depth / 2
    y_outer = row_ys[-1] + rack_len / 2
    bounds = (-x_outer - 5.2, x_outer + 5.2, -y_outer - 3.6, y_outer + 3.6)

    pickers = []
    drops = []
    for i in range(7):
        ax = (col_xs[i] + col_xs[i + 1]) / 2
        pickers.append(Station(f"P{i + 1:02d}", "picker", round(ax, 2), round(row_ys[3], 2), -math.pi / 2, "lane", 5.0))
        drops.append(Station(f"drop_{i + 1}", "drop", round(ax, 2), round(row_ys[0 if i % 2 == 0 else 1], 2), math.pi / 2, "lane", 5.0))

    bays = _perimeter_bays("REST", round(-x_outer - 1.3, 2), round(x_outer + 1.3, 2),
                           round(-y_outer + 0.8, 2), round(y_outer - 0.8, 2), n_robots)
    return _make_site("M3_sortation", col_xs, row_ys, rack_depth, rack_len, bounds, pickers, drops, bays, n_robots)


def build_deeptree(n_robots: int = 20) -> Site:
    """M4: Deep-bay warehouse with 1 central cross-aisle and narrow side corridors (Fujitani et al. 2022 Fig. 4)."""
    rack_depth, rack_len = 1.0, 10.0
    aisle = 2.6
    cross = 2.6
    pitch_x = rack_depth + aisle
    pitch_y = rack_len + cross
    col_xs = [-(2.0 * pitch_x) + i * pitch_x for i in range(5)]
    row_ys = [-pitch_y / 2, pitch_y / 2]

    x_outer = col_xs[-1] + rack_depth / 2
    y_outer = row_ys[-1] + rack_len / 2
    # West corridor 2.6 m (two-way), east corridor 1.95 m (one-way forced by is_lane_enabled)
    bounds = (-x_outer - 5.2, x_outer + 5.2, -y_outer - 3.6, y_outer + 3.6)

    pickers = []
    drops = []
    for i in range(4):
        ax = (col_xs[i] + col_xs[i + 1]) / 2
        pickers.append(Station(f"P{i * 2 + 1:02d}", "picker", round(ax, 2), round(row_ys[0] - 2.0, 2), math.pi / 2, "lane", 6.0))
        pickers.append(Station(f"P{i * 2 + 2:02d}", "picker", round(ax, 2), round(row_ys[1] + 2.0, 2), -math.pi / 2, "lane", 6.0))
        drops.append(Station(f"drop_{i + 1}", "drop", round(ax, 2), round(row_ys[0 if i % 2 == 0 else 1], 2), math.pi / 2, "lane", 6.0))

    bays = _perimeter_bays("REST", round(-x_outer - 1.3, 2), round(x_outer + 1.3, 2),
                           round(-y_outer + 1.2, 2), round(y_outer - 1.2, 2), n_robots)
    return _make_site("M4_deeptree", col_xs, row_ys, rack_depth, rack_len, bounds, pickers, drops, bays, n_robots)


MAP_BUILDERS = {
    "M1_nrds": lambda n=20: Site.load(),
    "M2_fulfillment": build_fulfillment,
    "M3_sortation": build_sortation,
    "M4_deeptree": build_deeptree,
}


def load_map(map_name: str, n_robots: int = 20) -> tuple[Site, LaneGraph]:
    if map_name not in MAP_BUILDERS:
        raise ValueError(f"unknown map {map_name!r}; choose from {list(MAP_BUILDERS)}")
    site = MAP_BUILDERS[map_name](n_robots)
    if map_name == "M1_nrds":
        graph = LaneGraph.load_or_build(site)
    else:
        graph = LaneGraph.build(site)
    return site, graph


if __name__ == "__main__":
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "core"))
    for name in ("M2_fulfillment", "M3_sortation", "M4_deeptree"):
        site, g = load_map(name, 20)
        picks = [s.name for s in site.stations.values() if s.kind == "picker"]
        drops = [s.name for s in site.stations.values() if s.kind == "drop"]
        ok = 0
        total = 0
        for p in picks:
            for d in drops:
                total += 1
                np_, nd_ = g.stations[p], g.stations[d]
                if g.route((np_.root, np_.heading), nd_.root, nd_.heading) is not None:
                    ok += 1
        print(f"{name:16s} | lines={len(g.lines):2d} xings={len(g.xings):2d} "
              f"blocked={len(g.blocked_lanes):2d} stations={len(g.stations):2d} "
              f"reach={ok}/{total}")
