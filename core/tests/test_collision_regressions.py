"""Regression tests derived from the 10 captured collision flight traces."""

from __future__ import annotations

import numpy as np

from nrda_fleet.amr import AMR01
from nrda_fleet.safety import SafetySupervisor
from visison.motion_models import Command


def test_arc_guard_brakes_when_straight_path_is_also_blocked():
    """Reproduces realistic_S2_s1 (AMR_11 vs rack_74): arc guard must not keep driving v=0.28 m/s
    straight into an obstacle that sits right ahead of the bumper."""
    s = SafetySupervisor(AMR01)
    L = s.amr.length / 2
    # Obstacle right ahead-right of bumper (inside both turning arc and straight protective field)
    pts = np.array([[L + 0.14, 0.05], [L + 0.16, 0.15]], dtype=float)
    out = s.filter(Command(0.28, -0.5), pts, docking=False)
    assert out.brake is True
    assert out.cmd.v == 0.0 and out.cmd.w == 0.0


def test_arc_guard_allows_driving_when_only_side_arc_is_close():
    """Ensure the arc-guard brake does not immobilize robots when straight-ahead is clear."""
    s = SafetySupervisor(AMR01)
    # Obstacle outside straight corridor (|y| > width/2 + side) but swept during a hard turn
    pts = np.array([[0.35, 0.62]], dtype=float)
    out = s.filter(Command(0.28, 0.8), pts, docking=False)
    assert out.brake is False
    assert out.cmd.v > 0.0


def test_reverse_protective_field_keeps_full_base_margin_when_not_docking():
    """Reproduces A1_pibt_tp_s1 / window_w12_s1 / M4_S3_s1: slow reverse backoff (-0.062 m/s)
    with a peer inside the base margin behind the bumper must brake instead of pulsing backward."""
    s = SafetySupervisor(AMR01)
    L = s.amr.length / 2
    # Peer 0.10 m behind the rear bumper (previously slipped past base*0.6 + reaction*0.062)
    pts = np.array([[-(L + 0.10), 0.0]], dtype=float)
    out = s.filter(Command(-0.062, 0.0), pts, docking=False)
    assert out.brake is True
    assert out.cmd.v == 0.0


def test_reverse_protective_field_allows_motion_when_clear():
    """Verify reverse backoff is still permitted when rear clearance exceeds protective field."""
    s = SafetySupervisor(AMR01)
    L = s.amr.length / 2
    pts = np.array([[-(L + 0.80), 0.0]], dtype=float)
    out = s.filter(Command(-0.25, 0.0), pts, docking=False)
    assert out.brake is False
    assert out.cmd.v < 0.0
