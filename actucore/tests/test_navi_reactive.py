import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from plugins.navi import reactive  # noqa: E402


@pytest.mark.parametrize("side", [-1, 1])
def test_turns_away_from_near_side(side):
    obstacles = np.array([[0.85, side * 0.36]])
    vx, wz = reactive.command(obstacles, 0., 2., reactive.Avoidance(),
                              front=.25, rear=.25, half_width=.25, margin=.05,
                              speed=.4, yaw_limit=.6, braking=.5, hold=.45,
                              forward_floor=.08, yaw_floor=.04, yaw_gain=1.,
                              measured=(0., 0., 0.), dt=.1, clears=lambda *_: True)
    assert vx > 0.
    assert wz * side > 0.


def test_centered_opening_keeps_forward_and_resists_target_offset():
    obstacles = np.array([[.8, -.4], [.8, .4]])
    vx, wz = reactive.command(obstacles, .35, 2., reactive.Avoidance(),
                              front=.25, rear=.25, half_width=.25, margin=.05,
                              speed=.4, yaw_limit=.6, braking=.5, hold=.45,
                              forward_floor=.08, yaw_floor=.04, yaw_gain=1.,
                              measured=(0., 0., 0.), dt=.1, clears=lambda *_: True)
    assert vx > 0.
    assert abs(wz) < .10


def test_does_not_send_a_turn_or_translation_rejected_by_sweep():
    obstacles = np.array([[.35, 0.]])
    assert reactive.command(obstacles, 0., 1., reactive.Avoidance(),
                            front=.25, rear=.25, half_width=.25, margin=.05,
                            speed=.4, yaw_limit=.6, braking=.5, hold=.45,
                            forward_floor=.08, yaw_floor=.04, yaw_gain=1.,
                            measured=(.3, 0., 0.), dt=.1, clears=lambda *_: False) == (0., 0.)


def test_brake_cap_reserves_latency_and_never_lifts_below_floor():
    vx, _ = reactive.command(np.empty((0, 2)), 0., .07, reactive.Avoidance(),
                             front=.25, rear=.25, half_width=.25, margin=.05,
                             speed=.4, yaw_limit=.6, braking=.5, hold=.8,
                             forward_floor=.10, yaw_floor=.04, yaw_gain=1.,
                             measured=(0., 0., 0.), dt=.1, clears=lambda *_: True)
    assert vx == 0.
    assert math.isclose(reactive.braking_speed(.3, .5, .4), .38309518948453)


def test_closed_opening_reserves_the_forward_stop_line():
    obstacles = np.array([[.65, -.27], [.65, .27]])
    vx, wz = reactive.command(obstacles, 0., 2., reactive.Avoidance(),
                              front=.25, rear=.25, half_width=.25, margin=.05,
                              speed=.4, yaw_limit=.6, braking=.5, hold=.45,
                              forward_floor=.08, yaw_floor=.04, yaw_gain=1.,
                              measured=(0., 0., 0.), dt=.1, clears=lambda *_: True,
                              forward_stop=.70)
    assert (vx, wz) == (0., 0.)


def test_opening_holds_centering_when_jambs_leave_the_frame():
    state = reactive.Avoidance(opening=(.15, 0., .85))
    vx, wz = reactive.command(np.empty((0, 2)), .38, 2., state,
                              front=.25, rear=.25, half_width=.25, margin=.05,
                              speed=.4, yaw_limit=.6, braking=.5, hold=.45,
                              forward_floor=.08, yaw_floor=.04, yaw_gain=1.,
                              measured=(.2, 0., 0.), dt=.1, clears=lambda *_: True)
    assert vx > 0. and wz == 0.
    assert state.opening is not None
