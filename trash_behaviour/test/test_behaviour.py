"""Smoke test: the approach command on the cases that matter."""

from trash_behaviour.approach_node import State, command, next_state

P = {"search_turn": 0.3, "k_turn": 1.0, "k_drive": 0.5, "max_drive": 0.1, "stop_dist": 0.3, "arrive_tol": 0.03, "safety_dist": 0.2}


def test_search_approach_arrived():
    assert next_state(State.SEARCH, None, P) is State.SEARCH
    assert command(State.SEARCH, None, 5.0, P) == (0.0, 0.3)  # turn on the spot
    assert next_state(State.SEARCH, (0.2, 1.0), P) is State.APPROACH
    lin, ang = command(State.APPROACH, (0.2, 1.0), 5.0, P)  # target ahead, a bit to the right
    assert lin == 0.1 and ang < 0
    assert command(State.APPROACH, (0.0, 1.0), 0.1, P)[0] == 0.0  # obstacle: no forward motion
    assert next_state(State.APPROACH, (0.0, 0.32), P) is State.ARRIVED
    assert next_state(State.ARRIVED, (0.0, 0.5), P) is State.ARRIVED  # holds while in view
    assert command(State.ARRIVED, (0.0, 0.3), 5.0, P) == (0.0, 0.0)
