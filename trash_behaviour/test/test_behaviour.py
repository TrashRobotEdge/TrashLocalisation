"""Smoke test: lane waypoints and the state decisions."""

from trash_behaviour.approach_node import State, command, lane_points, next_state

P = {"k_turn": 1.0, "k_drive": 0.5, "max_drive": 0.1, "stop_dist": 0.3, "arrive_tol": 0.03, "safety_dist": 0.2}
P |= {"sweep_drive": 0.15, "max_turn": 0.5, "turn_first": 0.3}


def test_lane_points():
    assert lane_points(3, 3, 1) == [(2, 0), (2, 1), (0, 1), (0, 2), (2, 2), (0, 0)]  # 3 lanes, then home


def test_sweep_pickup_resume():
    pose = (0.0, 0.0, 0.0)
    assert next_state(State.SWEEP, None, False, P) is State.SWEEP
    assert command(State.SWEEP, None, 5.0, pose, (2.0, 0.0), P) == (0.15, 0.0)  # lane ahead: drive
    assert command(State.SWEEP, None, 5.0, pose, (0.0, 2.0), P)[0] == 0.0  # lane to the left: turn first
    assert next_state(State.SWEEP, (0.2, 1.0), False, P) is State.APPROACH
    lin, ang = command(State.APPROACH, (0.2, 1.0), 5.0, pose, None, P)  # target a bit to the right
    assert lin == 0.1 and ang < 0
    assert command(State.APPROACH, (0.0, 1.0), 0.1, pose, None, P)[0] == 0.0  # obstacle: no forward motion
    assert next_state(State.APPROACH, (0.0, 0.32), False, P) is State.PICKUP
    assert next_state(State.APPROACH, None, False, P) is State.RESUME  # lost it
    assert next_state(State.PICKUP, (0.0, 0.3), False, P) is State.PICKUP  # waits even with the can in view
    assert next_state(State.PICKUP, None, True, P) is State.RESUME
    assert next_state(State.RESUME, (0.2, 1.0), False, P) is State.RESUME  # ignores targets
    assert next_state(State.RESUME, None, True, P) is State.SWEEP
    assert next_state(State.SWEEP, None, True, P) is State.DONE
