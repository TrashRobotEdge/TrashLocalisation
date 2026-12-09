import math

import pytest
from trash_bringup.mission_world import can_positions, load_config


def test_cans_fit_and_keep_their_gap():
    cfg = load_config()
    cans = can_positions(36, 5, 0, cfg)
    assert len(cans) == 5
    assert all(math.dist(a, b) >= cfg["min_gap"] for i, a in enumerate(cans) for b in cans[i + 1 :])


def test_too_many_cans_raise():
    with pytest.raises(ValueError):
        can_positions(1, 50, 0, load_config())
