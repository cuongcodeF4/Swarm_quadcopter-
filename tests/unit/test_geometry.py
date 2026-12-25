import pytest

from swarm_survey.geometry import distance_m


def test_distances_agree_with_the_real_earth():
    # On the WGS84 ellipsoid, at 21 degrees north.
    assert distance_m((21.0, 105.8), (21.01, 105.8)) == pytest.approx(1107.2, rel=0.007)
    assert distance_m((21.0, 105.8), (21.0, 105.81)) == pytest.approx(1039.7, rel=0.007)
