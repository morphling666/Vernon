import numpy as np
import pytest
from engine.location.local_frame import EARTH_RADIUS_M, LocalFrame
from engine.location.osm_gis import GlobalPosition
from engine.pcg.domains.planet import PlanetDomain
from engine.pcg.grid import CellKey

ORIGIN = GlobalPosition(31.2397, 121.4998, 0.0)


def _ring(frame: LocalFrame, radius_m: float) -> np.ndarray:
    angles = np.linspace(0.0, 2.0 * np.pi, 12, endpoint=False)
    en = radius_m * np.column_stack([np.cos(angles), np.sin(angles)])
    return frame.to_latlon(en), en


def test_round_trip_is_exact():
    frame = LocalFrame(ORIGIN, EARTH_RADIUS_M)
    latlon, en = _ring(frame, 2_000.0)
    assert np.abs(frame.to_local(latlon) - en).max() < 1e-6
    assert (
        np.abs(frame.to_local([[ORIGIN.latitude, ORIGIN.longitude]])).max()
        < 1e-6
    )


def test_altitude_does_not_move_the_plane():
    flat = LocalFrame(ORIGIN, EARTH_RADIUS_M)
    high = LocalFrame(
        GlobalPosition(ORIGIN.latitude, ORIGIN.longitude, 250.0), EARTH_RADIUS_M
    )
    latlon, _ = _ring(flat, 1_000.0)
    assert np.abs(flat.to_local(latlon) - high.to_local(latlon)).max() < 1e-9


def test_matches_the_pcg_chart_on_the_same_sphere():
    domain = PlanetDomain(EARTH_RADIUS_M, 17)
    partition = CellKey.parse("s2_l13_u6606_v7009")
    lat, lon = domain.canonical_to_latlon(partition.center_q())[0]
    frame = LocalFrame(
        GlobalPosition(float(lat), float(lon), 0.0), EARTH_RADIUS_M
    )
    q = partition.corners_q()
    via_chart = domain.chart(partition).to_local(q)
    via_frame = frame.to_local(domain.canonical_to_latlon(q))
    assert np.abs(via_chart).max() > 300.0
    assert np.abs(via_frame - via_chart).max() < 0.01


def test_radius_scales_distances():
    """The old equirectangular helper used 6378137 m against a 6371 km
    planet: ~1.1 m of drift per km. Meters must follow the planet radius."""
    small = LocalFrame(ORIGIN, EARTH_RADIUS_M)
    large = LocalFrame(ORIGIN, 6_378_137.0)
    latlon, en = _ring(small, 1_000.0)
    drift = np.linalg.norm(large.to_local(latlon) - en, axis=1)
    assert drift.max() == pytest.approx(
        1_000.0 * (6_378_137.0 / EARTH_RADIUS_M - 1.0), rel=1e-3
    )


def test_beyond_horizon_is_rejected():
    with pytest.raises(ValueError):
        LocalFrame(ORIGIN, EARTH_RADIUS_M).to_latlon([[EARTH_RADIUS_M, 0.0]])
