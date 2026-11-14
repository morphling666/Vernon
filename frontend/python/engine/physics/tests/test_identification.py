"""The benchmark harness and the identification tool on synthetic recordings: a recording made at known parameters
with sensor noise, fitted from parameters well off, gives the known ones back and a residual at the noise."""

from __future__ import annotations

import numpy as np
import pytest
from engine.physics.identification import (
    DropOnCloth,
    FabricCantilever,
    Recording,
    SoftSqueeze,
    compare,
    identify,
    synthesize,
)


def test_a_recording_round_trips_through_its_file(tmp_path):
    recording = Recording(
        times=np.arange(3) / 60.0,
        values=np.array([[1.0, np.nan], [2.0, 3.0], [4.0, 5.0]]),
    )
    recording.save(tmp_path / "rig.npz")
    loaded = Recording.load(tmp_path / "rig.npz")
    np.testing.assert_array_equal(loaded.times, recording.times)
    np.testing.assert_array_equal(loaded.values, recording.values)


def test_a_benchmark_names_its_parameters_and_its_recordings_steps():
    benchmark = FabricCantilever(steps=4)
    with pytest.raises(ValueError, match="no parameters"):
        benchmark.simulate({"young": 1.0})
    recording = synthesize(benchmark, {})
    with pytest.raises(ValueError, match="other steps"):
        compare(
            benchmark, Recording(recording.times[:3], recording.values[:3]), {}
        )


def test_the_cantilever_fit_recovers_bending_and_damping_from_markers_partly_hidden():
    """Markers filmed at 0.5 mm noise, the middle one hidden for the first half second: the fit from twice the
    bending and a third of the damping lands on the known ones, and its residual is the noise."""
    benchmark = FabricCantilever()
    truth = {"bending": 3e-3, "damping": 1e-3}
    recording = synthesize(benchmark, truth, noise=5e-4, seed=1)
    recording.values[:30, 1] = np.nan
    assert compare(benchmark, recording, truth).rms == pytest.approx(
        5e-4, rel=0.1
    )
    fit = identify(benchmark, recording, {"bending": 6e-3, "damping": 3e-4})
    assert fit.values["bending"] == pytest.approx(truth["bending"], rel=0.03)
    assert fit.values["damping"] == pytest.approx(truth["damping"], rel=0.15)
    assert fit.rms == pytest.approx(5e-4, rel=0.1)


def test_the_squeeze_fit_recovers_the_soft_cubes_modulus_from_its_force_sensor():
    benchmark = SoftSqueeze()
    recording = synthesize(benchmark, {"young": 5e4}, noise=0.02, seed=2)
    fit = identify(benchmark, recording, {"young": 1e5})
    assert fit.values["young"] == pytest.approx(5e4, rel=0.02)
    assert fit.rms == pytest.approx(0.02, rel=0.2)


def test_the_drop_fit_recovers_the_hammocks_stretch_over_the_boxs_mass():
    """Fitted together from 1.5 times the mass and half the stretch, the two land on the known ratio to 1%, each
    within 10%, at the noise: the ride holds the ratio far tighter than either."""
    benchmark = DropOnCloth()
    truth = {"mass": 0.2, "stretch": 5e3}
    recording = synthesize(benchmark, truth, noise=5e-4, seed=3)
    fit = identify(benchmark, recording, {"mass": 0.3, "stretch": 2.5e3})
    assert fit.values["stretch"] / fit.values["mass"] == pytest.approx(
        truth["stretch"] / truth["mass"], rel=0.01
    )
    assert fit.values["mass"] == pytest.approx(truth["mass"], rel=0.1)
    assert fit.values["stretch"] == pytest.approx(truth["stretch"], rel=0.1)
    assert fit.rms == pytest.approx(5e-4, rel=0.2)
