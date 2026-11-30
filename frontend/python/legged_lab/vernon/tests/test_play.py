"""The play demo's headless parts: the terrain mesh, the keyboard's commands and the real-time stepping."""

from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
from legged_lab.vernon.play import Recorder, Session, write_terrain

CHECKPOINT = Path(__file__).resolve().parents[5] / "logs/vernon/go2"


def _checkpoint() -> Path:
    found = sorted(
        CHECKPOINT.glob("*/model_*.pt"), key=lambda p: p.stat().st_mtime
    )
    if not found:
        pytest.skip("no trained Go2 checkpoint")
    return found[-1]


@pytest.fixture(scope="module")
def session(app):
    session = Session(app, _checkpoint(), "both", "stairs_up", seed=0)
    yield session
    session.env.close()


def _read_obj(path: Path):
    vertices, faces = [], []
    for line in path.read_text().splitlines():
        if line.startswith("v "):
            vertices.append([float(x) for x in line.split()[1:]])
        elif line.startswith("f "):
            faces.append([int(c.split("//")[0]) - 1 for c in line.split()[1:]])
    return np.asarray(vertices), np.asarray(faces)


def test_the_terrain_mesh_lies_on_the_heightmap_in_the_engine_triangles(
    session, tmp_path
):
    terrain = session.env.terrain
    vertices, faces = _read_obj(write_terrain(terrain, tmp_path / "t.obj"))
    rows, cols = terrain.heights.shape
    grid, cells = rows * cols, 2 * (rows - 1) * (cols - 1)
    boxes = len(terrain.boxes)
    assert boxes > 0
    assert vertices.shape == (grid + 24 * boxes, 6)
    assert faces.shape == (cells + 12 * boxes, 3)
    heightmap = replace(
        terrain, boxes=np.zeros((0, 6)), tile_boxes=np.zeros((0, 0, 0, 6))
    )
    np.testing.assert_allclose(
        vertices[:grid, 2],
        heightmap.height_at(vertices[:grid, 0], vertices[:grid, 1]),
        atol=1e-4,
    )
    # Every heightmap triangle faces up, and its centroid lies on the heightmap the engine collides with.
    a, b, c = (vertices[faces[:cells, k], :3] for k in range(3))
    assert (np.cross(b - a, c - a)[:, 2] > 0.0).all()
    centroid = (a + b + c) / 3.0
    np.testing.assert_allclose(
        centroid[:, 2],
        heightmap.height_at(centroid[:, 0], centroid[:, 1]),
        atol=1e-4,
    )
    # A box's triangles face out of it, and its top's lie on the surface.
    a, b, c = (vertices[faces[cells:, k], :3] for k in range(3))
    normal = np.cross(b - a, c - a)
    centroid = (a + b + c) / 3.0
    owner = np.repeat(terrain.boxes, 12, axis=0)
    assert (np.einsum("ij,ij->i", normal, centroid - owner[:, :3]) > 0.0).all()
    tops = normal[:, 2] > 0.0
    np.testing.assert_allclose(
        centroid[tops, 2],
        terrain.height_at(centroid[tops, 0], centroid[tops, 1]),
        atol=1e-4,
    )


def test_keys_step_the_command_within_the_trained_ranges(session):
    session.press("stop")
    for _ in range(10):
        session.press("forward")
        session.press("right")
        session.press("turn_left")
    np.testing.assert_allclose(
        session.command,
        [
            session.cfg.lin_vel_x[1],
            session.cfg.lin_vel_y[0],
            session.cfg.ang_vel_z[1],
        ],
    )
    session.press("back")
    assert session.command[0] == pytest.approx(session.cfg.lin_vel_x[1] - 0.25)
    session.press("stop")
    assert not session.command.any()


def test_both_robots_restart_from_one_start_and_step_in_real_time(session):
    session.press("restart")
    q, v = session.twin.state()
    np.testing.assert_allclose(q, session.env.q[0].numpy(), atol=1e-6)
    np.testing.assert_allclose(v, session.env.v[0].numpy(), atol=1e-5)
    dt = session.cfg.dt
    before = session.steps
    assert session.advance(0.5 * dt) == 0
    assert session.advance(0.5 * dt) == 1
    # A long stall catches up only so far, and carries at most a step.
    assert session.advance(10.0 * dt) == 2
    assert session.advance(0.0) == 1
    session.press("pause")
    assert session.advance(10.0 * dt) == 0
    session.press("pause")
    assert session.steps == before + 4


def test_a_recording_keeps_its_first_frame_size(tmp_path):
    imageio = pytest.importorskip("imageio.v2")
    path = tmp_path / "r.mp4"
    recorder = Recorder(path, 50.0)
    recorder.add(np.zeros((101, 161, 3), dtype=np.uint8))
    recorder.add(np.full((240, 320, 3), 255, dtype=np.uint8))
    recorder.close()
    # The reader's length is unknown (infinite) for an MP4, so list() cannot size it.
    frames = [frame for frame in imageio.get_reader(str(path))]
    assert [f.shape for f in frames] == [(100, 160, 3)] * 2
