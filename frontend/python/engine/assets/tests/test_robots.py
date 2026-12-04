from __future__ import annotations

import struct
from pathlib import Path

import pytest
from engine import libvcore
from engine.assets.authoring import AssetImportError
from engine.assets.cli import main
from engine.assets.robots import cook_robot

REPO_ROOT = Path(__file__).resolve().parents[5]
BUILTIN_ROOT = REPO_ROOT / "assets" / "builtin"


def _write_unit_cube_stl(path: Path) -> Path:
    """Write a closed binary STL unit cube (valid for convex hull + render)."""
    verts = [
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (1.0, 1.0, 0.0),
        (0.0, 1.0, 0.0),
        (0.0, 0.0, 1.0),
        (1.0, 0.0, 1.0),
        (1.0, 1.0, 1.0),
        (0.0, 1.0, 1.0),
    ]
    faces = [
        ((0.0, 0.0, -1.0), (0, 2, 1)),
        ((0.0, 0.0, -1.0), (0, 3, 2)),
        ((0.0, 0.0, 1.0), (4, 5, 6)),
        ((0.0, 0.0, 1.0), (4, 6, 7)),
        ((0.0, -1.0, 0.0), (0, 1, 5)),
        ((0.0, -1.0, 0.0), (0, 5, 4)),
        ((0.0, 1.0, 0.0), (2, 3, 7)),
        ((0.0, 1.0, 0.0), (2, 7, 6)),
        ((-1.0, 0.0, 0.0), (0, 4, 7)),
        ((-1.0, 0.0, 0.0), (0, 7, 3)),
        ((1.0, 0.0, 0.0), (1, 2, 6)),
        ((1.0, 0.0, 0.0), (1, 6, 5)),
    ]
    buf = bytearray(b"vernon unit cube stl".ljust(80, b"\x00"))
    buf += struct.pack("<I", len(faces))
    for normal, (i0, i1, i2) in faces:
        buf += struct.pack(
            "<12fH",
            *normal,
            *verts[i0],
            *verts[i1],
            *verts[i2],
            0,
        )
    path.write_bytes(bytes(buf))
    return path


def test_urdf_with_stl_visual_and_collision_cooks_and_verifies(tmp_path: Path):
    meshes_dir = tmp_path / "meshes"
    meshes_dir.mkdir()
    _write_unit_cube_stl(meshes_dir / "link.stl")

    urdf = tmp_path / "arm.urdf"
    urdf.write_text(
        """<?xml version="1.0"?>
<robot name="stl_arm">
  <link name="base_link">
    <inertial>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <mass value="2.0"/>
      <inertia ixx="0.1" ixy="0" ixz="0" iyy="0.1" iyz="0" izz="0.1"/>
    </inertial>
    <visual>
      <geometry>
        <mesh filename="meshes/link.stl" scale="0.2 0.2 0.2"/>
      </geometry>
    </visual>
    <collision>
      <geometry>
        <mesh filename="meshes/link.stl" scale="0.2 0.2 0.2"/>
      </geometry>
    </collision>
  </link>
  <link name="tip_link">
    <inertial>
      <origin xyz="0 0 0.2" rpy="0 0 0"/>
      <mass value="1.0"/>
      <inertia ixx="0.05" ixy="0" ixz="0" iyy="0.05" iyz="0" izz="0.05"/>
    </inertial>
    <visual>
      <geometry>
        <mesh filename="meshes/link.stl" scale="0.1 0.1 0.3"/>
      </geometry>
    </visual>
    <collision>
      <geometry>
        <mesh filename="meshes/link.stl" scale="0.1 0.1 0.3"/>
      </geometry>
    </collision>
  </link>
  <joint name="shoulder" type="revolute">
    <parent link="base_link"/>
    <child link="tip_link"/>
    <origin xyz="0 0 0.2" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.5" upper="1.5" effort="20" velocity="5"/>
  </joint>
</robot>
""",
        encoding="utf-8",
    )

    cooked_root = tmp_path / "cooked"
    result = cook_robot(
        urdf,
        output_root=cooked_root,
        material_roots=[BUILTIN_ROOT],
        asset_id="robots/stl_arm",
        base="fixed",
    )
    assert result.prefab_path.is_file()
    assert any(p.suffix == ".vskeleton" for p in result.outputs)
    assert any(p.suffix == ".vbody" for p in result.outputs)
    assert any(p.suffix == ".vcollider" for p in result.outputs)
    assert any(p.suffix == ".vmesh" for p in result.outputs)
    assert any(p.name.endswith(".robot.cooked.json") for p in result.outputs)

    node_count = libvcore.verify_cooked_prefab(
        "robots/stl_arm", [str(BUILTIN_ROOT), str(cooked_root)]
    )
    assert node_count >= 1


def test_mjcf_with_stl_mesh_cooks_and_verifies(tmp_path: Path):
    assets_dir = tmp_path / "assets"
    assets_dir.mkdir()
    _write_unit_cube_stl(assets_dir / "torso.stl")

    mjcf = tmp_path / "bot.xml"
    mjcf.write_text(
        """<mujoco model="stl_bot">
  <compiler meshdir="assets"/>
  <asset>
    <mesh name="torso_mesh" file="torso.stl" scale="0.3 0.2 0.1"/>
  </asset>
  <worldbody>
    <body name="torso" pos="0 0 0.5">
      <freejoint name="root"/>
      <geom name="torso_visual" type="mesh" mesh="torso_mesh" group="0"
            contype="0" conaffinity="0"/>
      <geom name="torso_col" type="mesh" mesh="torso_mesh" group="3"
            contype="1" conaffinity="1"/>
      <body name="leg" pos="0 0 -0.2">
        <joint name="hip" type="hinge" axis="0 1 0" range="-1 1"/>
        <geom name="leg_geom" type="capsule" size="0.03 0.15"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="hip_motor" joint="hip" gear="10"/>
  </actuator>
</mujoco>
""",
        encoding="utf-8",
    )

    cooked_root = tmp_path / "cooked"
    result = cook_robot(
        mjcf,
        output_root=cooked_root,
        material_roots=[BUILTIN_ROOT],
        asset_id="robots/stl_bot",
    )
    assert result.prefab_path.is_file()
    assert any(p.suffix == ".vskeleton" for p in result.outputs)
    assert any(p.suffix == ".vcollider" for p in result.outputs)
    assert any(p.name.endswith(".motor.json") for p in result.outputs)

    node_count = libvcore.verify_cooked_prefab(
        "robots/stl_bot", [str(BUILTIN_ROOT), str(cooked_root)]
    )
    assert node_count >= 1


def test_builtin_go2_mjcf_manifest_cooks_and_verifies(tmp_path: Path):
    manifest = (
        BUILTIN_ROOT / "robotics" / "mjcf" / "unitree_go2" / "go2.robot.json"
    )
    cooked_root = tmp_path / "cooked"
    result = cook_robot(
        manifest,
        output_root=cooked_root,
        material_roots=[BUILTIN_ROOT],
    )
    assert result.asset_id == "robots/go2"
    assert result.prefab_path.is_file()
    assert any(p.suffix == ".vskeleton" for p in result.outputs)
    assert any(p.suffix == ".vmesh" for p in result.outputs)

    node_count = libvcore.verify_cooked_prefab(
        result.asset_id, [str(BUILTIN_ROOT), str(cooked_root)]
    )
    assert node_count >= 1


def test_cli_cook_robot_for_urdf(tmp_path: Path):
    urdf = BUILTIN_ROOT / "robotics" / "urdf" / "littledog" / "LittleDog.urdf"
    cooked_root = tmp_path / "cooked"
    assert (
        main(
            [
                "cook-robot",
                str(urdf),
                "--id",
                "robots/littledog",
                "--output-root",
                str(cooked_root),
                "--material-root",
                str(BUILTIN_ROOT),
                "--base",
                "fixed",
            ]
        )
        == 0
    )
    assert (cooked_root / "robots/littledog.vprefab").is_file()
    assert (
        libvcore.verify_cooked_prefab(
            "robots/littledog", [str(BUILTIN_ROOT), str(cooked_root)]
        )
        >= 1
    )


def test_cook_robot_rejects_raw_urdf_without_id(tmp_path: Path):
    urdf = BUILTIN_ROOT / "robotics" / "urdf" / "acrobot" / "Acrobot.urdf"
    with pytest.raises(AssetImportError, match="asset_id"):
        cook_robot(
            urdf,
            output_root=tmp_path / "cooked",
            material_roots=[BUILTIN_ROOT],
        )
