"""The Engine C API's Python binding, without graphics."""

import tempfile
import unittest
from pathlib import Path

import numpy as np
from engine import api

_IDENTITY = np.eye(3).tolist()


def _translation(x, y, z):
    return api.Transform(
        kind=api.TransformKind.rigid,
        rotation=_IDENTITY,
        uniform_scale=0.0,
        scale=[0.0, 0.0, 0.0],
        linear=[[0.0] * 3] * 3,
        translation=[x, y, z],
    )


class ApiTest(unittest.TestCase):
    def setUp(self):
        self.world = api.world_create()

    def test_entities_keep_their_ids(self):
        entity = api.entity_create(self.world)
        self.assertTrue(entity)
        self.assertFalse(api.Entity())
        entity_id = api.entity_id(self.world, entity)
        self.assertEqual(api.entity_find(self.world, entity_id), entity)

        api.entity_destroy(self.world, entity)
        self.assertFalse(api.entity_alive(self.world, entity))
        self.assertFalse(api.entity_find(self.world, entity_id))
        with self.assertRaisesRegex(api.VernonError, "is not alive"):
            api.entity_id(self.world, entity)

    def test_entities_compare_by_reference(self):
        entity = api.entity_create(self.world)
        self.assertNotEqual(entity, api.Entity())
        self.assertNotEqual(entity, None)
        self.assertEqual(
            {entity: "part"}[
                api.entity_find(self.world, api.entity_id(self.world, entity))
            ],
            "part",
        )

    def test_a_saved_scene_loads_its_entities_by_id(self):
        sun = api.spawn_part(
            self.world, "sun", api.Entity(), _translation(0.0, 0.0, 5.0)
        )
        part = api.spawn_part(self.world, "panel", sun, _translation(1, 0, 0))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "sky.scene.json"
            api.scene_save(self.world, str(path))
            saved = path.read_bytes()
            loaded = api.scene_load(str(path))
            api.scene_save(loaded, str(path))
            self.assertEqual(path.read_bytes(), saved)

            path.write_text('{"format": "vernon.scene"}', encoding="utf-8")
            with self.assertRaisesRegex(api.VernonError, "missing field"):
                api.scene_load(str(path))
        loaded_part = api.entity_find(loaded, api.entity_id(self.world, part))
        self.assertEqual(api.name_get_value(loaded, loaded_part), "panel")
        self.assertEqual(
            api.owned_by_get(loaded, loaded_part).owner,
            api.entity_find(loaded, api.entity_id(self.world, sun)),
        )
        self.assertEqual(
            api.world_from_local_get(loaded, loaded_part).transform.translation,
            [1.0, 0.0, 5.0],
        )

    def test_an_entity_lives_in_its_own_world(self):
        entity = api.entity_create(self.world)
        self.assertFalse(api.entity_alive(api.world_create(), entity))

    def test_names_of_any_length_read_back(self):
        entity = api.entity_create(self.world)
        for name in ["", "sun", "a part named at length " * 64]:
            api.name_set_value(self.world, entity, name)
            self.assertEqual(api.name_get_value(self.world, entity), name)
        api.name_remove(self.world, entity)
        self.assertFalse(api.name_has(self.world, entity))
        with self.assertRaises(api.VernonError):
            api.name_get_value(self.world, entity)

    def test_parts_are_placed_in_their_parents_space(self):
        parent = api.spawn_part(
            self.world, "parent", api.Entity(), _translation(1, 0, 0)
        )
        part = api.spawn_part(self.world, "part", parent, _translation(0, 2, 0))
        self.assertEqual(api.owned_by_get(self.world, part).owner, parent)
        world_from_part = api.world_from_local_get(self.world, part).transform
        self.assertEqual(world_from_part.kind, api.TransformKind.rigid)
        np.testing.assert_allclose(world_from_part.translation, [1, 2, 0])
        np.testing.assert_allclose(world_from_part.linear, np.zeros((3, 3)))

        api.entity_destroy(self.world, parent)
        self.assertFalse(api.entity_alive(self.world, part))

    def test_a_dead_parent_is_an_error(self):
        parent = api.entity_create(self.world)
        api.entity_destroy(self.world, parent)
        with self.assertRaisesRegex(api.VernonError, "parent: .* not alive"):
            api.spawn_part(self.world, "part", parent, _translation(0, 0, 0))

    def test_look_at_places_a_rigid_camera(self):
        transform = api.look_at([0, -2, 0], [0, 0, 0], [0, 0, 1])
        self.assertEqual(transform.kind, api.TransformKind.rigid)
        rotation = np.array(transform.rotation)
        np.testing.assert_allclose(rotation @ [0, 0, -1], [0, 1, 0], atol=1e-12)
        np.testing.assert_allclose(rotation @ [0, 1, 0], [0, 0, 1], atol=1e-12)
        np.testing.assert_allclose(transform.translation, [0, -2, 0])
        with self.assertRaises(api.VernonError):
            api.look_at([0, 0, 0], [0, 0, 0], [0, 0, 1])

    def test_components_read_back_what_was_written(self):
        entity = api.entity_create(self.world)
        api.camera_lens_set(
            self.world,
            entity,
            api.CameraLens(vertical_fov=0.5, z_near=0.25, z_far=100.0),
        )
        lens = api.camera_lens_get(self.world, entity)
        self.assertEqual(
            (lens.vertical_fov, lens.z_near, lens.z_far), (0.5, 0.25, 100.0)
        )
        api.sunlight_set(
            self.world, entity, api.Sunlight(radiance=[0.5, 1.0, 2.0])
        )
        self.assertEqual(
            api.sunlight_get(self.world, entity).radiance, [0.5, 1.0, 2.0]
        )
        api.camera_lens_remove(self.world, entity)
        self.assertFalse(api.camera_lens_has(self.world, entity))
        self.assertTrue(api.sunlight_has(self.world, entity))

    def test_container_fields_read_back_as_lists_and_dicts(self):
        entity = api.entity_create(self.world)
        mesh = api.entity_create(self.world)
        material = api.entity_create(self.world)
        api.mesh_renderer_set(self.world, entity, api.MeshRenderer(mesh=mesh))
        api.mesh_renderer_set_materials(self.world, entity, {4: material})
        self.assertEqual(
            api.mesh_renderer_get_materials(self.world, entity), {4: material}
        )
        self.assertEqual(api.mesh_renderer_get(self.world, entity).mesh, mesh)
        api.mesh_instances_set_transforms(
            self.world, entity, [_translation(1, 0, 0), _translation(0, 3, 0)]
        )
        transforms = api.mesh_instances_get_transforms(self.world, entity)
        self.assertEqual(len(transforms), 2)
        np.testing.assert_allclose(transforms[1].translation, [0, 3, 0])


if __name__ == "__main__":
    unittest.main()
