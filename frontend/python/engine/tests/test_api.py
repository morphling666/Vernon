"""The Engine C API's Python binding, without graphics."""

import tempfile
import unittest
from pathlib import Path

import numpy as np
from engine import api

_IDENTITY = np.eye(3).ravel().tolist()


def _translation(x, y, z):
    return api.Transform(
        kind=api.TransformKind.rigid,
        rotation=_IDENTITY,
        uniform_scale=0.0,
        scale=[0.0, 0.0, 0.0],
        linear=[0.0] * 9,
        translation=[x, y, z],
    )


class ApiTest(unittest.TestCase):
    def setUp(self):
        self.world = api.World.create()
        self.access = self.world.access()

    def test_entities_keep_their_ids(self):
        entity = api.entity_create(self.world)
        self.assertTrue(entity)
        self.assertFalse(api.Entity())
        entity_id = self.access.id(entity)
        self.assertEqual(self.access.find(entity_id), entity)

        api.entity_destroy(self.world, entity)
        self.assertFalse(self.access.alive(entity))
        self.assertFalse(self.access.find(entity_id))
        with self.assertRaisesRegex(api.HostExecutionError, "is not alive"):
            self.access.id(entity)

    def test_entities_compare_by_reference(self):
        entity = api.entity_create(self.world)
        self.assertNotEqual(entity, api.Entity())
        self.assertNotEqual(entity, None)
        self.assertEqual(
            {entity: "part"}[self.access.find(self.access.id(entity))],
            "part",
        )

    def test_a_destroyed_world_names_nothing(self):
        world = api.World.create()
        access = world.access()
        entity = api.entity_create(world)
        world.destroy()
        self.assertFalse(world)
        with self.assertRaisesRegex(api.HostExecutionError, "World"):
            api.World(entity.bits).access()
        with self.assertRaisesRegex(api.HostExecutionError, "is not alive"):
            access.alive(entity)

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
            with self.assertRaisesRegex(
                api.HostExecutionError, "missing field"
            ):
                api.scene_load(str(path))
        reloaded = loaded.access()
        loaded_part = reloaded.find(self.access.id(part))
        self.assertEqual(api.name_get_value(reloaded, loaded_part), "panel")
        self.assertEqual(
            reloaded.get(loaded_part, api.OwnedBy).owner,
            reloaded.find(self.access.id(sun)),
        )
        placed = reloaded.get(loaded_part, api.WorldFromLocal)
        self.assertEqual(placed.transform.translation, [1.0, 0.0, 5.0])

    def test_an_entity_lives_in_its_own_world(self):
        entity = api.entity_create(self.world)
        other = api.World.create()
        self.assertFalse(other.access().alive(entity))

    def test_names_of_any_length_read_back(self):
        entity = api.entity_create(self.world)
        for name in ["", "sun", "a part named at length " * 64]:
            api.name_set_value(self.access, entity, name)
            self.assertEqual(api.name_get_value(self.access, entity), name)
        self.access.remove(entity, api.Name)
        self.assertFalse(self.access.has(entity, api.Name))
        with self.assertRaisesRegex(api.HostExecutionError, "has no"):
            api.name_get_value(self.access, entity)

    def test_parts_are_placed_in_their_parents_space(self):
        parent = api.spawn_part(
            self.world, "parent", api.Entity(), _translation(1, 0, 0)
        )
        part = api.spawn_part(self.world, "part", parent, _translation(0, 2, 0))
        self.assertEqual(self.access.get(part, api.OwnedBy).owner, parent)
        world_from_part = self.access.get(part, api.WorldFromLocal).transform
        self.assertEqual(world_from_part.kind, api.TransformKind.rigid)
        np.testing.assert_allclose(world_from_part.translation, [1, 2, 0])
        np.testing.assert_allclose(world_from_part.linear, np.zeros(9))

        api.entity_destroy(self.world, parent)
        self.assertFalse(self.access.alive(part))

    def test_a_dead_parent_is_an_error(self):
        parent = api.entity_create(self.world)
        api.entity_destroy(self.world, parent)
        with self.assertRaisesRegex(
            api.HostExecutionError, "parent: .* not alive"
        ):
            api.spawn_part(self.world, "part", parent, _translation(0, 0, 0))

    def test_look_at_places_a_rigid_camera(self):
        transform = api.look_at([0, -2, 0], [0, 0, 0], [0, 0, 1])
        self.assertEqual(transform.kind, api.TransformKind.rigid)
        rotation = np.array(transform.rotation).reshape(3, 3)
        np.testing.assert_allclose(rotation @ [0, 0, -1], [0, 1, 0], atol=1e-12)
        np.testing.assert_allclose(rotation @ [0, 1, 0], [0, 0, 1], atol=1e-12)
        np.testing.assert_allclose(transform.translation, [0, -2, 0])
        with self.assertRaises(api.HostExecutionError):
            api.look_at([0, 0, 0], [0, 0, 0], [0, 0, 1])

    def test_components_read_back_what_was_written(self):
        entity = api.entity_create(self.world)
        self.access.set(
            entity, api.CameraLens(vertical_fov=0.5, z_near=0.25, z_far=100.0)
        )
        lens = self.access.get(entity, api.CameraLens)
        self.assertEqual(
            (lens.vertical_fov, lens.z_near, lens.z_far), (0.5, 0.25, 100.0)
        )
        self.access.set(entity, api.Sunlight(radiance=[0.5, 1.0, 2.0]))
        self.assertEqual(
            self.access.get(entity, api.Sunlight).radiance, [0.5, 1.0, 2.0]
        )
        self.access.remove(entity, api.CameraLens)
        self.assertFalse(self.access.has(entity, api.CameraLens))
        self.assertTrue(self.access.has(entity, api.Sunlight))

    def test_generic_access_refuses_what_a_component_cannot_do(self):
        entity = api.entity_create(self.world)
        with self.assertRaisesRegex(api.HostExecutionError, "has no"):
            self.access.get(entity, api.CameraLens)
        # A derived component is read-only; Name has no fixed fields to get.
        placed = api.WorldFromLocal(transform=_translation(0, 0, 0))
        with self.assertRaisesRegex(api.HostExecutionError, "to set"):
            self.access.set(entity, placed)
        with self.assertRaisesRegex(api.HostExecutionError, "to get"):
            self.access.get(entity, api.Name)
        with self.assertRaisesRegex(api.HostExecutionError, "to query"):
            self.access.has(entity, api.Extent)
        shape = api.ProceduralMesh(shape=api.MeshShape.box)
        shape.shape = 42
        with self.assertRaisesRegex(api.HostExecutionError, "value.shape"):
            self.access.set(entity, shape)
        # The value's class names the component, so it is a schema Struct.
        with self.assertRaisesRegex(TypeError, "value is not a Struct"):
            self.access.set(entity, 3)

    def test_container_fields_read_back_as_lists_and_dicts(self):
        entity = api.entity_create(self.world)
        mesh = api.entity_create(self.world)
        material = api.entity_create(self.world)
        self.access.set(entity, api.MeshRenderer(mesh=mesh))
        api.mesh_renderer_set_materials(self.access, entity, {4: material})
        self.assertEqual(
            api.mesh_renderer_get_materials(self.access, entity), {4: material}
        )
        self.assertEqual(self.access.get(entity, api.MeshRenderer).mesh, mesh)
        api.mesh_instances_set_transforms(
            self.access, entity, [_translation(1, 0, 0), _translation(0, 3, 0)]
        )
        transforms = api.mesh_instances_get_transforms(self.access, entity)
        self.assertEqual(len(transforms), 2)
        np.testing.assert_allclose(transforms[1].translation, [0, 3, 0])


if __name__ == "__main__":
    unittest.main()
