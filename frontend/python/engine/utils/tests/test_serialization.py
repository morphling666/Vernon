import struct
import unittest

from engine.utils.serialization import F32, I32, Serialization


@Serialization.register("monster")
class Monster:
    name: str
    level: I32
    hp: F32
    attack: F32


class SerializationRegistryTest(unittest.TestCase):
    def test_registered_dataclass_serializes_like_cpp_primitives(self):
        payload = Monster(
            name="wolf",
            level=3,
            hp=120.0,
            attack=18.5,
        )

        data = Serialization.serialize(payload)

        expected = (
            struct.pack("<i", 4) + b"wolf" + struct.pack("<iff", 3, 120.0, 18.5)
        )
        self.assertEqual(data, expected)

    def test_registered_dataclass_deserializes_payload(self):
        data = (
            struct.pack("<i", 4) + b"wolf" + struct.pack("<iff", 3, 120.0, 18.5)
        )

        payload = Serialization.deserialize("monster", data)

        self.assertEqual(payload.name, "wolf")
        self.assertEqual(payload.level, 3)
        self.assertAlmostEqual(payload.hp, 120.0)
        self.assertAlmostEqual(payload.attack, 18.5)

    def test_rejects_trailing_bytes(self):
        data = (
            struct.pack("<i", 4)
            + b"wolf"
            + struct.pack("<iff", 3, 120.0, 18.5)
            + b"x"
        )

        with self.assertRaises(ValueError):
            Serialization.deserialize("monster", data)


if __name__ == "__main__":
    unittest.main()
