"""Host code declared against the schema calls the engine in Python mode."""

import importlib
import sys
import unittest
from pathlib import Path

from engine.lib_loader import libvcore
from vernon_dsl.hostlang.externs import ExternRegistry
from vernon_dsl.hostlang.values import HostExecutionError

_REPO_ROOT = Path(__file__).resolve().parents[4]
_PROGRAMS = Path(__file__).resolve().parent / "host_programs"


class HostEngineTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Python imports the schema as Host code does, from the repository.
        for path in (_REPO_ROOT, _PROGRAMS):
            if str(path) not in sys.path:
                sys.path.insert(0, str(path))
        cls.user = importlib.import_module("engine_calls")
        cls.registry = ExternRegistry().bind_module(libvcore.api)

    def test_the_module_publishes_the_schema_host_code_declares(self):
        from vernon_dsl.hostlang.library import library_identity

        schema = _REPO_ROOT / "Vernon" / "api" / "schema" / "vernon.py"
        identity = library_identity(schema, "vernon_engine", 0)
        self.assertEqual(libvcore.api.vh_schema, identity)
        self.assertIn(
            "vernon_engine_v0_component_get", libvcore.api.vh_symbols()
        )

    def test_generic_component_calls_reach_the_component(self):
        self.assertEqual(
            self.user.lens.call(0.5, registry=self.registry), 150.0
        )

    def test_strings_cross_both_ways(self):
        self.assertEqual(self.user.named.call(registry=self.registry), 6)

    def test_a_failed_call_reports_the_engine_error(self):
        with self.assertRaisesRegex(
            HostExecutionError, "has no vernon:CameraLens"
        ):
            self.user.lensless.call(registry=self.registry)


if __name__ == "__main__":
    unittest.main()
