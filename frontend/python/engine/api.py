"""The Engine C API: worlds, entities, their core components, viewports.

libvcore holds the module vernon_dsl.bindgen generates from
Vernon/api/schema/vernon.py as `libvcore.api`; this re-exports it after
checking that libvcore implements the schema of this checkout. bindgen
writes api.pyi beside this file, the module's types for editors. A failed
call raises HostExecutionError, which the module also exports.
"""

import sys
from pathlib import Path

from vernon_dsl.hostlang import library_identity

from engine.lib_loader import libvcore

_native = libvcore.api

SCHEMA = Path(__file__).resolve().parents[3] / "Vernon/api/schema/vernon.py"
if SCHEMA.is_file():
    _declared = library_identity(SCHEMA, "vernon_engine", 0)
    if _native.vh_schema != _declared:
        raise ImportError(
            "libvcore implements the Engine C API schema "
            f"{_native.vh_schema}, not {_declared}; rebuild libvcore"
        )

__all__ = [name for name in dir(_native) if not name.startswith("_")]
globals().update({name: getattr(_native, name) for name in __all__})

# The `option_*` functions read the program's command line, as an AOT app's
# launcher passes its own.
libvcore.set_command_line(sys.argv[1:])
