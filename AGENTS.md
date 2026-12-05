# Vernon Engine Development Rules

## Engine Development (MANDATORY)

Please read [README.md] to check how to build and run test, recommend to execute cmds under asan_build directory.
Diagnose memory/UB bug under asan_build and thread bug under tsan_build, prefer to use asan_build for testing and debugging.
Follow [.clang-format] and [.clang-tidy] when writing code.

## Algorithm & Design Records

When implementing an algorithm based on a paper, or making a non-obvious design
decision (e.g. choosing one approach over another, imposing a constraint like
"module A must not depend on B"), record it in `specs/<module>/design.md`.
Keep entries short: algorithm name, paper reference, key parameters, and why
this approach was chosen. Do not duplicate information that is already visible
from code (e.g. `#include` dependencies, API signatures).

## Complex Data Structures

For classes with multiple internal data structures that must stay consistent
(e.g. BMesh, BVH, Scene Graph), implement a `validate()` method that checks
all invariants. Use it in debug/test builds after mutations.
When unsure whether a class qualifies, ask: "does modifying one operation
require mentally tracking which other internal structures need updating?"

## Implementation Documentation

Write non-obvious implementation details as code comments, not external docs:
- Step ordering constraints (why step A must precede step B)
- Non-obvious data structure semantics (e.g. what edges mean in a graph)
- Corner cases that are easy to break during modification

Do not write comments that merely narrate what the code does.

## C++ Implementation Rule

Use Option and Result instead of using exception and data type use 'utils/types.h' to make code rust-style.

## Build and Test

Normal build and run on windows_build on windows, linux_build on linux and 
osx_build on MacOs:
```bash
cd <build_dir>
cmake --build . --config Release --target tests --parallel 4
```

## Working from WSL on the Windows checkout

The checkout under `/mnt/c` uses CRLF line endings; keep CRLF when editing. `windows_build` is a Visual Studio
build, driven from WSL through `powershell.exe` (`cmake --build . --config Release --target <target>`). Builtin
asset cooks are the `VernonBuiltinModels-cook` and `VernonBuiltinTextures-cook` targets (`VernonBuiltinAssets` is an
INTERFACE target with no project). Prefer `git grep` to searching `/mnt/c` directly, which is slow.

## GUI and GPU Programs over SSH (Windows)

SSH commands on Windows run in session 0, whose desktop is never shown, so windows opened from SSH are
invisible. To show an application or GPU test on the logged-in desktop, launch it through
`scripts/run_on_desktop.ps1`; it streams output back and returns the program's exit code:
```powershell
powershell -ExecutionPolicy Bypass -File scripts\run_on_desktop.ps1 -TimeoutSeconds 60 windows_build\applications\robot_simulator\Release\Editor.exe
powershell -ExecutionPolicy Bypass -File scripts\run_on_desktop.ps1 windows_build\Vernon\render\tests\Release\RenderUnitTests.exe --gtest_filter=CubeMap*
```
Options go before the program path; `-NoWait` leaves the program running on the desktop.

## Fuzz Testing(Only on MacOS)

For complex data structures with `validate()`, write a libFuzzer fuzz target
(`-fsanitize=fuzzer,address`) that interprets random byte input as operation
sequences, calling `validate()` after each operation. Fuzz target files must
be named `*_fuzz_target.cpp` and placed in the module's test directory (they
are auto-discovered by CMake when `VERNON_ENABLE_FUZZER=ON`).

Build and run fuzz targets:
```bash
cmake -B fuzz_build -DVERNON_ENABLE_FUZZER=ON -DVERNON_ENABLE_SANITIZERS=ON
cmake --build fuzz_build --target surface_mesh_fuzz_target
./fuzz_build/Vernon/geometry/tests/surface_mesh_fuzz_target corpus/ -max_len=4096
```

## Ambiguous Semantics

When modifying or using a data structure whose semantics are not clear from
naming and context alone, check for comments first. If no comments exist and
the semantics cannot be confidently determined, ask the user instead of guessing.

## Test Assets

Test models are available under `assets/tests/models/`; reusable built-in
models are under `assets/builtin/models/`. Use them for integration tests and
fuzzing instead of only testing with procedurally generated primitives. List
the directories to discover available models.

---

# Python Environment Rules

## Environment Awareness (MANDATORY)

Before writing any Python code:

1. Read `pyproject.toml` from the project root.
2. Extract available dependencies.
3. Prefer using installed libraries instead of pure-Python implementations.
4. Automatically add necessary imports for any used dependency.
5. If a required library is not listed, update `pyproject.toml` and suggest running `uv sync`.
6. Activate the virtual environment before running any Python scripts

---

## Performance Preference

- Prefer `numpy` for numerical computation.
- Prefer vectorized operations over nested loops.
- Avoid naive dynamic programming if a vectorized approach is possible.
- Assume project uses `uv` for dependency management.

---

## Example

If `numpy` exists in dependencies:

```python
import numpy as np