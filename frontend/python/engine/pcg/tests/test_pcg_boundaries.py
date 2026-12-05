"""Contract C0: engine.pcg stays independent of OSM, scene and storage."""

import ast
from pathlib import Path

PCG_ROOT = Path(__file__).resolve().parents[1]
FORBIDDEN = (
    "engine.location",
    "engine.scene",
    "engine.lib_loader",
    "osmium",
    "psycopg",
)


def _imports(path: Path) -> list[str]:
    tree = ast.parse(path.read_text(encoding="utf-8"))
    names = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names.extend(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            names.append(node.module)
    return names


def test_pcg_core_has_no_forbidden_imports():
    violations = [
        f"{path.relative_to(PCG_ROOT)}: {name}"
        for path in PCG_ROOT.rglob("*.py")
        if "tests" not in path.parts
        for name in _imports(path)
        if name.startswith(FORBIDDEN)
    ]
    assert violations == []
