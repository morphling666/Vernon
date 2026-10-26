"""Renders every generated file, formatted as the pre-commit hook would."""

from __future__ import annotations

import shutil
import subprocess
import sys
from pathlib import Path

from engine.api_gen import c_header, cpp, manifest, python, scene, schema
from engine.api_gen.model import Api

REPO_ROOT = Path(__file__).resolve().parents[4]
SCHEMA = Path("Vernon/api/schema/vernon.py")
GENERATED = Path("Vernon/api/generated")
PYTHON_MODULE = Path("frontend/python/engine/api.py")


def render_raw(api: Api, source: str) -> dict[Path, str]:
    """Each output path, relative to the repository, and its content."""
    schema_hash = manifest.schema_hash(api)
    return {
        GENERATED / "vernon_api.h": c_header.emit(api, schema_hash, source),
        GENERATED / "vernon_api_cpp.h": cpp.emit_header(api, source),
        GENERATED / "vernon_api_thunks.cpp": cpp.emit_thunks(api, source),
        GENERATED / "vernon_api_scene.cpp": scene.emit(api, source),
        GENERATED / "vernon_api_python.h": python.emit_header(api, source),
        GENERATED / "vernon_api_nanobind.cpp": python.emit_binding(
            api, schema_hash, source
        ),
        GENERATED / "vernon_api.json": manifest.emit(api),
        PYTHON_MODULE: python.emit_module(api, schema_hash, source),
        PYTHON_MODULE.with_suffix(".pyi"): python.emit_stubs(api, source),
    }


def _tool(name: str) -> str:
    # The project environment pins the formatters the pre-commit hook runs.
    found = shutil.which(name, path=str(Path(sys.executable).parent))
    found = found or shutil.which(name)
    if found is None:
        raise RuntimeError(f"{name} is not installed; run `uv sync`")
    return found


def _run(command: list[str], text: str, root: Path) -> str:
    done = subprocess.run(
        command,
        input=text,
        capture_output=True,
        text=True,
        encoding="utf-8",
        cwd=root,
        check=False,
    )
    if done.returncode != 0:
        raise RuntimeError(f"{' '.join(command)} failed:\n{done.stderr}")
    return done.stdout


def format_output(path: Path, text: str, root: Path) -> str:
    name = path.as_posix()
    if path.suffix in (".h", ".cpp"):
        return _run(
            [
                _tool("clang-format"),
                "--style=file",
                f"--assume-filename={name}",
            ],
            text,
            root,
        )
    if path.suffix in (".py", ".pyi"):
        ruff = _tool("ruff")
        fixed = _run(
            [
                ruff,
                "check",
                "--fix",
                "--exit-zero",
                "--quiet",
                "--stdin-filename",
                name,
                "-",
            ],
            text,
            root,
        )
        return _run(
            [ruff, "format", "--stdin-filename", name, "-"], fixed, root
        )
    return text


def render(root: Path = REPO_ROOT) -> dict[Path, str]:
    api = schema.load(root / SCHEMA)
    return {
        path: format_output(path, text, root)
        for path, text in render_raw(api, SCHEMA.as_posix()).items()
    }


def _normalized(text: str) -> str:
    return text.replace("\r\n", "\n")


def drifted(root: Path = REPO_ROOT) -> list[Path]:
    """The outputs whose committed content differs from the schema's."""
    stale = []
    for path, text in render(root).items():
        target = root / path
        if not target.exists() or _normalized(
            target.read_text(encoding="utf-8")
        ) != _normalized(text):
            stale.append(path)
    return stale


def write(root: Path = REPO_ROOT) -> list[Path]:
    """Writes every output with CRLF line endings; the paths it changed."""
    changed = []
    for path, text in render(root).items():
        target = root / path
        content = _normalized(text).replace("\n", "\r\n")
        if target.exists() and target.read_bytes() == content.encode():
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(content.encode())
        changed.append(path)
    return changed
