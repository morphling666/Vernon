"""File handling shared by every authored-asset importer."""

from __future__ import annotations

import json
import tempfile
from pathlib import Path


class AssetImportError(RuntimeError):
    pass


def within(path: Path, root: Path) -> bool:
    try:
        path.resolve().relative_to(root.resolve())
    except ValueError:
        return False
    return True


def validate_asset_id(asset_id: str) -> None:
    if (
        not asset_id
        or asset_id.startswith("/")
        or "\\" in asset_id
        or any(part in {"", ".", ".."} for part in asset_id.split("/"))
    ):
        raise AssetImportError(
            f"Asset id must be a non-empty normalized logical path: "
            f"{asset_id!r}"
        )


def destination_directory(asset_root: Path, destination: Path) -> Path:
    if destination.anchor or ".." in destination.parts:
        raise AssetImportError(
            "Destination must be relative to the asset root."
        )
    directory = (asset_root / destination).resolve()
    if not within(directory, asset_root):
        raise AssetImportError("Destination escapes the asset root.")
    return directory


def json_bytes(document: dict) -> bytes:
    return (json.dumps(document, indent=2, ensure_ascii=False) + "\n").encode()


def _atomic_write(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        dir=path.parent, prefix=f".{path.name}.", delete=False
    ) as temporary:
        temporary.write(data)
        temporary_path = Path(temporary.name)
    temporary_path.replace(path)


class AuthoredWrites:
    """Writes the files of one import and restores them all if it fails.

    A destination that already holds different bytes is a conflict unless
    ``force`` is set. Leaving the ``with`` block through an exception
    restores every written file, including validation failures raised after
    the last write.
    """

    def __init__(self, force: bool) -> None:
        self._force = force
        self._previous: dict[Path, bytes | None] = {}

    def write(self, path: Path, data: bytes) -> None:
        if path in self._previous:
            raise AssetImportError(f"Import writes {path} twice.")
        existing = path.read_bytes() if path.exists() else None
        if existing == data:
            return
        if existing is not None and not self._force:
            raise AssetImportError(
                f"Destination differs from imported asset: {path}. "
                "Use --force to replace it."
            )
        self._previous[path] = existing
        _atomic_write(path, data)

    def rollback(self) -> None:
        for path, original in self._previous.items():
            if original is None:
                path.unlink(missing_ok=True)
            else:
                _atomic_write(path, original)
        self._previous.clear()

    def __enter__(self) -> AuthoredWrites:
        return self

    def __exit__(self, kind, error, traceback) -> None:
        if error is not None:
            self.rollback()
