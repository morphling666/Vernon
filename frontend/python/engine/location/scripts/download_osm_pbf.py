from __future__ import annotations

import argparse
import hashlib
import os
import re
import time
from dataclasses import dataclass
from pathlib import Path
from urllib.parse import urlparse

import requests

GEOFABRIK_INDEX_URL = "https://download.geofabrik.de/index-v1.json"
DEFAULT_SAVE_DIR = Path(".")
REQUEST_HEADERS = {"User-Agent": "VernonEngine/0.1 OSM PBF downloader"}


@dataclass(frozen=True)
class Extract:
    extract_id: str
    name: str
    pbf_url: str


def _normalize(text: str) -> str:
    text = text.lower().replace("&", " and ")
    return re.sub(r"[^a-z0-9]+", " ", text).strip()


def _filename_from_url(url: str) -> str:
    name = os.path.basename(urlparse(url).path)
    if not name.endswith(".osm.pbf"):
        raise ValueError(f"not an osm.pbf URL: {url}")
    return name


def load_geofabrik_index(index_url: str = GEOFABRIK_INDEX_URL) -> list[Extract]:
    response = requests.get(index_url, headers=REQUEST_HEADERS, timeout=30.0)
    response.raise_for_status()
    return parse_geofabrik_index(response.json())


def read_expected_md5(url: str) -> str:
    response = requests.get(f"{url}.md5", headers=REQUEST_HEADERS, timeout=30.0)
    response.raise_for_status()
    match = re.search(r"\b[a-fA-F0-9]{32}\b", response.text)
    if match is None:
        raise ValueError(f"no MD5 checksum found in {url}.md5")
    return match.group(0).lower()


def file_md5(path: Path) -> str:
    digest = hashlib.md5()  # noqa: S324 - used only for Geofabrik integrity.
    with path.open("rb") as file:
        for chunk in iter(lambda: file.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def verify_md5(path: Path, expected: str) -> None:
    actual = file_md5(path)
    if actual.lower() != expected.lower():
        raise ValueError(
            f"checksum mismatch for {path}: expected {expected}, got {actual}"
        )


def parse_geofabrik_index(payload: dict) -> list[Extract]:
    extracts: list[Extract] = []
    for feature in payload.get("features", []):
        props = feature.get("properties", {})
        urls = props.get("urls") or {}
        pbf_url = urls.get("pbf")
        if not pbf_url:
            continue
        extract_id = str(props.get("id") or "").strip()
        name = str(props.get("name") or extract_id).strip()
        if not extract_id or not name:
            continue
        extracts.append(Extract(extract_id, name, pbf_url))
    extracts.sort(key=lambda item: item.extract_id)
    return extracts


def match_countries(
    extracts: list[Extract], countries: list[str]
) -> list[Extract]:
    selected: list[Extract] = []
    seen: set[str] = set()
    indexed = [
        (
            _normalize(extract.name),
            _normalize(extract.extract_id.replace("/", " ")),
            extract,
        )
        for extract in extracts
    ]

    for country in countries:
        wanted = _normalize(country)
        matches = [
            extract
            for name_key, id_key, extract in indexed
            if wanted == name_key
            or wanted == id_key
            or wanted in name_key.split()
            or wanted in id_key.split()
        ]
        if not matches:
            matches = [
                extract
                for name_key, id_key, extract in indexed
                if wanted in name_key or wanted in id_key
            ]
        if not matches:
            raise ValueError(f"unknown country/region: {country}")
        for extract in matches:
            if extract.extract_id not in seen:
                selected.append(extract)
                seen.add(extract.extract_id)
    return selected


def plan_downloads(
    extracts: list[Extract], save_dir: Path, verify_existing: bool = False
) -> list[tuple[Extract, Path]]:
    planned: list[tuple[Extract, Path]] = []
    for extract in extracts:
        out_path = save_dir / _filename_from_url(extract.pbf_url)
        if out_path.exists():
            if verify_existing:
                print(f"[verify] existing {out_path.name}")
                expected = read_expected_md5(extract.pbf_url)
                try:
                    verify_md5(out_path, expected)
                except ValueError as exc:
                    print(f"[redownload] {extract.name}: {exc}")
                    out_path.unlink(missing_ok=True)
                    planned.append((extract, out_path))
                    continue
            print(f"[skip] {extract.name}: {out_path}")
            continue
        planned.append((extract, out_path))
    return planned


def download_file(url: str, out_path: Path, retries: int = 3) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = out_path.with_suffix(out_path.suffix + ".tmp")
    attempts = max(1, retries + 1)
    for attempt in range(1, attempts + 1):
        try:
            if tmp_path.exists():
                tmp_path.unlink()
            with requests.get(
                url,
                headers=REQUEST_HEADERS,
                stream=True,
                timeout=(30.0, 120.0),
            ) as response:
                response.raise_for_status()
                with tmp_path.open("wb") as file:
                    for chunk in response.iter_content(chunk_size=1024 * 1024):
                        if chunk:
                            file.write(chunk)
            tmp_path.replace(out_path)
            return
        except (OSError, requests.RequestException) as exc:
            if attempt == attempts:
                if tmp_path.exists():
                    tmp_path.unlink()
                raise
            print(
                f"[retry] download failed ({attempt}/{attempts - 1}): {exc!r}"
            )
            time.sleep(min(30.0, 2.0**attempt))


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Download Geofabrik .osm.pbf extracts."
    )
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument(
        "--country",
        nargs="+",
        help=(
            "One or more country/region names, for example: "
            "--country china japan korea"
        ),
    )
    group.add_argument(
        "--all",
        action="store_true",
        help="Download all missing Geofabrik extracts with .osm.pbf URLs.",
    )
    parser.add_argument(
        "--save-dir",
        type=Path,
        default=DEFAULT_SAVE_DIR,
        help="Directory for downloads. Default: current working directory.",
    )
    parser.add_argument(
        "--index-url",
        default=GEOFABRIK_INDEX_URL,
        help="Geofabrik index URL. Mostly useful for tests/mirrors.",
    )
    parser.add_argument(
        "--retries",
        type=int,
        default=3,
        help="Retry count for each file download after a network failure.",
    )
    parser.add_argument(
        "--no-verify-checksum",
        action="store_true",
        help="Skip Geofabrik .md5 download and checksum verification.",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    extracts = load_geofabrik_index(args.index_url)
    selected = extracts if args.all else match_countries(extracts, args.country)
    planned = plan_downloads(
        selected,
        args.save_dir,
        verify_existing=not args.no_verify_checksum,
    )
    if not planned:
        print("No missing .osm.pbf files to download.")
        return 0

    for extract, out_path in planned:
        print(f"[download] {extract.name}: {extract.pbf_url}")
        download_file(extract.pbf_url, out_path, retries=args.retries)
        if not args.no_verify_checksum:
            print(f"[verify] {out_path.name}")
            expected = read_expected_md5(extract.pbf_url)
            try:
                verify_md5(out_path, expected)
            except ValueError:
                out_path.unlink(missing_ok=True)
                raise
        print(f"[ok] {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
