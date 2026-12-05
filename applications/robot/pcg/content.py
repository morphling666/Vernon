"""Robot pcg content: worlds and site specs, bound to realizers."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

import yaml
from engine.location.osm_source import register_osm_sources
from engine.pcg.bake import SiteRealizer
from engine.pcg.graphs import (
    CellsMemo,
    SitesRunner,
    SitesSpec,
    load_site_specs,
)
from engine.pcg.overrides import load_overrides
from engine.pcg.world import World, WorldFactories, parse_world

from placement_content import PLACEMENT_ASSETS, load_placement_content

from .payloads import load_npc_definition, register_site_payloads
from .realizers import SERVICE_NPC, ServiceNpcRealizer

ASSETS = Path(__file__).resolve().parents[1] / "assets" / "pcg"
EARTH_WORLD = ASSETS / "worlds" / "earth.yaml"
SITES = ASSETS / "sites.yaml"

REALIZERS: Mapping[str, SiteRealizer] = {SERVICE_NPC: ServiceNpcRealizer()}


class ContentError(ValueError):
    pass


def load_world_config(
    path: Path = EARTH_WORLD, *, database_url: str | None = None
) -> World:
    """`database_url` overrides an `osm_postgres` source's URL (deployments
    set it from the environment, not the YAML)."""
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if database_url is not None and data["source"]["type"] == "osm_postgres":
        data["source"] = {**data["source"], "database_url": database_url}
    return parse_world(
        data, path.parent, register_osm_sources(WorldFactories())
    )


def check_content(spec: SitesSpec) -> None:
    """Every kind's realizer, structure asset and NPC definition exists."""
    assets = load_placement_content().theme_library.assets
    errors = []
    for site in spec.sites:
        if site.realizer != SERVICE_NPC:
            errors.append(f"{site.kind}: realizer {site.realizer!r}")
            continue
        if site.footprint_label and site.footprint_label not in assets:
            errors.append(
                f"{site.kind}: footprint_label {site.footprint_label!r} is "
                f"not in {PLACEMENT_ASSETS}"
            )
        for key in ("service", "npc"):
            if key not in site.params:
                errors.append(f"{site.kind}: params.{key} is missing")
        if "npc" in site.params:
            try:
                load_npc_definition(str(site.params["npc"]))
            except FileNotFoundError:
                errors.append(f"{site.kind}: npc {site.params['npc']!r}")
    if errors:
        raise ContentError("; ".join(errors))


@dataclass(frozen=True)
class SitesContent:
    runner: SitesRunner
    realizers: Mapping[str, SiteRealizer]


def load_sites(
    world: World, sites: Path = SITES, *, memo_dir: Path | None = None
) -> SitesContent:
    spec = load_site_specs(sites)
    check_content(spec)
    register_site_payloads(spec)
    overrides = load_overrides(world.overrides, world.aliases, world.domain)
    runner = SitesRunner(
        world, spec, overrides, memo=CellsMemo(directory=memo_dir)
    )
    return SitesContent(runner, REALIZERS)
