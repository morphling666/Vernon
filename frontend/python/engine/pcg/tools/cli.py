"""`pcg` command line. Apps call `main` with their own factories/registry."""

from __future__ import annotations

import argparse
import json
import sys
from collections.abc import Sequence
from pathlib import Path

from engine.pcg.context.partition import build_context
from engine.pcg.domains.planet import PlanetDomain
from engine.pcg.graph import DEFAULT_REGISTRY, GraphRegistry
from engine.pcg.graphs import SitesRunner, load_site_specs
from engine.pcg.grid import CellKey
from engine.pcg.overrides import load_overrides
from engine.pcg.tools.inspector import (
    InspectOptions,
    SitesOverlay,
    context_stats,
    render_context,
)
from engine.pcg.tools.site_tools import explain, site_stats
from engine.pcg.world import (
    DEFAULT_FACTORIES,
    World,
    WorldFactories,
    load_world,
)


def _partitions(parser: argparse.ArgumentParser, required: bool = True) -> None:
    parser.add_argument(
        "--partition",
        nargs="+",
        required=required,
        help="cell keys like s2_l13_u6561_v6978",
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="pcg")
    commands = parser.add_subparsers(dest="command", required=True)

    inspect = commands.add_parser(
        "inspect", help="render context layers (and sites) of partitions"
    )
    inspect.add_argument("--world", type=Path, required=True)
    _partitions(inspect)
    inspect.add_argument(
        "--out",
        type=Path,
        required=True,
        help="output directory; writes <partition>.png and <partition>.json",
    )
    inspect.add_argument("--sites", type=Path, help="sites spec YAML overlay")
    inspect.add_argument("--max-px", type=int, default=1400)
    inspect.add_argument("--no-mask", action="store_true")

    trace = commands.add_parser(
        "explain", help="trace candidates near a position through every round"
    )
    trace.add_argument("--world", type=Path, required=True)
    trace.add_argument("--sites", type=Path, required=True)
    trace.add_argument(
        "--near",
        required=True,
        help="'lat,lon' on planet worlds, 'x,y' landscape meters on flat ones",
    )
    trace.add_argument("--radius-m", type=float, default=150.0)

    stats = commands.add_parser("stats", help="sites quality metrics")
    stats.add_argument("--world", type=Path, required=True)
    stats.add_argument("--sites", type=Path, required=True)
    _partitions(stats)
    stats.add_argument(
        "--ring",
        type=int,
        default=0,
        help="also include partitions within this many rings",
    )
    stats.add_argument("--out", type=Path, help="write the report as JSON")
    return parser


def _runner(world: World, sites: Path, registry) -> SitesRunner:
    overrides = load_overrides(world.overrides, world.aliases, world.domain)
    return SitesRunner(
        world,
        load_site_specs(sites),
        overrides,
        registry=registry or DEFAULT_REGISTRY,
    )


def _inspect(args, factories: WorldFactories, registry) -> int:
    world = load_world(args.world, factories, registry)
    opts = InspectOptions(max_px=args.max_px, show_mask=not args.no_mask)
    runner = _runner(world, args.sites, registry) if args.sites else None
    args.out.mkdir(parents=True, exist_ok=True)
    for text in args.partition:
        partition = CellKey.parse(text)
        ctx = build_context(world, partition)
        stats = context_stats(ctx, opts.mask_cell_m)
        overlay = None
        if runner is not None:
            result = runner.run(partition)
            runner.validate(result)
            overlay = SitesOverlay(
                result,
                runner.owner_cells(partition, detailed=True),
                tuple(s.kind for s in runner.spec.sites),
            )
            stats["sites"] = {
                "owned": len(result.owned),
                "halo": len(result.halo),
                "empty": len(result.empty),
                "owners": len(result.owners),
                "timing_ms": {
                    k: round(v, 1) for k, v in result.timing_ms.items()
                },
            }
        render_context(ctx, opts, overlay).save(args.out / f"{partition}.png")
        (args.out / f"{partition}.json").write_text(
            json.dumps(stats, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        print(json.dumps(stats, sort_keys=True))
    return 0


def parse_near(world: World, text: str):
    a, b = (float(v) for v in text.split(","))
    if isinstance(world.domain, PlanetDomain):
        return world.domain.parse_position({"lat": a, "lon": b})
    return world.domain.parse_position({"x": a, "y": b})


def _explain(args, factories: WorldFactories, registry) -> int:
    world = load_world(args.world, factories, registry)
    runner = _runner(world, args.sites, registry)
    report = explain(runner, parse_near(world, args.near), args.radius_m)
    print(json.dumps(report, indent=2, sort_keys=True))
    return 0


def _stats(args, factories: WorldFactories, registry) -> int:
    world = load_world(args.world, factories, registry)
    runner = _runner(world, args.sites, registry)
    partitions = {CellKey.parse(t) for t in args.partition}
    if args.ring > 0:
        for p in list(partitions):
            partitions.update(world.domain.neighbors(p, args.ring))
    report = site_stats(runner, sorted(partitions))
    text = json.dumps(report, indent=2, sort_keys=True)
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text + "\n", encoding="utf-8")
    print(text)
    return 1 if report["safety_violations"] else 0


def main(
    argv: Sequence[str] | None = None,
    factories: WorldFactories = DEFAULT_FACTORIES,
    registry: GraphRegistry | None = DEFAULT_REGISTRY,
) -> int:
    args = build_parser().parse_args(argv)
    commands = {"inspect": _inspect, "explain": _explain, "stats": _stats}
    return commands[args.command](args, factories, registry)


if __name__ == "__main__":
    sys.exit(main())
