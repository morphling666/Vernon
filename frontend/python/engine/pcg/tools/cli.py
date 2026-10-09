"""`pcg` command line. Apps call `main` with their own factories/registry."""

from __future__ import annotations

import argparse
import json
import sys
from collections.abc import Sequence
from pathlib import Path

from engine.pcg.context.partition import build_context
from engine.pcg.graph import DEFAULT_REGISTRY, GraphRegistry
from engine.pcg.grid import CellKey
from engine.pcg.tools.inspector import (
    InspectOptions,
    context_stats,
    render_context,
)
from engine.pcg.world import DEFAULT_FACTORIES, WorldFactories, load_world


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="pcg")
    commands = parser.add_subparsers(dest="command", required=True)

    inspect = commands.add_parser(
        "inspect", help="render context layers of partitions"
    )
    inspect.add_argument("--world", type=Path, required=True)
    inspect.add_argument(
        "--partition",
        nargs="+",
        required=True,
        help="cell keys like s2_l13_u6561_v6978",
    )
    inspect.add_argument(
        "--out",
        type=Path,
        required=True,
        help="output directory; writes <partition>.png and <partition>.json",
    )
    inspect.add_argument("--max-px", type=int, default=1400)
    inspect.add_argument("--no-mask", action="store_true")
    return parser


def _inspect(args, factories: WorldFactories, registry) -> int:
    world = load_world(args.world, factories, registry)
    opts = InspectOptions(max_px=args.max_px, show_mask=not args.no_mask)
    args.out.mkdir(parents=True, exist_ok=True)
    for text in args.partition:
        partition = CellKey.parse(text)
        ctx = build_context(world, partition)
        stats = context_stats(ctx, opts.mask_cell_m)
        render_context(ctx, opts).save(args.out / f"{partition}.png")
        (args.out / f"{partition}.json").write_text(
            json.dumps(stats, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        print(json.dumps(stats, sort_keys=True))
    return 0


def main(
    argv: Sequence[str] | None = None,
    factories: WorldFactories = DEFAULT_FACTORIES,
    registry: GraphRegistry | None = DEFAULT_REGISTRY,
) -> int:
    args = build_parser().parse_args(argv)
    if args.command == "inspect":
        return _inspect(args, factories, registry)
    raise AssertionError(args.command)


if __name__ == "__main__":
    sys.exit(main())
