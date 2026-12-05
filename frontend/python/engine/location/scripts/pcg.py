"""`pcg` CLI with OSM sources registered.

    python -m engine.location.scripts.pcg inspect --world earth.yaml \
        --partition s2_l13_u6561_v6978 --out out/inspect
"""

from __future__ import annotations

import sys

from engine.location.osm_source import register_osm_sources
from engine.pcg.tools.cli import main as pcg_main
from engine.pcg.world import WorldFactories


def main(argv: list[str] | None = None) -> int:
    return pcg_main(argv, register_osm_sources(WorldFactories()))


if __name__ == "__main__":
    sys.exit(main())
