"""libvcore's placement indices (region_index.h, footprint_index.h)."""

from engine.lib_loader import libvcore

FootprintIndex = libvcore.placement_index.FootprintIndex
RegionIndex = libvcore.placement_index.RegionIndex

__all__ = ["FootprintIndex", "RegionIndex"]
