"""libvcore's planar areas (planar_area.h) and road areas (road_areas.h)."""

from engine.lib_loader import libvcore

Area = libvcore.planar.Area
Lines = libvcore.planar.Lines
RoadLayer = libvcore.planar.RoadLayer
RoadPlan = libvcore.planar.RoadPlan
simplify = libvcore.planar.simplify

__all__ = ["Area", "Lines", "RoadLayer", "RoadPlan", "simplify"]
