"""Generic procedural content generation core.

This package must not import `engine.location`, `engine.scene`, OSM or
Postgres code: worlds plug in through `Domain` and `FeatureSource`.
"""
