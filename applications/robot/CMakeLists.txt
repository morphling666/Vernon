# planet_walker_host.py compiled: the PlanetWalker executable runs the main `python planet_walker_host.py` runs, with
# the same options; run from the repository root, or pass --root <repository>.
vernon_add_host_app(
    PlanetWalker
    SOURCE
    "${CMAKE_CURRENT_SOURCE_DIR}/planet_walker_asset.py:asset"
    ID
    vernon-robot/planet-walker
    PYTHON_PATH
    "${CMAKE_CURRENT_SOURCE_DIR}"
    DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/planet_walker_host.py")
