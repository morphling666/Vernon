from engine.application import Application
from engine.scene.planet import Planet
from engine.system import System


class TerrainSystem(System):
    def __init__(self, scene) -> None:
        super().__init__()
        self._planet = Planet(6371000.0)

    def update(self):
        pass

    def fixed_update(self):
        pass


class SceneApp(Application):
    def __init__(self, name: str) -> None:
        super().__init__()
        self.add_ui(name)
        self._ui.Window(name="Scene")
        self._scene_system = SceneSystem(self._ui)
        self.add_system(self._scene_system)


class TerrainViewer(SceneApp):
    def __init__(self) -> None:
        super().__init__("TerrainViewer")
        self._terrain_system = TerrainSystem()
        self.add_system(self._terrain_system)


if __name__ == "__main__":
    with TerrainViewer() as app:
        app.run()
