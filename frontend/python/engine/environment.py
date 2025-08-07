from engine.lib_loader import libvcore


class Environment:

    def __init__(self):
        self.cameras = {}

    def add_camera(self, camera):
        self.cameras[camera.name] = camera


class VirtualEnvironment(Environment):

    def __init__(self):
        super().__init__()
        self.impl = libvcore.PyScene()

    def add_camera(self):
        return super().add_camera()


class PhysicalEnvironment(Environment):

    def __init__(self):
        super().__init__()

    def add_camera(self):
        return super().add_camera()
