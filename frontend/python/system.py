import libvcore


class System:

    def __init__(self):
        self.num = 0

    def update(self):
        print(f"python update")

    def fixed_update(self):
        self.num += 1
        print(f"python fixed update {self.num}")


class SystemGraph:

    def __init__(self):
        self.impl = libvcore.PySystemGraph()
        self._systems = {}

    def addSystem(self, system: System) -> int:
        handle = self.impl.addSystem([])
        self._systems[handle] = system
        self.impl.setUpdateCallback(handle, system.update)
        self.impl.setFixedUpdateCallback(handle, system.fixed_update)
        return handle

    def removeSystem(self, id):
        self.impl.removeSystem(id)

    def run(self):
        self.impl.run()


system = System()
graph = SystemGraph()
id = graph.addSystem(system=system)
print(f"system id={id}")
for i in range(0, 100000):
    graph.run()
