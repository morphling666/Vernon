from engine.lib_loader import libvcore
from engine.system import Clock, Phase, System

ViewportInput = libvcore.ViewportInput
MouseButton = libvcore.MouseButton
Key = libvcore.Key
KeyboardModifier = libvcore.KeyboardModifier


class View(System):
    """A present system drawing the GUI from what it reads: `view(access,
    ui)` builds elements into `gui`'s frame each frame, the application's
    window (`application.gui`), with a `libvcore.Ui`, whose containers are
    context managers entering as whether they show. An element's message is
    an `Event`, published into the view's world once the frame closes, so
    the systems reading it act on it the next frame. A viewport element
    publishes `ViewportInput`s instead. A view only reads."""

    phase = Phase.Present

    def __init__(self, gui: libvcore.PyGUI):
        super().__init__()
        self.gui = gui

    def run(self, access, clock: Clock) -> None:
        self.view(access, libvcore.Ui(self.gui, self._world))

    def view(self, access, ui) -> None:
        pass
