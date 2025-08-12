from engine.lib_loader import libvcore


class EventBundle:

    def __init__(self):
        self._event_bus = libvcore.PyEventBundle()

    def publish(self, event):
        event_name = event.__class__.__name__
        self._event_bus.publish(event_name, event)

    def subscribe_other(self, obj, event_type: type, callback):
        event_name = event_type.__name__
        obj._event_bus.subscribe(event_name, callback, self._event_bus)

    def subscribe(self, event_type: type, callback):
        event_name = event_type.__name__
        self._event_bus.subscribe(event_name, callback, self._event_bus)
