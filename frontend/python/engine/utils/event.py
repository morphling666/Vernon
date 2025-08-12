from engine.lib_loader import libvcore


class EventBundle:

    def __init__(self):
        self._event_bus = libvcore.PyEventBundle()

    def publish(self, event):
        event_name = event.__class__.__name__
        self._event_bus.publish(event_name, event)

    def subscribe(self, event_type: type, callback, obj=None):
        '''if obj is None, subscribe selves' event'''
        event_name = event_type.__name__
        if obj is not None:
            obj._event_bus.subscribe(event_name, callback, self._event_bus)
        else:
            self._event_bus.subscribe(event_name, callback, self._event_bus)
