class UIElement:

    def __init__(self, **kwargs):
        self._handle = -1
        self._gui = None

    def add_child(self, elem):
        if self._gui is not None:
            self._gui.add_child(self, elem)


def ui_attr(ui_type):

    def decorator(func):
        func_name = func.__name__
        print(f"Registering attribute: {func_name}, ui_type: {ui_type}")
        # You could also tag the function here
        func._ui_type = ui_type  # attach metadata if needed
        return func

    return decorator


def generate_ui(cls):
    cls._ui_schema = []

    for attr_name in dir(cls):
        attr = getattr(cls, attr_name)
        if callable(attr) and hasattr(attr, "_ui_type"):
            cls._ui_schema.append({"name": attr_name, "ui_type": attr._ui_type})

    return cls


def create_ui(gui, obj):
    for field in obj.__class__._ui_schema:
        value = getattr(obj, field["name"])()
        if field["ui_type"] == "Text":
            print(f"[Text] {field['name']} = {value}")
            gui.Text()
