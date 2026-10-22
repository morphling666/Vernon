# serializer.py

# Registers `gui.Widget` and `gui.Text`, which the inspector builds.
import engine.ui_element  # noqa: F401


class Serializer:
    _registry = {}

    @classmethod
    def register(cls, target_class):
        name = target_class.__name__
        if name not in cls._registry:
            cls._registry[name] = target_class
            print(f"[serializer] Registered class: {name}")
        return target_class

    @classmethod
    def serialize(cls, obj):
        return {
            "__class__": obj.__class__.__name__,
            "__data__": obj.__dict__,
        }

    @classmethod
    def deserialize(cls, data, new_cls=None):
        """Deserialize data, when new_clss exist which means the class has been hot reload"""

        class_name = data.get("__class__")
        cls_data = data.get("__data__")

        if class_name not in cls._registry:
            raise ValueError(f"[serializer] Unknown class: {class_name}")

        if new_cls is not None:
            assert new_cls.__name__ == class_name

        obj_class = cls._registry[class_name] if new_cls is None else new_cls
        obj = obj_class.__new__(obj_class)  # Avoid calling __init__
        obj.__dict__.update(cls_data)
        return obj


class ParamField:
    def __init__(self, default=None, require=False, **kwargs):
        self._require = require
        self._default = default
        self._name = None
        self.parse_kwargs(**kwargs)

    def __set_name__(self, owner, name):
        self._name = name

    def __get__(self, obj, objtype=None):
        if obj is None:
            return self
        return obj.__dict__.get(self._name, self._default)

    def __set__(self, obj, value):
        obj.__dict__[self._name] = value
        if hasattr(self, "on_change"):
            self.on_change(obj, value)

    def parse_kwargs(self, **kwargs):
        for key in kwargs.keys():
            print(f"key={key},value={kwargs[key]}")
            setattr(self, key, kwargs[key])


class Inspector:
    @staticmethod
    def create_ui(obj, gui, parent_elem=None):
        if obj is None:
            # some member maybe None
            return
        for cls in reversed(obj.__class__.__mro__):
            for attr_name, attr_value in cls.__dict__.items():
                if isinstance(attr_value, ParamField):
                    val = getattr(obj, attr_name)
                    print(
                        f"attr name={attr_name}, attr_value={attr_value}, val={val}"
                    )
                    if attr_value.ui == "Widget":
                        print(f"{attr_name} (Nested Object):")
                        widget = gui.Widget(name=attr_name)
                        parent_elem.add_child(widget)
                        Inspector.create_ui(val, gui, widget)
                        print("(Nested Object) end")
                    elif attr_value.ui == "Text":
                        text = gui.Text(content=f"{attr_name}: {val}")
                        updating = False

                        def on_param_change(o, v):
                            nonlocal updating
                            if updating:
                                return
                            updating = True
                            text.set_content(str(v))
                            updating = False

                        attr_value.on_change = on_param_change
                        parent_elem.add_child(text)
                    elif attr_value.ui == "Dict":
                        print(f"{attr_name} (Dict Object):")
                        for key in val.keys():
                            widget = gui.Widget(name=f"{attr_name}:{key}")
                            parent_elem.add_child(widget)
                            Inspector.create_ui(val[key], gui, widget)
                        print("(Dict Object) end")
