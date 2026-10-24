# serializer.py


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

    def parse_kwargs(self, **kwargs):
        for key in kwargs.keys():
            print(f"key={key},value={kwargs[key]}")
            setattr(self, key, kwargs[key])


class Inspector:
    @staticmethod
    def view(obj, ui, key: str = "") -> None:
        """Shows the `ParamField`s of `obj` as they are now with the
        `libvcore.Ui` builder `ui`: a "Text" field as text, a "Widget" one as
        a tree of its object's fields and a "Dict" one as a tree per entry.
        `key` keys the trees apart from the inspector's others."""
        if obj is None:
            return
        for cls in reversed(obj.__class__.__mro__):
            for attr_name, attr_value in cls.__dict__.items():
                if not isinstance(attr_value, ParamField):
                    continue
                val = getattr(obj, attr_name)
                field_key = f"{key}/{attr_name}"
                if attr_value.ui == "Widget":
                    with ui.tree(field_key, attr_name):
                        Inspector.view(val, ui, field_key)
                elif attr_value.ui == "Text":
                    ui.text(f"{attr_name}: {val}")
                elif attr_value.ui == "Dict":
                    for entry in val.keys():
                        entry_key = f"{field_key}:{entry}"
                        with ui.tree(entry_key, f"{attr_name}:{entry}"):
                            Inspector.view(val[entry], ui, entry_key)
