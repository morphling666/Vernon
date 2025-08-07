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
        '''Deserialize data, when new_clss exist which means the class has been hot reload'''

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
