import importlib
import inspect
import os
import sys
import uuid

from watchdog.events import FileSystemEventHandler
from watchdog.observers import Observer


class HotReloadHandler(FileSystemEventHandler):
    def on_modified(self, event):
        if event.is_directory or not event.src_path.endswith(".py"):
            return

        filepath = os.path.abspath(event.src_path)
        keys = HotReload._file_to_class.get(filepath)
        print(f"key len={len(keys)}")
        HotReload._reloading = True
        for module_name, class_name in keys:
            print(f"[hot_reload] Reloading {module_name}.{class_name}")
            try:
                old_module = sys.modules.get(module_name)
                new_module = importlib.reload(old_module)

                new_class = getattr(new_module, class_name)
                HotReload._registry[(module_name, class_name)]["module"] = (
                    new_module
                )
                HotReload._registry[(module_name, class_name)]["class"] = (
                    new_class
                )

                # Replace instances
                instances = HotReload._registry[(module_name, class_name)][
                    "instances"
                ]

                for uuid in instances.keys():
                    try:
                        new_instance = new_class()
                        new_instance.__dict__.update(instances[uuid].__dict__)
                        instances[uuid] = new_instance
                        print(f"[hot_reload] Instance of {class_name} replaced")
                    except Exception as e:
                        print(f"[hot_reload] Failed to recreate instance: {e}")

            except Exception as e:
                print(f"[hot_reload] Error reloading {module_name}: {e}")

        HotReload._reloading = False


class HotReload:
    # Cache of watched modules and classes
    _registry = {}
    _file_to_class = {}
    _reloading = False
    _watch_started = False
    _observer = None

    def __init__(self):
        self._watch_started = False

    @classmethod
    def _start_watching(cls):
        if cls._watch_started:
            return
        cls._observer = Observer()
        # handler = cls._Handler()
        handler = HotReloadHandler()
        cls._observer.schedule(handler, ".", recursive=True)
        cls._observer.daemon = True
        cls._observer.start()
        cls._watch_started = True

    @classmethod
    def register(cls, target_cls):
        module = inspect.getmodule(target_cls)
        class_name = target_cls.__name__
        filepath = os.path.abspath(module.__file__)
        module_name = module.__name__

        key = (module_name, class_name)
        if key not in cls._registry:
            cls._registry[key] = {
                "file": filepath,
                "module": module,
                "class": target_cls,
                "instances": {},
            }

        cls._file_to_class.setdefault(filepath, set()).add(key)

        ret_cls = cls._wrap_constructor(target_cls, key)

        cls._start_watching()

        return ret_cls

    @classmethod
    def getLatest(cls, obj):
        target_cls = obj.__class__
        mod = inspect.getmodule(target_cls)
        mod_name = mod.__name__
        class_name = target_cls.__name__

        key = (mod_name, class_name)
        if key in cls._registry:
            objs = cls._registry[key]["instances"]
            if obj._unique_uuid in objs:
                return objs[obj._unique_uuid]

        return obj

    @classmethod
    def _wrap_constructor(cls, target_cls, key):
        orig_new = (
            target_cls.__new__
            if "__new__" in target_cls.__dict__
            else object.__new__
        )

        @staticmethod
        def rewrite_new(cls_, *args, **kwargs):
            instance = orig_new(cls_, *args, **kwargs)
            if not HotReload._reloading:
                instance._unique_uuid = uuid.uuid4().hex
                cls._registry[key]["instances"][instance._unique_uuid] = (
                    instance
                )
            return instance

        target_cls.__new__ = rewrite_new
        return target_cls
